#include "yolov8.h"
#include "dma_alloc.h"
#include "image_utils.h"
#include "file_utils.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

namespace {
class Context {
public:
    ~Context()
    {
        release_yolov8_model(&model);
    }
    rknn_app_context_t model{};
};

class StandardContext {
public:
    ~StandardContext()
    {
        if (model.rknn_ctx)
            rknn_destroy(model.rknn_ctx);
    }

    bool init(const char* path, const rknn_app_context_t& reference)
    {
        char* buffer = nullptr;
        const int size = read_data_from_file(path, &buffer);
        if (size <= 0 || !buffer) {
            free(buffer);
            return false;
        }
        const int result = rknn_init(&model.rknn_ctx, buffer, size, 0, nullptr);
        free(buffer);
        if (result != RKNN_SUCC)
            return false;
        model.io_num = reference.io_num;
        model.output_attrs = reference.output_attrs;
        model.model_width = reference.model_width;
        model.model_height = reference.model_height;
        model.is_quant = reference.is_quant;
        return true;
    }

    rknn_app_context_t model{};
};

class Image {
public:
    ~Image()
    {
        if (isDma)
            dma_buf_free(data.size, &data.fd, data.virt_addr);
        else
            free(data.virt_addr);
    }

    bool allocate(int width, int height)
    {
        data.width = width;
        data.height = height;
        data.width_stride = (width + 15) / 16 * 16;
        data.format = IMAGE_FORMAT_RGB888;
        data.size = get_image_size(&data);
        void* address = nullptr;
        if (data.size <= 0 || dma_buf_alloc(DMA_HEAP_DMA32_UNCACHE_PATCH, data.size,
                                             &data.fd, &address) != 0)
            return false;
        data.virt_addr = static_cast<unsigned char*>(address);
        isDma = true;
        return true;
    }

    image_buffer_t data{};
    bool isDma = false;
};

bool validResults(const object_detect_result_list& results, int width, int height)
{
    if (results.count < 0 || results.count > OBJ_NUMB_MAX_SIZE)
        return false;
    for (int index = 0; index < results.count; ++index) {
        const auto& result = results.results[index];
        if (result.cls_id != 0 || !std::isfinite(result.prop) ||
            result.prop < 0.0f || result.prop > 1.01f ||
            result.box.left < 0 || result.box.top < 0 ||
            result.box.right < result.box.left || result.box.bottom < result.box.top ||
            result.box.right > width || result.box.bottom > height)
            return false;
    }
    return true;
}

bool sameResults(const object_detect_result_list& first, const object_detect_result_list& second)
{
    if (first.count != second.count)
        return false;
    for (int index = 0; index < first.count; ++index) {
        const auto& left = first.results[index];
        const auto& right = second.results[index];
        if (left.cls_id != right.cls_id ||
            std::abs(left.prop - right.prop) > 0.03f ||
            std::abs(left.box.left - right.box.left) > 4 ||
            std::abs(left.box.top - right.box.top) > 4 ||
            std::abs(left.box.right - right.box.right) > 4 ||
            std::abs(left.box.bottom - right.box.bottom) > 4)
            return false;
    }
    return true;
}

bool standardInference(rknn_app_context_t& model, Image& input, letterbox_t& letterbox,
                       object_detect_result_list& result)
{
    if (dma_sync_device_to_cpu(input.data.fd) != 0)
        return false;
    rknn_input tensor{};
    tensor.buf = input.data.virt_addr;
    tensor.size = input.data.size;
    tensor.type = RKNN_TENSOR_UINT8;
    tensor.fmt = RKNN_TENSOR_NHWC;
    const int setResult = rknn_inputs_set(model.rknn_ctx, 1, &tensor);
    if (dma_sync_cpu_to_device(input.data.fd) != 0 || setResult != RKNN_SUCC ||
        rknn_run(model.rknn_ctx, nullptr) != RKNN_SUCC)
        return false;
    std::vector<rknn_output> outputs(model.io_num.n_output);
    for (uint32_t index = 0; index < model.io_num.n_output; ++index)
        outputs[index].index = index;
    if (rknn_outputs_get(model.rknn_ctx, outputs.size(), outputs.data(), nullptr) != RKNN_SUCC)
        return false;
    const bool success = post_process(&model, outputs.data(), &letterbox, BOX_THRESH, NMS_THRESH, &result) == 0;
    return rknn_outputs_release(model.rknn_ctx, outputs.size(), outputs.data()) == RKNN_SUCC && success;
}

void printResults(const char* file, const object_detect_result_list& result)
{
    std::cout << "IMAGE " << file << " detections=" << result.count << std::endl;
    for (int index = 0; index < result.count; ++index) {
        const auto& detection = result.results[index];
        std::cout << "  " << coco_cls_to_name(detection.cls_id) << " confidence=" << detection.prop
                  << " box=" << detection.box.left << "," << detection.box.top << ","
                  << detection.box.right << "," << detection.box.bottom << std::endl;
    }
}
}

int main(int argc, char** argv)
{
    if (argc < 4) {
        std::cerr << "Usage: antenna_static_test model.rknn antenna.txt image.jpg [image.jpg ...]" << std::endl;
        return EXIT_FAILURE;
    }
    set_label_path(argv[2]);
    if (init_post_process() != 0)
        return EXIT_FAILURE;
    struct LabelCleanup {
        ~LabelCleanup() { deinit_post_process(); }
    } labels;

    Context zeroCopy;
    if (init_yolov8_model(argv[1], &zeroCopy.model) != 0)
        return EXIT_FAILURE;
    StandardContext baseline;
    if (!baseline.init(argv[1], zeroCopy.model))
        return EXIT_FAILURE;

    int totalDetections = 0;
    for (int imageIndex = 3; imageIndex < argc; ++imageIndex) {
        Image decoded;
        decoded.data.fd = -1;
        if (read_image(argv[imageIndex], &decoded.data) != 0 ||
            decoded.data.format != IMAGE_FORMAT_RGB888 || !decoded.data.virt_addr)
            return EXIT_FAILURE;
        Image source;
        Image modelInput;
        if (!source.allocate(decoded.data.width, decoded.data.height) ||
            !modelInput.allocate(640, 640) || dma_sync_device_to_cpu(source.data.fd) != 0)
            return EXIT_FAILURE;
        std::memset(source.data.virt_addr, 0, source.data.size);
        for (int row = 0; row < decoded.data.height; ++row)
            memcpy(source.data.virt_addr + row * source.data.width_stride * 3,
                   decoded.data.virt_addr + row * decoded.data.width * 3,
                   decoded.data.width * 3);
        if (dma_sync_cpu_to_device(source.data.fd) != 0)
            return EXIT_FAILURE;

        letterbox_t letterbox{};
        if (convert_image_with_letterbox_rga(&source.data, &modelInput.data, &letterbox, 114) != 0) {
            std::cerr << "FAIL: RGA-only preprocessing" << std::endl;
            return EXIT_FAILURE;
        }
        object_detect_result_list ordinary{};
        if (!standardInference(baseline.model, modelInput, letterbox, ordinary))
            return EXIT_FAILURE;
        object_detect_result_list result{};
        for (int iteration = 0; iteration < 3; ++iteration) {
            object_detect_result_list current{};
            if (inference_yolov8_model(&zeroCopy.model, &source.data, &current, true) != 0 ||
                !validResults(current, source.data.width, source.data.height) ||
                !sameResults(ordinary, current)) {
                std::cerr << "FAIL: zero-copy and standard inference differ on " << argv[imageIndex] << std::endl;
                printResults("standard", ordinary);
                printResults("zero-copy", current);
                return EXIT_FAILURE;
            }
            result = current;
        }
        printResults(argv[imageIndex], result);
        totalDetections += result.count;
    }
    if (totalDetections == 0) {
        std::cerr << "FAIL: expected at least one antenna detection" << std::endl;
        return EXIT_FAILURE;
    }
    if (release_yolov8_model(&zeroCopy.model) != 0)
        return EXIT_FAILURE;
    std::cout << "PASS: antenna static images, hardware preprocessing and repeated zero-copy inference" << std::endl;
    return EXIT_SUCCESS;
}
