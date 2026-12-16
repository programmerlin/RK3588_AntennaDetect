// Copyright (c) 2023 by Rockchip Electronics Co., Ltd. All Rights Reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <vector>

#include "yolov8.h"
#include "common.h"
#include "file_utils.h"
#include "image_utils.h"
#if defined(ANTENNA_CAMERA_PROFILE)
#include "camera_profile.h"
#endif
#if defined(RKNN_INPUT_DMA32)
#include "dma_alloc.h"
#endif

static void dump_tensor_attr(rknn_tensor_attr *attr) {
    char dims[128] = {0};
    for (int i = 0; i < attr->n_dims; ++i) {
        int idx = strlen(dims);
        sprintf(&dims[idx], "%d%s", attr->dims[i], (i == attr->n_dims - 1) ? "" : ", ");
    }
    printf("  index=%d, name=%s, n_dims=%d, dims=[%s], n_elems=%d, size=%d, w_stride = %d, size_with_stride = %d, "
           "fmt=%s, type=%s, qnt_type=%s, "
           "zp=%d, scale=%f\n",
           attr->index, attr->name, attr->n_dims, dims, attr->n_elems, attr->size, attr->w_stride, attr->size_with_stride,
           get_format_string(attr->fmt), get_type_string(attr->type), get_qnt_type_string(attr->qnt_type), attr->zp,
           attr->scale);
}

static bool query_attr(rknn_context context, rknn_query_cmd command, uint32_t index,
                       rknn_tensor_attr& attr) {
    attr.index = index;
    return rknn_query(context, command, &attr, sizeof(attr)) == RKNN_SUCC;
}

static bool init_tensors(rknn_app_context_t* app_ctx) {
    rknn_context context = app_ctx->rknn_ctx;
    auto& io = app_ctx->io_num;
    if (rknn_query(context, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != RKNN_SUCC ||
        io.n_input != 1 || io.n_output != 9) {
        printf("Expected one input and nine outputs for optimized antenna YOLOv8\n");
        return false;
    }
    app_ctx->input_attrs = static_cast<rknn_tensor_attr*>(calloc(1, sizeof(rknn_tensor_attr)));
    app_ctx->input_native_attrs = static_cast<rknn_tensor_attr*>(calloc(1, sizeof(rknn_tensor_attr)));
    app_ctx->output_attrs = static_cast<rknn_tensor_attr*>(calloc(io.n_output, sizeof(rknn_tensor_attr)));
    app_ctx->output_native_attrs = static_cast<rknn_tensor_attr*>(calloc(io.n_output, sizeof(rknn_tensor_attr)));
    if (!app_ctx->input_attrs || !app_ctx->input_native_attrs ||
        !app_ctx->output_attrs || !app_ctx->output_native_attrs)
        return false;

    auto& input = app_ctx->input_attrs[0];
    auto& native_input = app_ctx->input_native_attrs[0];
    if (!query_attr(context, RKNN_QUERY_INPUT_ATTR, 0, input) ||
        !query_attr(context, RKNN_QUERY_NATIVE_INPUT_ATTR, 0, native_input))
        return false;
    if (input.n_dims != 4 || input.dims[0] != 1 ||
        (input.fmt != RKNN_TENSOR_NCHW && input.fmt != RKNN_TENSOR_NHWC))
        return false;
    const bool nchw = input.fmt == RKNN_TENSOR_NCHW;
    app_ctx->model_channel = input.dims[nchw ? 1 : 3];
    app_ctx->model_height = input.dims[nchw ? 2 : 1];
    app_ctx->model_width = input.dims[nchw ? 3 : 2];
    if (app_ctx->model_channel != 3 || app_ctx->model_width != 640 || app_ctx->model_height != 640 ||
        native_input.fmt != RKNN_TENSOR_NHWC || native_input.size_with_stride == 0)
        return false;
    native_input.type = RKNN_TENSOR_UINT8;
    dump_tensor_attr(&native_input);
#if defined(RKNN_INPUT_DMA32)
    // RK3588 的颜色填充硬件要求兼容 32 bit DMA 地址。
    app_ctx->input_dma_fd = -1;
    if (dma_buf_alloc(DMA_HEAP_DMA32_UNCACHE_PATCH, native_input.size_with_stride,
                      &app_ctx->input_dma_fd, &app_ctx->input_dma_addr) != 0)
        return false;
    app_ctx->input_dma_size = native_input.size_with_stride;
    app_ctx->input_mems[0] = rknn_create_mem_from_fd(context, app_ctx->input_dma_fd,
        app_ctx->input_dma_addr, app_ctx->input_dma_size, 0);
    printf("RKNN input: external DMA32 buffer\n");
#else
    app_ctx->input_mems[0] = rknn_create_mem(context, native_input.size_with_stride);
#endif
    if (!app_ctx->input_mems[0] ||
        rknn_set_io_mem(context, app_ctx->input_mems[0], &native_input) != RKNN_SUCC)
        return false;

    for (uint32_t index = 0; index < io.n_output; ++index) {
        auto& attr = app_ctx->output_attrs[index];
        auto& native = app_ctx->output_native_attrs[index];
        if (!query_attr(context, RKNN_QUERY_OUTPUT_ATTR, index, attr) ||
            !query_attr(context, RKNN_QUERY_NATIVE_OUTPUT_ATTR, index, native))
            return false;
        const uint32_t grid = 80 >> (index / 3);
        const uint32_t channels = index % 3 == 0 ? 64 : (index % 3 == 1 ? OBJ_CLASS_NUM : 1);
        if (attr.fmt != RKNN_TENSOR_NCHW || attr.n_dims != 4 || attr.dims[0] != 1 ||
            attr.dims[1] != channels || attr.dims[2] != grid || attr.dims[3] != grid ||
            attr.type != RKNN_TENSOR_INT8 || attr.qnt_type != RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC ||
            native.type != RKNN_TENSOR_INT8 || native.qnt_type != attr.qnt_type ||
            native.zp != attr.zp || native.scale != attr.scale || native.size_with_stride == 0) {
            printf("Unsupported output tensor: %u\n", index);
            return false;
        }
        dump_tensor_attr(&native);
        app_ctx->output_mems[index] = rknn_create_mem(context, native.size_with_stride);
        if (!app_ctx->output_mems[index] ||
            rknn_set_io_mem(context, app_ctx->output_mems[index], &native) != RKNN_SUCC)
            return false;
    }
    app_ctx->is_quant = true;
    return true;
}

int init_yolov8_model(const char *model_path, rknn_app_context_t *app_ctx) {
    if (!model_path || !app_ctx || app_ctx->rknn_ctx)
        return -1;
    char* model = nullptr;
    int model_len = read_data_from_file(model_path, &model);
    if (model_len <= 0 || !model) {
        free(model);
        return -1;
    }
    int ret = rknn_init(&app_ctx->rknn_ctx, model, model_len, 0, nullptr);
    free(model);
    if (ret != RKNN_SUCC) {
        printf("rknn_init failed: %d\n", ret);
        app_ctx->rknn_ctx = 0;
        return -1;
    }
    rknn_sdk_version version{};
    if (rknn_query(app_ctx->rknn_ctx, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)) == RKNN_SUCC)
        printf("RKNN Runtime: %s, driver: %s\n", version.api_version, version.drv_version);
    if (!init_tensors(app_ctx)) {
        release_yolov8_model(app_ctx);
        return -1;
    }
    return 0;
}

static bool decode_output(const rknn_tensor_attr& logical, const rknn_tensor_attr& native,
                          const rknn_tensor_mem* memory, std::vector<int8_t>& output) {
    const size_t channels = logical.dims[1];
    const size_t height = logical.dims[2];
    const size_t width = logical.dims[3];
    const size_t spatial = height * width;
    if (!memory || !memory->virt_addr || memory->size < native.size_with_stride)
        return false;
    const auto* source = static_cast<const int8_t*>(memory->virt_addr);
    output.resize(channels * spatial);
    if (native.fmt == RKNN_TENSOR_NC1HWC2 && native.n_dims == 5 &&
        native.dims[0] == 1 && native.dims[4] &&
        static_cast<size_t>(native.dims[1]) * native.dims[4] >= channels &&
        native.dims[2] >= height && native.dims[3] >= width) {
        const size_t blocks = native.dims[1];
        const size_t inner = native.dims[4];
        const size_t stride = native.w_stride ? native.w_stride : native.dims[3];
        const size_t plane = static_cast<size_t>(native.dims[2]) * stride;
        if (stride < width || blocks * plane * inner > memory->size)
            return false;
        for (size_t channel = 0; channel < channels; ++channel)
            for (size_t row = 0; row < height; ++row)
                for (size_t column = 0; column < width; ++column)
                    output[channel * spatial + row * width + column] =
                        source[((channel / inner) * plane + row * stride + column) * inner + channel % inner];
        return true;
    }
    if (native.fmt == RKNN_TENSOR_NCHW && native.n_dims == 4 &&
        native.dims[0] == 1 && native.dims[1] >= channels && native.dims[2] >= height &&
        native.dims[3] >= width) {
        const size_t stride = native.w_stride ? native.w_stride : native.dims[3];
        const size_t plane = static_cast<size_t>(native.dims[2]) * stride;
        if (stride < width || channels * plane > memory->size)
            return false;
        for (size_t channel = 0; channel < channels; ++channel)
            for (size_t row = 0; row < height; ++row)
                memcpy(output.data() + channel * spatial + row * width,
                       source + channel * plane + row * stride, width);
        return true;
    }
    printf("Unsupported native layout: %s\n", get_format_string(native.fmt));
    return false;
}

int release_yolov8_model(rknn_app_context_t *app_ctx) {
    if (!app_ctx)
        return -1;
    int result = 0;
    if (app_ctx->rknn_ctx) {
        for (auto* memory : app_ctx->input_mems)
            if (memory && rknn_destroy_mem(app_ctx->rknn_ctx, memory) != RKNN_SUCC)
                result = -1;
        for (auto* memory : app_ctx->output_mems)
            if (memory && rknn_destroy_mem(app_ctx->rknn_ctx, memory) != RKNN_SUCC)
                result = -1;
        if (rknn_destroy(app_ctx->rknn_ctx) != RKNN_SUCC)
            result = -1;
    }
#if defined(RKNN_INPUT_DMA32)
    if (app_ctx->input_dma_addr)
        dma_buf_free(app_ctx->input_dma_size, &app_ctx->input_dma_fd, app_ctx->input_dma_addr);
#endif
    free(app_ctx->input_attrs);
    free(app_ctx->output_attrs);
    free(app_ctx->input_native_attrs);
    free(app_ctx->output_native_attrs);
    memset(app_ctx, 0, sizeof(*app_ctx));
    return result;
}

static int run_prepared_yolov8(rknn_app_context_t* app_ctx, letterbox_t& letterbox,
                               object_detect_result_list* results)
{
#if defined(ANTENNA_CAMERA_PROFILE)
    using namespace CameraProfile;
    const auto runStarted = mark();
#endif
    const int status = rknn_run(app_ctx->rknn_ctx, nullptr);
    if (status < 0) {
        printf("rknn_run fail! ret=%d\n", status);
        return -1;
    }

#if defined(ANTENNA_CAMERA_PROFILE)
    record(Stage::Npu, runStarted);
    const auto decodeStarted = mark();
#endif
    std::vector<rknn_output> outputs(app_ctx->io_num.n_output);
    std::vector<std::vector<int8_t>> decoded(app_ctx->io_num.n_output);
    for (uint32_t index = 0; index < app_ctx->io_num.n_output; ++index) {
        if (rknn_mem_sync(app_ctx->rknn_ctx, app_ctx->output_mems[index],
                          RKNN_MEMORY_SYNC_FROM_DEVICE) != RKNN_SUCC ||
            !decode_output(app_ctx->output_attrs[index], app_ctx->output_native_attrs[index],
                           app_ctx->output_mems[index], decoded[index]))
            return -1;
        outputs[index].index = index;
        outputs[index].size = decoded[index].size();
        outputs[index].buf = decoded[index].data();
    }
#if defined(ANTENNA_CAMERA_PROFILE)
    record(Stage::Decode, decodeStarted);
    const auto postStarted = mark();
#endif
    const int result = post_process(app_ctx, outputs.data(), &letterbox, BOX_THRESH, NMS_THRESH, results);
#if defined(ANTENNA_CAMERA_PROFILE)
    if (result == 0)
        record(Stage::Postprocess, postStarted);
#endif
    return result;
}

int inference_yolov8_model(rknn_app_context_t *app_ctx, image_buffer_t *img,
                           object_detect_result_list *od_results, bool require_rga) {
    int ret;
    image_buffer_t dst_img{};
    letterbox_t letter_box{};
    int bg_color = 114;

    if (!app_ctx || !app_ctx->rknn_ctx || !app_ctx->input_mems[0] || !img || !od_results) {
        return -1;
    }

    memset(od_results, 0x00, sizeof(*od_results));
    memset(&letter_box, 0, sizeof(letterbox_t));
    memset(&dst_img, 0, sizeof(image_buffer_t));

    // Pre Process
    dst_img.width = app_ctx->model_width;
    dst_img.height = app_ctx->model_height;
    dst_img.width_stride = app_ctx->input_native_attrs[0].w_stride;
    dst_img.height_stride = app_ctx->input_native_attrs[0].h_stride;
    dst_img.format = IMAGE_FORMAT_RGB888;
    dst_img.size = app_ctx->input_mems[0]->size;
    dst_img.fd = app_ctx->input_mems[0]->fd;
    dst_img.virt_addr = (unsigned char*)app_ctx->input_mems[0]->virt_addr;
#if defined(RKNN_INPUT_DMA32)
    dst_img.fd = app_ctx->input_dma_fd;
    dst_img.virt_addr = static_cast<unsigned char*>(app_ctx->input_dma_addr);
    dst_img.size = app_ctx->input_dma_size;
#endif

    if ((dst_img.virt_addr == NULL && dst_img.fd <= 0) ||
        get_image_size(&dst_img) <= 0 || get_image_size(&dst_img) > dst_img.size) {
        printf("malloc buffer size:%d fail!\n", dst_img.size);
        return -1;
    }

    // letterbox
    // if (dst_img.virt_addr != NULL) {
    //     uint8_t* ptr = (uint8_t*)dst_img.virt_addr;
    //     int total_pixels = dst_img.width * dst_img.height;
        
    //     // 手动循环赋值，制造“全红”背景
    //     // 假设是 RGB888 格式
    //     for (int i = 0; i < total_pixels; i++) {
    //         ptr[i * 3 + 0] = 255; // R (如果是BGR格式，这里是B，变成蓝色)
    //         ptr[i * 3 + 1] = 0;   // G
    //         ptr[i * 3 + 2] = 0;   // B
    //     }
    //     printf("DEBUG: Memory has been painted RED manually.\n");
    // }
    if (require_rga) {
        if (img->fd <= 0 || dst_img.fd <= 0)
            return -1;
        ret = convert_image_with_letterbox_rga(img, &dst_img, &letter_box, bg_color);
    } else {
        ret = convert_image_with_letterbox(img, &dst_img, &letter_box, bg_color);
    }
    if (ret < 0) {
        printf("convert_image_with_letterbox fail! ret=%d\n", ret);
        return -1;
    }

    // if (dst_img.virt_addr != NULL) {
    //     // 1. 【包装】利用现有的内存构建 Mat (Zero-Copy)
    //     // 假设 dst_img 是 RGB888 格式 (CV_8UC3)
    //     cv::Mat rknn_input_wrapper(dst_img.height, dst_img.width, CV_8UC3, dst_img.virt_addr);

    //     // 2. 【转换】RGB -> BGR (为了显示正常)
    //     // 注意：这里必须输出到一个新的 Mat (show_img)，
    //     // 千万不要直接在 rknn_input_wrapper 上做原地转换(cvtColor(x, x, ...))，
    //     // 否则你会把喂给 NPU 的数据也改成 BGR，导致推理失效！
    //     cv::Mat show_img;
    //     cv::cvtColor(rknn_input_wrapper, show_img, cv::COLOR_RGB2BGR);

    //     cv::imwrite("debug_letterbox.jpg", show_img);
    //     printf("Debug image saved to debug_letterbox.jpg\n");
    // } else {
    //     printf("Error: dst_img.virt_addr is NULL!\n");
    // }

    return run_prepared_yolov8(app_ctx, letter_box, od_results);
}

int inference_yolov8_dma_rgb(rknn_app_context_t* app_ctx, int fd, void* address,
                             size_t size, size_t row_stride, object_detect_result_list* od_results)
{
    const auto& attr = app_ctx->input_native_attrs[0];
    const size_t width = app_ctx->model_width;
    const size_t height = app_ctx->model_height;
    if (fd < 0 || !address || attr.fmt != RKNN_TENSOR_NHWC || attr.type != RKNN_TENSOR_UINT8 ||
        (attr.w_stride && attr.w_stride != width) || (attr.h_stride && attr.h_stride != height) ||
        row_stride != width * 3 || size < attr.size_with_stride ||
        attr.size_with_stride != row_stride * height)
        return -1;

#if defined(ANTENNA_CAMERA_PROFILE)
    using namespace CameraProfile;
    const auto bindStarted = mark();
#endif
    auto* input = rknn_create_mem_from_fd(app_ctx->rknn_ctx, fd, address, attr.size_with_stride, 0);
    if (!input)
        return -1;
    auto inputAttr = attr;
    int status = rknn_set_io_mem(app_ctx->rknn_ctx, input, &inputAttr);
    if (status == RKNN_SUCC) {
#if defined(ANTENNA_CAMERA_PROFILE)
        record(Stage::DmaBind, bindStarted);
#endif
        memset(od_results, 0, sizeof(*od_results));
        letterbox_t identity{};
        identity.scale = 1.0f;
        status = run_prepared_yolov8(app_ctx, identity, od_results);
    }
#if defined(ANTENNA_CAMERA_PROFILE)
    const auto releaseStarted = mark();
#endif
    inputAttr = attr;
    const int restore = rknn_set_io_mem(app_ctx->rknn_ctx, app_ctx->input_mems[0], &inputAttr);
    const int destroy = rknn_destroy_mem(app_ctx->rknn_ctx, input);
#if defined(ANTENNA_CAMERA_PROFILE)
    if (restore == RKNN_SUCC && destroy == RKNN_SUCC)
        record(Stage::DmaRelease, releaseStarted);
#endif
    return restore == RKNN_SUCC && destroy == RKNN_SUCC ? status : -1;
}

int inference_yolov8_rgb(rknn_app_context_t* app_ctx, const unsigned char* rgb,
                         size_t row_stride, object_detect_result_list* od_results)
{
    if (!app_ctx || !app_ctx->rknn_ctx || !app_ctx->input_mems[0] ||
        !app_ctx->input_native_attrs || !rgb || !od_results ||
        app_ctx->model_width <= 0 || app_ctx->model_height <= 0 || app_ctx->model_channel != 3)
        return -1;

    memset(od_results, 0, sizeof(*od_results));
    const auto& attr = app_ctx->input_native_attrs[0];
    const size_t width = app_ctx->model_width;
    const size_t height = app_ctx->model_height;
    const size_t row_bytes = width * 3;
    const size_t dst_stride = (attr.w_stride ? attr.w_stride : width) * 3;
    const size_t dst_rows = attr.h_stride ? attr.h_stride : height;
    auto* destination = static_cast<unsigned char*>(app_ctx->input_mems[0]->virt_addr);
    size_t destination_size = app_ctx->input_mems[0]->size;
#if defined(RKNN_INPUT_DMA32)
    destination = static_cast<unsigned char*>(app_ctx->input_dma_addr);
    destination_size = app_ctx->input_dma_size;
#endif
    if (!destination || attr.fmt != RKNN_TENSOR_NHWC || attr.type != RKNN_TENSOR_UINT8 ||
        row_stride < row_bytes || dst_stride < row_bytes || dst_rows < height ||
        destination_size / dst_stride < dst_rows)
        return -1;

#if defined(RKNN_INPUT_DMA32)
    if (dma_sync_device_to_cpu(app_ctx->input_dma_fd) != 0)
        return -1;
#endif
    if (row_stride == row_bytes && dst_stride == row_bytes) {
        memcpy(destination, rgb, row_bytes * height);
    } else {
        for (size_t row = 0; row < height; ++row)
            memcpy(destination + row * dst_stride, rgb + row * row_stride, row_bytes);
    }
#if defined(RKNN_INPUT_DMA32)
    if (dma_sync_cpu_to_device(app_ctx->input_dma_fd) != 0)
        return -1;
#else
    if (rknn_mem_sync(app_ctx->rknn_ctx, app_ctx->input_mems[0], RKNN_MEMORY_SYNC_TO_DEVICE) != RKNN_SUCC)
        return -1;
#endif

    letterbox_t identity{};
    identity.scale = 1.0f;
    return run_prepared_yolov8(app_ctx, identity, od_results);
}
