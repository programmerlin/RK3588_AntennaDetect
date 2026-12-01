#include "rknn_api.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>

namespace {
class Model {
public:
    ~Model()
    {
        if (context)
            rknn_destroy(context);
    }
    rknn_context context = 0;
};

bool check(int result, const char* action)
{
    if (result != RKNN_SUCC) {
        std::cerr << "FAIL: " << action << " ret=" << result << std::endl;
        return false;
    }
    return true;
}

bool validTensor(const rknn_tensor_attr& attr, uint32_t channels, uint32_t grid)
{
    return attr.n_dims == 4 && attr.fmt == RKNN_TENSOR_NCHW &&
           attr.dims[0] == 1 && attr.dims[1] == channels &&
           attr.dims[2] == grid && attr.dims[3] == grid &&
           attr.n_elems == channels * grid * grid &&
           attr.type == RKNN_TENSOR_INT8 && attr.qnt_type == RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC;
}
}

int main(int argc, char** argv)
{
    if (argc != 3) {
        std::cerr << "Usage: rknn_probe model.rknn class-count" << std::endl;
        return EXIT_FAILURE;
    }
    const int classes = std::atoi(argv[2]);
    if (classes <= 0 || classes > 1000)
        return EXIT_FAILURE;
    std::ifstream file(argv[1], std::ios::binary);
    std::vector<char> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    if (bytes.empty() || bytes.size() > UINT32_MAX)
        return EXIT_FAILURE;

    Model model;
    if (!check(rknn_init(&model.context, bytes.data(), static_cast<uint32_t>(bytes.size()), 0, nullptr),
               "rknn_init"))
        return EXIT_FAILURE;
    rknn_sdk_version version{};
    if (!check(rknn_query(model.context, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)),
               "SDK version query"))
        return EXIT_FAILURE;
    std::cout << "Runtime: " << version.api_version << "\nDriver: " << version.drv_version << std::endl;

    rknn_input_output_num io{};
    if (!check(rknn_query(model.context, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)), "tensor count") ||
        io.n_input != 1 || io.n_output != 9) {
        std::cerr << "FAIL: expected one input and nine output tensors" << std::endl;
        return EXIT_FAILURE;
    }
    rknn_tensor_attr input{};
    rknn_tensor_attr nativeInput{};
    if (!check(rknn_query(model.context, RKNN_QUERY_INPUT_ATTR, &input, sizeof(input)), "input attr") ||
        !check(rknn_query(model.context, RKNN_QUERY_NATIVE_INPUT_ATTR, &nativeInput, sizeof(nativeInput)),
               "native input attr"))
        return EXIT_FAILURE;
    const bool expectedShape = input.n_dims == 4 && input.dims[0] == 1 &&
        ((input.fmt == RKNN_TENSOR_NCHW && input.dims[1] == 3 && input.dims[2] == 640 && input.dims[3] == 640) ||
         (input.fmt == RKNN_TENSOR_NHWC && input.dims[1] == 640 && input.dims[2] == 640 && input.dims[3] == 3));
    if (!expectedShape) {
        std::cerr << "FAIL: unexpected model input shape" << std::endl;
        return EXIT_FAILURE;
    }
    std::cout << "Input: 640x640x3, native stride=" << nativeInput.w_stride
              << ", native bytes=" << nativeInput.size_with_stride << std::endl;
    std::vector<rknn_tensor_attr> outputAttrs(io.n_output);
    for (uint32_t index = 0; index < io.n_output; ++index) {
        auto& attr = outputAttrs[index];
        attr.index = index;
        rknn_tensor_attr native{};
        native.index = index;
        if (!check(rknn_query(model.context, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr)), "output attr") ||
            !check(rknn_query(model.context, RKNN_QUERY_NATIVE_OUTPUT_ATTR, &native, sizeof(native)),
                   "native output attr"))
            return EXIT_FAILURE;
        const uint32_t grid = 80 >> (index / 3);
        const uint32_t channels = index % 3 == 0 ? 64 : (index % 3 == 1 ? classes : 1);
        if (!validTensor(attr, channels, grid)) {
            std::cerr << "FAIL: output contract, index=" << index << " fmt=" << attr.fmt
                      << " type=" << attr.type << " channels=" << attr.dims[1] << std::endl;
            return EXIT_FAILURE;
        }
        std::cout << "Output " << index << ": " << channels << "x" << grid << "x" << grid
                  << " native fmt=" << native.fmt << " stride=" << native.w_stride
                  << " bytes=" << native.size_with_stride << std::endl;
    }

    std::vector<unsigned char> rgb(640 * 640 * 3);
    rknn_input tensor{};
    tensor.index = 0;
    tensor.buf = rgb.data();
    tensor.size = static_cast<uint32_t>(rgb.size());
    tensor.type = RKNN_TENSOR_UINT8;
    tensor.fmt = RKNN_TENSOR_NHWC;
    for (int iteration = 0; iteration < 3; ++iteration) {
        for (size_t index = 0; index < rgb.size(); ++index)
            rgb[index] = static_cast<unsigned char>((index + iteration * 53) % 251);
        if (!check(rknn_inputs_set(model.context, 1, &tensor), "rknn_inputs_set") ||
            !check(rknn_run(model.context, nullptr), "rknn_run"))
            return EXIT_FAILURE;
        std::vector<rknn_output> outputs(io.n_output);
        for (uint32_t index = 0; index < io.n_output; ++index)
            outputs[index].index = index;
        if (!check(rknn_outputs_get(model.context, io.n_output, outputs.data(), nullptr), "rknn_outputs_get"))
            return EXIT_FAILURE;
        bool valid = true;
        for (uint32_t index = 0; index < io.n_output; ++index) {
            if (!outputs[index].buf || outputs[index].size != outputAttrs[index].size)
                valid = false;
        }
        if (!check(rknn_outputs_release(model.context, io.n_output, outputs.data()), "rknn_outputs_release") || !valid) {
            std::cerr << "FAIL: returned output buffer sizes" << std::endl;
            return EXIT_FAILURE;
        }
    }
    std::cout << "PASS: RKNN runtime, YOLO tensor contract and repeated NPU inference" << std::endl;
    return EXIT_SUCCESS;
}
