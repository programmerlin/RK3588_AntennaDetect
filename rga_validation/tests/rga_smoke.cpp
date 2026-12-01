#include "dma_buffer_pool.h"
#include "dma_alloc.h"
#include "image_utils.h"
#include "im2d.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>

namespace {
void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

class DmaImage {
public:
    DmaImage(int width, int height, image_format_t format,
             int stride = 0, int heightStride = 0)
    {
        image.width = width;
        image.height = height;
        image.width_stride = stride ? stride : width;
        image.height_stride = heightStride ? heightStride : height;
        image.format = format;
        image.size = get_image_size(&image);
        image.fd = -1;
        void* address = nullptr;
        require(image.size > 0 &&
                dma_buf_alloc(DMA_HEAP_DMA32_UNCACHE_PATCH, image.size, &image.fd, &address) == 0,
                "DMA image allocation");
        image.virt_addr = static_cast<unsigned char*>(address);
    }

    ~DmaImage()
    {
        dma_buf_free(image.size, &image.fd, image.virt_addr);
    }

    void begin()
    {
        require(dma_sync_device_to_cpu(image.fd) == 0, "DMA sync START");
    }

    void end()
    {
        require(dma_sync_cpu_to_device(image.fd) == 0, "DMA sync END");
    }

    unsigned char* rgb(int column, int row)
    {
        return image.virt_addr + (row * image.width_stride + column) * 3;
    }

    image_buffer_t image{};
};

void checkRgb(DmaImage& image, int column, int row, int red, int green, int blue, int tolerance)
{
    const auto* pixel = image.rgb(column, row);
    if (std::abs(int(pixel[0]) - red) > tolerance ||
        std::abs(int(pixel[1]) - green) > tolerance ||
        std::abs(int(pixel[2]) - blue) > tolerance) {
        std::cerr << "pixel(" << column << "," << row << ") RGB="
                  << int(pixel[0]) << "," << int(pixel[1]) << "," << int(pixel[2])
                  << " expected=" << red << "," << green << "," << blue << std::endl;
        require(false, "unexpected RGB bytes");
    }
}

void testResizeWithStride()
{
    DmaImage source(64, 32, IMAGE_FORMAT_RGB888, 80, 40);
    DmaImage target(32, 16, IMAGE_FORMAT_RGB888, 48, 24);
    source.begin();
    std::memset(source.image.virt_addr, 0, source.image.size);
    for (int row = 0; row < source.image.height; ++row) {
        for (int column = 0; column < source.image.width; ++column) {
            auto* pixel = source.rgb(column, row);
            pixel[0] = column < 32 ? 255 : 0;
            pixel[1] = 0;
            pixel[2] = column < 32 ? 0 : 255;
        }
    }
    source.end();

    require(convert_image_rga(&source.image, &target.image, nullptr, nullptr, 114) == 0,
            "hardware RGB resize with explicit stride");
    target.begin();
    checkRgb(target, 8, 8, 255, 0, 0, 2);
    checkRgb(target, 24, 8, 0, 0, 255, 2);
    target.end();

    image_buffer_t invalid = target.image;
    invalid.size = 1;
    require(convert_image_rga(&source.image, &invalid, nullptr, nullptr, 114) != 0,
            "undersized buffer rejected");
    invalid = target.image;
    invalid.width_stride = 16;
    require(get_image_size(&invalid) == 0, "invalid stride rejected");
    image_rect_t outside{0, 0, target.image.width, target.image.height - 1};
    require(convert_image_rga(&source.image, &target.image, nullptr, &outside, 114) != 0,
            "out-of-range rectangle rejected");
    std::cout << "PASS: RGA RGB resize, stride and validation" << std::endl;
}

void testCameraFormat()
{
    DmaBufferPool pool;
    require(pool.alloc_pool(1, 2048, 1230, BufferFormat::YUV422), "source camera DMA pool");
    auto* buffer = pool.get_buffer();
    require(buffer != nullptr, "get camera DMA buffer");
    image_buffer_t source{};
    source.width = buffer->width;
    source.height = buffer->height;
    source.format = IMAGE_FORMAT_YUYV422;
    source.fd = buffer->dmaFd;
    source.virt_addr = static_cast<unsigned char*>(buffer->virtAddr);
    source.size = buffer->bufferSize;
    DmaImage target(640, 640, IMAGE_FORMAT_RGB888);

    require(dma_sync_device_to_cpu(source.fd) == 0, "camera DMA sync START");
    for (int row = 0; row < source.height; ++row) {
        for (int column = 0; column < source.width; column += 2) {
            auto* pair = source.virt_addr + (row * source.width + column) * 2;
            const bool red = column < source.width / 2;
            pair[0] = red ? 82 : 41;
            pair[1] = red ? 90 : 240;
            pair[2] = pair[0];
            pair[3] = red ? 240 : 110;
        }
    }
    require(dma_sync_cpu_to_device(source.fd) == 0, "camera DMA sync END");

    image_rect_t content{0, 128, 639, 511};
    for (int iteration = 0; iteration < 5; ++iteration) {
        require(convert_image_rga(&source, &target.image, nullptr, &content, 114) == 0,
                "hardware YUYV to RGB letterbox");
        target.begin();
        checkRgb(target, 160, 320, 255, 0, 0, 5);
        checkRgb(target, 480, 320, 0, 0, 255, 5);
        checkRgb(target, 320, 64, 114, 114, 114, 1);
        checkRgb(target, 320, 580, 114, 114, 114, 1);
        target.end();
    }
    letterbox_t letterbox{};
    require(convert_image_with_letterbox(&source, &target.image, &letterbox, 114) == 0,
            "camera format through common letterbox API");
    require(letterbox.x_pad == 0 && letterbox.y_pad == 128 &&
            std::abs(letterbox.scale - 0.3125f) < 0.001f, "camera letterbox metadata");
    target.begin();
    checkRgb(target, 160, 320, 255, 0, 0, 5);
    checkRgb(target, 480, 320, 0, 0, 255, 5);
    checkRgb(target, 320, 64, 114, 114, 114, 1);
    target.end();
    pool.release_buffer(buffer);
    std::cout << "PASS: 2048x1230 YUYV -> 640x640 RGB letterbox, RGB order and padding" << std::endl;
}

void testLetterbox()
{
    DmaImage source(640, 480, IMAGE_FORMAT_RGB888);
    DmaImage target(640, 640, IMAGE_FORMAT_RGB888);
    source.begin();
    for (int row = 0; row < source.image.height; ++row) {
        for (int column = 0; column < source.image.width; ++column) {
            auto* pixel = source.rgb(column, row);
            pixel[0] = 19;
            pixel[1] = 101;
            pixel[2] = 213;
        }
    }
    source.end();
    letterbox_t letterbox{};
    require(convert_image_with_letterbox(&source.image, &target.image, &letterbox, 114) == 0,
            "shared letterbox API");
    require(letterbox.x_pad == 0 && letterbox.y_pad == 80 &&
            std::abs(letterbox.scale - 1.0f) < 0.001f, "letterbox metadata");
    target.begin();
    checkRgb(target, 320, 320, 19, 101, 213, 2);
    checkRgb(target, 320, 40, 114, 114, 114, 1);
    checkRgb(target, 320, 600, 114, 114, 114, 1);
    target.end();
    std::cout << "PASS: common letterbox API and scale/offset" << std::endl;
}
}

int main()
{
    std::cout << "Platform: " << RGA_TARGET_SOC << "\nRGA: " << querystring(RGA_ALL) << std::endl;
    testResizeWithStride();
    testCameraFormat();
    testLetterbox();
    std::cout << "PASS: RGA static image hardware validation" << std::endl;
    return EXIT_SUCCESS;
}
