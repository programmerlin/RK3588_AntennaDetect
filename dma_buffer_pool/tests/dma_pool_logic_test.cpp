#include "dma_buffer_pool.h"
#include "dma_alloc.h"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <utility>

namespace {
std::map<int, std::pair<void*, size_t>> allocations;
int nextFd = 100;
int failAfter = -1;
std::string lastHeap;

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}
}

int dma_buf_alloc(const char* path, size_t size, int* fd, void** address)
{
    lastHeap = path;
    if (failAfter == 0)
        return -1;
    if (failAfter > 0)
        --failAfter;

    *address = std::malloc(size);
    if (!*address)
        return -1;

    *fd = nextFd++;
    allocations.emplace(*fd, std::make_pair(*address, size));
    return 0;
}

void dma_buf_free(size_t size, int* fd, void* address)
{
    const auto found = allocations.find(*fd);
    check(found != allocations.end(), "free used an unknown fd");
    check(found->second.first == address, "free did not receive the mapped address");
    check(found->second.second == size, "free size mismatch");
    std::free(address);
    allocations.erase(found);
    *fd = -1;
}

int main()
{
    {
        DmaBufferPool pool;
        check(!pool.alloc_pool(0, 640, 640, BufferFormat::RGB888), "zero count");
        check(!pool.alloc_pool(-1, 640, 640, BufferFormat::RGB888), "negative count");
        check(!pool.alloc_pool(1, -1, 640, BufferFormat::RGB888), "negative width");
        check(!pool.alloc_pool(1, 639, 640, BufferFormat::YUV422), "odd YUV422 width");
        check(!pool.alloc_pool(1, 640, 639, BufferFormat::NV12), "odd NV12 height");
        check(!pool.alloc_pool(1, std::numeric_limits<int>::max(), 2, BufferFormat::RGB888),
              "size overflow");
        check(allocations.empty(), "invalid requests allocated memory");

        check(pool.alloc_pool(2, 640, 640, BufferFormat::RGB888), "allocate RGB pool");
        check(lastHeap == DMA_HEAP_DMA32_UNCACHE_PATCH, "default heap");
        auto* first = pool.get_buffer();
        auto* second = pool.get_buffer();
        check(first && second && first != second, "get distinct buffers");
        check(first->ifUse.load() && second->ifUse.load(), "buffer use flag");
        check(first->bufferSize == 640 * 640 * 3, "RGB byte count");
        check(pool.get_buffer() == nullptr, "pool exhaustion");
        pool.release_buffer(first);
        check(!first->ifUse.load(), "release flag");
        check(pool.get_buffer() == first, "reacquire released buffer");
        pool.release_buffer(first);
        pool.release_buffer(second);
        pool.destroy_pool();
        check(allocations.empty(), "destroy released all allocations");
        pool.destroy_pool();
        check(pool.get_buffer() == nullptr, "destroy clears pool");

        check(pool.alloc_pool(1, 2048, 1230, BufferFormat::YUV422, "/test/custom-heap"),
              "allocate YUV422 pool");
        check(lastHeap == "/test/custom-heap", "configured heap passed to allocator");
        auto* yuv = pool.get_buffer();
        check(yuv && yuv->bufferSize == 2048 * 1230 * 2, "YUV422 byte count");
        pool.release_buffer(yuv);
        pool.destroy_pool();

        failAfter = 1;
        check(!pool.alloc_pool(3, 640, 480, BufferFormat::NV12), "partial allocation failure");
        check(allocations.empty() && pool.get_buffer() == nullptr, "failure rolls back pool");
        failAfter = -1;
        check(pool.alloc_pool(1, 640, 480, BufferFormat::NV12), "reuse after failure");
        auto* nv12 = pool.get_buffer();
        check(nv12 && nv12->bufferSize == 640 * 480 * 3 / 2, "NV12 byte count");
        pool.release_buffer(nv12);
    }

    check(allocations.empty(), "destructor releases allocations");
    std::cout << "PASS: DMA pool logic (mock allocator)" << std::endl;
    return EXIT_SUCCESS;
}
