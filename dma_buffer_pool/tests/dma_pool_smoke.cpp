#include "dma_buffer_pool.h"
#include "dma_alloc.h"

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <iostream>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

namespace {
struct BufferRecord {
    int fd;
    void* address;
};

int countOpenFds()
{
    DIR* directory = opendir("/proc/self/fd");
    if (!directory)
        return -1;
    int count = 0;
    while (const auto* entry = readdir(directory)) {
        if (entry->d_name[0] != '.')
            ++count;
    }
    closedir(directory);
    return count;
}

bool testPool(const char* heap, int width, int height, BufferFormat format, int expectedSize)
{
    DmaBufferPool pool;
    if (!pool.alloc_pool(4, width, height, format, heap))
        return false;

    std::vector<DmaBuffer_t*> buffers;
    std::vector<BufferRecord> records;
    for (int index = 0; index < 4; ++index) {
        auto* buffer = pool.get_buffer();
        if (!buffer || buffer->dmaFd < 0 || !buffer->virtAddr ||
            buffer->bufferSize != expectedSize || buffer->width != width ||
            buffer->height != height || !buffer->ifUse.load())
            return false;
        for (const auto& record : records) {
            if (record.fd == buffer->dmaFd || record.address == buffer->virtAddr)
                return false;
        }

        if (dma_sync_device_to_cpu(buffer->dmaFd) != 0) {
            std::cerr << "DMA sync START failed: " << std::strerror(errno) << std::endl;
            return false;
        }
        std::memset(buffer->virtAddr, index + 1, buffer->bufferSize);
        if (dma_sync_cpu_to_device(buffer->dmaFd) != 0) {
            std::cerr << "DMA sync END failed: " << std::strerror(errno) << std::endl;
            return false;
        }
        buffers.push_back(buffer);
        records.push_back({buffer->dmaFd, buffer->virtAddr});
    }

    if (pool.get_buffer() != nullptr)
        return false;

    for (size_t index = 0; index < buffers.size(); ++index) {
        auto* buffer = buffers[index];
        if (dma_sync_device_to_cpu(buffer->dmaFd) != 0)
            return false;
        const auto* bytes = static_cast<const unsigned char*>(buffer->virtAddr);
        bool dataMatches = true;
        for (int byte = 0; byte < buffer->bufferSize; ++byte) {
            if (bytes[byte] != index + 1) {
                dataMatches = false;
                break;
            }
        }
        if (dma_sync_cpu_to_device(buffer->dmaFd) != 0 || !dataMatches)
            return false;
        pool.release_buffer(buffer);
    }

    for (int iteration = 0; iteration < 100; ++iteration) {
        auto* buffer = pool.get_buffer();
        if (!buffer || !buffer->ifUse.load())
            return false;
        pool.release_buffer(buffer);
    }

    pool.destroy_pool();
    const long pageSize = sysconf(_SC_PAGESIZE);
    if (pageSize <= 0)
        return false;
    for (const auto& record : records) {
        errno = 0;
        if (fcntl(record.fd, F_GETFD) != -1 || errno != EBADF) {
            std::cerr << "DMA fd not closed" << std::endl;
            return false;
        }
        unsigned char resident = 0;
        errno = 0;
        if (mincore(record.address, static_cast<size_t>(pageSize), &resident) != -1 ||
            errno != ENOMEM) {
            std::cerr << "DMA mapping not released" << std::endl;
            return false;
        }
    }

    return pool.get_buffer() == nullptr;
}
}

int main(int argc, char** argv)
{
    if (argc > 2) {
        std::cerr << "Usage: dma_pool_smoke [dma-heap-path]" << std::endl;
        return EXIT_FAILURE;
    }
    const char* heap = argc == 2 ? argv[1] : DMA_HEAP_DMA32_UNCACHE_PATCH;
    std::cout << "Platform: " << DMA_TARGET_SOC << ", heap: " << heap << std::endl;

    const int initialFds = countOpenFds();
    if (initialFds < 0)
        return EXIT_FAILURE;

    for (int iteration = 0; iteration < 5; ++iteration) {
        if (!testPool(heap, 2048, 1230, BufferFormat::YUV422, 2048 * 1230 * 2) ||
            !testPool(heap, 640, 640, BufferFormat::RGB888, 640 * 640 * 3) ||
            !testPool(heap, 640, 480, BufferFormat::NV12, 640 * 480 * 3 / 2)) {
            std::cerr << "FAIL: DMA pool iteration " << iteration + 1 << std::endl;
            return EXIT_FAILURE;
        }
    }

    for (int iteration = 0; iteration < 3; ++iteration) {
        DmaBufferPool pool;
        if (pool.alloc_pool(1, 640, 640, BufferFormat::RGB888, "/dev/null")) {
            std::cerr << "FAIL: invalid DMA heap accepted" << std::endl;
            return EXIT_FAILURE;
        }
    }

    if (countOpenFds() != initialFds) {
        std::cerr << "FAIL: file descriptor count changed" << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "PASS: DMA allocation, mapping, cache sync, reuse and cleanup" << std::endl;
    return EXIT_SUCCESS;
}
