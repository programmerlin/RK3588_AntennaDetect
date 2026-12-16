#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <numeric>
#include <vector>
#if defined(__linux__)
#include <fstream>
#include <string>
#include <sys/resource.h>
#include <unistd.h>
#endif

namespace CameraProfile {
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;

enum class Stage : size_t {
    Callback, Bayer, RgaWait, Rga, DetectWait, PreviewPrep, DmaBind, Npu,
    Decode, Postprocess, DmaRelease, Detect, GuiWait, GuiSubmit, CallbackToPaint, Count
};

struct Profile {
    std::atomic<bool> active{false};
    std::mutex mutex;
    Time started;
    std::array<std::vector<int64_t>, static_cast<size_t>(Stage::Count)> samples;
};

inline Profile& profile()
{
    static Profile state;
    return state;
}

inline void begin()
{
    auto& state = profile();
    std::lock_guard<std::mutex> lock(state.mutex);
    for (auto& samples : state.samples) {
        samples.clear();
        samples.reserve(3000);
    }
    state.started = Clock::now();
    state.active.store(true);
}

inline Time mark()
{
    return profile().active.load(std::memory_order_relaxed) ? Clock::now() : Time{};
}

inline void record(Stage stage, Time start)
{
    auto& state = profile();
    if (start == Time{} || !state.active.load(std::memory_order_relaxed))
        return;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (state.active.load(std::memory_order_relaxed) && start >= state.started)
        state.samples[static_cast<size_t>(stage)].push_back(ns);
}

inline void end()
{
    profile().active.store(false);
}

inline void print()
{
    static const char* const names[] = {
        "sdk_callback", "bayer_demosaic", "wait_for_rga", "rga_letterbox",
        "wait_for_detection", "preview_prepare_rgb", "dma_import_bind", "rknn_run",
        "output_sync_decode", "yolo_postprocess", "dma_restore_release",
        "detection_total", "wait_for_gui", "qt_pixmap_submit", "sdk_callback_to_qt_paint"
    };
    static_assert(sizeof(names) / sizeof(*names) == static_cast<size_t>(Stage::Count), "profile stage count");
    auto& state = profile();
    std::lock_guard<std::mutex> lock(state.mutex);
    for (size_t stage = 0; stage < state.samples.size(); ++stage) {
        auto& samples = state.samples[stage];
        if (samples.empty())
            continue;
        std::sort(samples.begin(), samples.end());
        const size_t percentileIndex = (samples.size() * 95 + 99) / 100 - 1;
        const auto total = std::accumulate(samples.begin(), samples.end(), int64_t{0});
        std::printf("CAMERA_STAGE %s n=%zu mean_ms=%.4f p95_ms=%.4f max_ms=%.4f\n", names[stage],
                    samples.size(), total / (samples.size() * 1e6), samples[percentileIndex] / 1e6,
                    samples.back() / 1e6);
    }
    std::fflush(stdout);
}

#if defined(__linux__)
struct CpuSample {
    uint64_t totalTicks = 0;
    uint64_t idleTicks = 0;
    int64_t processUs = 0;
    long onlineCores = 0;
};

inline CpuSample readCpu()
{
    CpuSample sample;
    std::ifstream stat("/proc/stat");
    std::string label;
    std::array<uint64_t, 8> ticks{};
    struct rusage usage {};
    if (!(stat >> label) || label != "cpu" || getrusage(RUSAGE_SELF, &usage) != 0)
        return sample;
    for (auto& value : ticks) {
        if (!(stat >> value))
            return sample;
    }
    sample.totalTicks = std::accumulate(ticks.begin(), ticks.end(), uint64_t{0});
    sample.idleTicks = ticks[3] + ticks[4];
    sample.processUs = (static_cast<int64_t>(usage.ru_utime.tv_sec) + usage.ru_stime.tv_sec) * 1000000 +
                       usage.ru_utime.tv_usec + usage.ru_stime.tv_usec;
    sample.onlineCores = sysconf(_SC_NPROCESSORS_ONLN);
    return sample;
}

inline void printCpu(const CpuSample& before, const CpuSample& after, double seconds)
{
    if (!before.totalTicks || after.totalTicks <= before.totalTicks || after.idleTicks < before.idleTicks ||
        after.processUs < before.processUs || seconds <= 0 ||
        after.onlineCores <= 0 || before.onlineCores != after.onlineCores)
        return;
    const auto totalTicks = after.totalTicks - before.totalTicks;
    const auto idleTicks = after.idleTicks - before.idleTicks;
    if (idleTicks > totalTicks)
        return;
    const double processPct = (after.processUs - before.processUs) / (seconds * 1e4);
    const double systemPct = 100.0 * (totalTicks - idleTicks) / totalTicks;
    std::printf("CAMERA_CPU cores=%ld process_one_core=%.2f%% process_all_cores=%.2f%% system=%.2f%%\n",
                after.onlineCores, processPct, processPct / after.onlineCores, systemPct);
    std::fflush(stdout);
}
#endif
}
