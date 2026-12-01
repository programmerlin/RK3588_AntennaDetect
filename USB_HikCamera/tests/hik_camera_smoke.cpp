#include "HikCamera.h"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

namespace {
bool restorePool(DmaBufferPool& pool)
{
    std::vector<DmaBuffer_t*> buffers;
    for (int index = 0; index < 4; ++index) {
        auto* buffer = pool.get_buffer();
        if (!buffer)
            break;
        buffers.push_back(buffer);
    }
    auto* extra = pool.get_buffer();
    const bool complete = buffers.size() == 4 && !extra;
    if (extra)
        pool.release_buffer(extra);
    for (auto* buffer : buffers)
        pool.release_buffer(buffer);
    return complete;
}

bool checkFrame(const cv::Mat& frame)
{
    if (frame.empty() || frame.cols != 640 || frame.rows != 640 || frame.type() != CV_8UC3) {
        std::cerr << "Unexpected frame layout " << frame.cols << "x" << frame.rows
                  << " type=" << frame.type() << std::endl;
        return false;
    }
    const cv::Vec3b padding = frame.at<cv::Vec3b>(30, 320);
    if (padding[0] != 114 || padding[1] != 114 || padding[2] != 114) {
        std::cerr << "Padding RGB=" << int(padding[0]) << "," << int(padding[1])
                  << "," << int(padding[2]) << std::endl;
        return false;
    }
    cv::Scalar mean;
    cv::Scalar deviation;
    cv::meanStdDev(frame(cv::Rect(0, 128, 640, 384)), mean, deviation);
    if (deviation[0] + deviation[1] + deviation[2] <= 0.1) {
        std::cerr << "Camera content is uniform, mean=" << mean << std::endl;
        return false;
    }
    return true;
}

bool fail(const char* message)
{
    std::cerr << "FAIL: " << message << std::endl;
    return false;
}

bool runCamera(int cameraIndex, int seconds, int rounds)
{
    HikCamera camera(cameraIndex);
    camera.open_grab_callback();
    if (!camera.Camera_Init() || !camera.Camera_Open())
        return fail("initialize/open callback camera");

    cv::Mat frame;
    for (int round = 0; round < rounds; ++round) {
        if (!camera.start_grabbing())
            return fail("start capture");
        const auto start = std::chrono::steady_clock::now();
        const auto deadline = start + std::chrono::seconds(seconds);
        const auto settle = start + std::chrono::seconds(1);
        const auto before = camera.stats();
        int frames = 0;
        while (std::chrono::steady_clock::now() < deadline) {
            if (camera.get_converted_frame(frame, 0)) {
                if (std::chrono::steady_clock::now() >= settle && !checkFrame(frame))
                    return fail("invalid converted RGB frame/padding");
                ++frames;
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        camera.stop_grabbing();
        camera.stop_grabbing();
        const auto after = camera.stats();
        const auto received = after.received - before.received;
        const auto hardware = after.hardwareConverted - before.hardwareConverted;
        const auto cpu = after.cpuConverted - before.cpuConverted;
        const auto invalid = after.invalid - before.invalid;
        const auto dropped = after.dropped - before.dropped;
        const auto failed = after.conversionFailed - before.conversionFailed;
        std::cout << "ROUND " << round + 1 << " received=" << received
                  << " consumer=" << frames << " rga=" << hardware
                  << " cpu=" << cpu << " invalid=" << invalid
                  << " dropped=" << dropped << " failed=" << failed
                  << " consumer_fps=" << double(frames) / seconds << std::endl;
        if (frames < 5 || hardware < static_cast<uint64_t>(frames) ||
            cpu || invalid || failed || !camera.yoloTaskQueue.empty() ||
            !restorePool(camera.sourcePool) || !restorePool(camera.yoloPool))
            return fail("capture or buffer recycling");
        if (camera.get_converted_frame(frame, 0))
            return fail("stale frame after stopping");
    }

    cv::Mat bgr;
    cv::cvtColor(frame, bgr, cv::COLOR_RGB2BGR);
    if (!cv::imwrite("hik_camera_smoke.jpg", bgr))
        return fail("save camera preview");
    if (!camera.Camera_Close())
        return fail("close camera");
    return true;
}
}

int main(int argc, char** argv)
{
    const int cameraIndex = argc > 1 ? std::atoi(argv[1]) : 0;
    const int seconds = argc > 2 ? std::atoi(argv[2]) : 5;
    const int rounds = argc > 3 ? std::atoi(argv[3]) : 3;
    if (argc > 4 || cameraIndex < 0 || seconds < 2 || seconds > 120 || rounds < 1 || rounds > 20)
        return EXIT_FAILURE;
    if (!runCamera(cameraIndex, seconds, rounds))
        return EXIT_FAILURE;
    std::cout << "PASS: HikCamera callback capture, RGA RGB letterbox and repeated stop/start" << std::endl;
    return EXIT_SUCCESS;
}
