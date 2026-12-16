#include "Antenna_Visioner.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

namespace {
const char* modelPath = "./yolov8_model/best.rknn";
const char* labelPath = "./yolov8_model/antenna.txt";

bool fail(const char* reason)
{
    std::cerr << "FAIL: " << reason << std::endl;
    return false;
}

bool validResults(const cv::Mat& image, const std::vector<DetectionResult>& results)
{
    for (const auto& item : results) {
        if (item.classId != 0 || item.className != "antenna" ||
            !std::isfinite(item.prop) || item.prop < BOX_THRESH || item.prop > 1 ||
            item.box[0] < 0 || item.box[1] < 0 ||
            item.box[2] >= image.cols || item.box[3] >= image.rows ||
            item.box[0] >= item.box[2] || item.box[1] >= item.box[3])
            return false;
    }
    return true;
}

bool sameResults(const std::vector<DetectionResult>& a,
                 const std::vector<DetectionResult>& b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].classId != b[i].classId || std::abs(a[i].prop - b[i].prop) > 0.03f)
            return false;
        for (int j = 0; j < 4; ++j)
            if (std::abs(a[i].box[j] - b[i].box[j]) > 4)
                return false;
    }
    return true;
}

bool restorePool(DmaBufferPool& pool)
{
    std::vector<DmaBuffer_t*> buffers;
    for (int i = 0; i < 4; ++i) {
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

bool runImage(const char* imagePath)
{
    Antenna_Visioner visioner(modelPath, labelPath, 640, 640, nullptr);
    if (!visioner.init_system())
        return fail("initialize model without a camera");

    const cv::Mat inputBgr = cv::imread(imagePath, cv::IMREAD_COLOR);
    if (inputBgr.empty())
        return fail("read sample image");
    cv::Mat original;
    cv::cvtColor(inputBgr, original, cv::COLOR_BGR2RGB);
    cv::Mat frame = original.clone();
    std::vector<DetectionResult> first;
    if (!visioner.detect_once_rgb(frame, first) || !validResults(frame, first) || first.empty())
        return fail("positive static sample");

    for (const auto& item : first)
        std::cout << "IMAGE " << item.className << " confidence=" << item.prop
                  << " box=" << item.box[0] << "," << item.box[1] << ","
                  << item.box[2] << "," << item.box[3] << std::endl;

    cv::Mat outputBgr;
    cv::cvtColor(frame, outputBgr, cv::COLOR_RGB2BGR);
    if (!cv::imwrite("visioner_static.jpg", outputBgr))
        return fail("save static result");

    cv::Mat blank(original.size(), CV_8UC3, cv::Scalar(0, 0, 0));
    std::vector<DetectionResult> results = first;
    if (!visioner.detect_once_rgb(blank, results) || !results.empty())
        return fail("negative frame retained an old detection");

    cv::Mat parent(original.rows, original.cols + 16, CV_8UC3, cv::Scalar(123, 123, 123));
    cv::Mat roi = parent(cv::Rect(0, 0, original.cols, original.rows));
    original.copyTo(roi);
    if (roi.isContinuous() || !visioner.detect_once_rgb(roi, results) ||
        !validResults(roi, results) || !sameResults(first, results))
        return fail("non-contiguous OpenCV image");

    cv::Mat empty;
    if (visioner.detect_once_rgb(empty, results) || !results.empty())
        return fail("invalid input did not clear results");

    std::cout << "PASS: standalone RGB input, positive/negative images and stride regression" << std::endl;
    return true;
}

bool runCamera(int cameraIndex, int seconds, int rounds)
{
    HikCamera camera(cameraIndex);
    Antenna_Visioner visioner(modelPath, labelPath, 640, 640, &camera);
    if (!visioner.init_system())
        return fail("initialize camera and model");
    cv::Mat rgb;
    auto& frame = visioner.get_rga_mat();
    std::vector<DetectionResult> results;
    cv::Mat preview;
    bool everyRoundDetected = true;

    for (int round = 0; round < rounds; ++round) {
        if (!camera.start_grabbing())
            return fail("start camera");
        const auto start = std::chrono::steady_clock::now();
        const auto settle = start + std::chrono::seconds(2);
        const auto deadline = settle + std::chrono::seconds(seconds);
        const auto before = camera.stats();
        int frames = 0;
        int positive = 0;
        double latencySum = 0;
        double latencyMax = 0;
        float maxConfidence = 0;
        while (std::chrono::steady_clock::now() < deadline) {
            if (!camera.get_converted_frame(rgb, 0)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            if (rgb.type() != CV_8UC3 || rgb.cols != 640 || rgb.rows != 640)
                return fail("unexpected camera RGB frame layout");
            if (std::chrono::steady_clock::now() < settle)
                continue;
            rgb.copyTo(frame);
            const auto begin = std::chrono::steady_clock::now();
            if (!visioner.detect_once_rgb(frame, results) || !validResults(frame, results))
                return fail("camera inference or bounding box");
            const double latency = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - begin).count();
            latencySum += latency;
            if (latency > latencyMax)
                latencyMax = latency;
            ++frames;
            if (!results.empty()) {
                ++positive;
                preview = frame.clone();
                for (const auto& item : results)
                    if (item.prop > maxConfidence)
                        maxConfidence = item.prop;
            }
            if (preview.empty())
                preview = frame.clone();
        }
        camera.stop_grabbing();
        const auto after = camera.stats();
        std::cout << "ROUND " << round + 1
                  << " received=" << after.received - before.received
                  << " rga=" << after.hardwareConverted - before.hardwareConverted
                  << " inference=" << frames << " positive=" << positive
                  << " inference_fps=" << double(frames) / seconds
                  << " confidence_max=" << maxConfidence
                  << " inference_avg_ms=" << (frames ? latencySum / frames : 0)
                  << " inference_max_ms=" << latencyMax
                  << " cpu=" << after.cpuConverted - before.cpuConverted
                  << " invalid=" << after.invalid - before.invalid
                  << " dropped=" << after.dropped - before.dropped
                  << " conversion_failed=" << after.conversionFailed - before.conversionFailed
                  << std::endl;
        everyRoundDetected = everyRoundDetected && positive > 0;
        if (frames < 5 || after.hardwareConverted - before.hardwareConverted < static_cast<uint64_t>(frames) ||
            after.cpuConverted != before.cpuConverted ||
            after.invalid != before.invalid || after.conversionFailed != before.conversionFailed ||
            !camera.yoloTaskQueue.empty() || camera.get_converted_frame(rgb, 0) ||
            !restorePool(camera.sourcePool) || !restorePool(camera.yoloPool))
            return fail("camera/RGA/NPU pipeline or DMA pool recycling");
    }

    if (preview.empty())
        return fail("no camera image to save");
    cv::Mat previewBgr;
    cv::cvtColor(preview, previewBgr, cv::COLOR_RGB2BGR);
    if (!cv::imwrite("visioner_camera.jpg", previewBgr) || !camera.Camera_Close())
        return fail("save image or close camera");
    if (!everyRoundDetected)
        return fail("no antenna detection in at least one round (check scene and model)");
    std::cout << "PASS: actual camera -> DMA -> RGA -> RKNN -> RGB detection result" << std::endl;
    return true;
}
}

int main(int argc, char** argv)
{
    if (argc == 1 || (argc >= 2 && std::string(argv[1]) == "image" && argc <= 3))
        return runImage(argc == 3 ? argv[2] : "./yolov8_model/antenna.jpg") ? EXIT_SUCCESS : EXIT_FAILURE;
    if (argc == 5 && std::string(argv[1]) == "camera") {
        const int index = std::atoi(argv[2]);
        const int seconds = std::atoi(argv[3]);
        const int rounds = std::atoi(argv[4]);
        if (index >= 0 && seconds >= 2 && seconds <= 120 && rounds >= 1 && rounds <= 10)
            return runCamera(index, seconds, rounds) ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    std::cerr << "Usage: Antenna_Visioner_demo image [sample.jpg] | camera <index> <seconds> <rounds>" << std::endl;
    return EXIT_FAILURE;
}
