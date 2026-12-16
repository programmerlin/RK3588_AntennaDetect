#pragma once

#include <mutex>
#include <string>
#include <vector>
#include "HikCamera.h"
#include "yolov8.h"

struct DetectionResult {
    std::string className;
    int classId;
    float prop;
    int box[4];
};

class Antenna_Visioner
{
public:
    Antenna_Visioner(const std::string& modelPath, const std::string& labelPath,
                     int width, int height, HikCamera* camera);
    ~Antenna_Visioner();

    Antenna_Visioner(const Antenna_Visioner&) = delete;
    Antenna_Visioner& operator=(const Antenna_Visioner&) = delete;
    Antenna_Visioner(Antenna_Visioner&&) = delete;
    Antenna_Visioner& operator=(Antenna_Visioner&&) = delete;

    bool init_system();
    bool detect_once_rgb(cv::Mat& outputRgb, std::vector<DetectionResult>& outResults);
    bool detect_rgb_frame(const cv::Mat& rgb, cv::Mat& outputRgb,
                          std::vector<DetectionResult>& outResults);
    bool detect_dma_frame(const DmaBuffer_t& rgb, cv::Mat& outputRgb,
                          std::vector<DetectionResult>& outResults);
    cv::Mat& get_rga_mat();

private:
    bool detect_frame(cv::Mat& outputFrame, std::vector<DetectionResult>& outResults,
                      const cv::Mat* modelRgb, const DmaBuffer_t* modelDma = nullptr);
    bool prepare_input(const cv::Mat& rgb);
    void release_resources();

    std::string modelPath_;
    std::string labelPath_;
    int width_;
    int height_;
    HikCamera* HikCamera_;
    rknn_app_context_t rknnAppCtx_{};
    image_buffer_t input_{};
    cv::Mat rgaMat_;
    std::mutex mtx_;
    bool labelsInitialized_ = false;
    bool initialized_ = false;
};
