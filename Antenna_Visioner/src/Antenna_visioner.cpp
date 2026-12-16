#include "Antenna_Visioner.h"
#include "dma_alloc.h"
#include "image_utils.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

Antenna_Visioner::Antenna_Visioner(const std::string& modelPath,
                                   const std::string& labelPath,
                                   int width, int height, HikCamera* camera)
    : modelPath_(modelPath), labelPath_(labelPath),
      width_(width), height_(height), HikCamera_(camera)
{
    input_.fd = -1;
}

Antenna_Visioner::~Antenna_Visioner()
{
    release_resources();
}

void Antenna_Visioner::release_resources()
{
    initialized_ = false;
    if (input_.virt_addr)
        dma_buf_free(input_.size, &input_.fd, input_.virt_addr);
    input_ = {};
    input_.fd = -1;
    rgaMat_.release();
    release_yolov8_model(&rknnAppCtx_);
    if (labelsInitialized_) {
        deinit_post_process();
        labelsInitialized_ = false;
    }
}

bool Antenna_Visioner::init_system()
{
    std::lock_guard<std::mutex> lock(mtx_);
    if (initialized_)
        return true;
    if (width_ <= 0 || height_ <= 0)
        return false;

    set_label_path(labelPath_);
    if (init_post_process() != 0)
        return false;
    labelsInitialized_ = true;

    if (init_yolov8_model(modelPath_.c_str(), &rknnAppCtx_) != 0) {
        release_resources();
        return false;
    }

    try {
        rgaMat_.create(height_, width_, CV_8UC3);
    } catch (const cv::Exception& e) {
        std::fprintf(stderr, "Failed to allocate display frame: %s\n", e.what());
        release_resources();
        return false;
    }

    if (HikCamera_) {
        HikCamera_->open_grab_callback();
        if (!HikCamera_->Camera_Init() || !HikCamera_->Camera_Open()) {
            release_resources();
            return false;
        }
    }
    initialized_ = true;
    return true;
}

bool Antenna_Visioner::prepare_input(const cv::Mat& rgb)
{
    if (rgb.cols > std::numeric_limits<int>::max() - 15)
        return false;
    if (!input_.virt_addr || input_.width != rgb.cols || input_.height != rgb.rows) {
        image_buffer_t next{};
        next.fd = -1;
        next.width = rgb.cols;
        next.height = rgb.rows;
        next.width_stride = (rgb.cols + 15) & ~15;
        next.height_stride = rgb.rows;
        next.format = IMAGE_FORMAT_RGB888;
        next.size = get_image_size(&next);
        void* address = nullptr;
        if (next.size <= 0 ||
            dma_buf_alloc(DMA_HEAP_DMA32_UNCACHE_PATCH, next.size, &next.fd, &address) != 0)
            return false;
        next.virt_addr = static_cast<unsigned char*>(address);
        if (input_.virt_addr)
            dma_buf_free(input_.size, &input_.fd, input_.virt_addr);
        input_ = next;
    }

    if (dma_sync_device_to_cpu(input_.fd) != 0)
        return false;
    bool copied = false;
    try {
        std::memset(input_.virt_addr, 0, input_.size);
        cv::Mat dmaRgb(input_.height, input_.width, CV_8UC3, input_.virt_addr,
                    static_cast<size_t>(input_.width_stride) * 3);
        rgb.copyTo(dmaRgb);
        copied = dmaRgb.data == input_.virt_addr;
    } catch (const cv::Exception& e) {
        std::fprintf(stderr, "Copy RGB to RGA input failed: %s\n", e.what());
    }
    const int synced = dma_sync_cpu_to_device(input_.fd);
    return copied && synced == 0;
}

bool Antenna_Visioner::detect_once_rgb(cv::Mat& outputRgb, std::vector<DetectionResult>& outResults)
{
    return detect_frame(outputRgb, outResults, nullptr);
}

bool Antenna_Visioner::detect_rgb_frame(const cv::Mat& rgb, cv::Mat& outputRgb,
                                      std::vector<DetectionResult>& outResults)
{
    return detect_frame(outputRgb, outResults, &rgb);
}

bool Antenna_Visioner::detect_dma_frame(const DmaBuffer_t& rgb, cv::Mat& outputRgb,
                                       std::vector<DetectionResult>& outResults)
{
    return detect_frame(outputRgb, outResults, nullptr, &rgb);
}

bool Antenna_Visioner::detect_frame(cv::Mat& outputFrame, std::vector<DetectionResult>& outResults,
                                  const cv::Mat* modelRgb, const DmaBuffer_t* modelDma)
{
    std::lock_guard<std::mutex> lock(mtx_);
    outResults.clear();
    if (!initialized_ || outputFrame.empty() || outputFrame.dims != 2 ||
        outputFrame.type() != CV_8UC3)
        return false;

    object_detect_result_list detections{};
    int status;
    if (modelDma) {
        if (modelDma->width != rknnAppCtx_.model_width || modelDma->height != rknnAppCtx_.model_height ||
            modelDma->width != outputFrame.cols || modelDma->height != outputFrame.rows ||
            modelDma->bufferSize <= 0)
            return false;
        status = inference_yolov8_dma_rgb(&rknnAppCtx_, modelDma->dmaFd, modelDma->virtAddr,
                                          modelDma->bufferSize, modelDma->width * 3, &detections);
    } else if (modelRgb) {
        if (modelRgb->empty() || modelRgb->type() != CV_8UC3 || modelRgb->dims != 2 ||
            modelRgb->size() != outputFrame.size() ||
            modelRgb->cols != rknnAppCtx_.model_width || modelRgb->rows != rknnAppCtx_.model_height)
            return false;
        status = inference_yolov8_rgb(&rknnAppCtx_, modelRgb->data, modelRgb->step[0], &detections);
    } else {
        if (!prepare_input(outputFrame))
            return false;
        status = inference_yolov8_model(&rknnAppCtx_, &input_, &detections, true);
    }
    if (status != 0 || detections.count < 0 || detections.count > OBJ_NUMB_MAX_SIZE)
        return false;

    std::vector<DetectionResult> results;
    for (int i = 0; i < detections.count; ++i) {
        const auto& detection = detections.results[i];
        if (detection.cls_id < 0 || detection.cls_id >= OBJ_CLASS_NUM ||
            !std::isfinite(detection.prop) || detection.prop < 0 || detection.prop > 1)
            return false;

        const int x1 = std::max(0, std::min(outputFrame.cols - 1, detection.box.left));
        const int y1 = std::max(0, std::min(outputFrame.rows - 1, detection.box.top));
        const int x2 = std::max(0, std::min(outputFrame.cols - 1, detection.box.right));
        const int y2 = std::max(0, std::min(outputFrame.rows - 1, detection.box.bottom));
        if (x2 <= x1 || y2 <= y1)
            continue;
        results.push_back({coco_cls_to_name(detection.cls_id), detection.cls_id,
                           detection.prop, {x1, y1, x2, y2}});
    }

    for (const auto& result : results) {
        cv::rectangle(outputFrame, cv::Point(result.box[0], result.box[1]),
                      cv::Point(result.box[2], result.box[3]), cv::Scalar(0, 0, 255), 3);
        const std::string label = cv::format("%s %.1f%%", result.className.c_str(),
                                             result.prop * 100.0f);
        cv::putText(outputFrame, label,
                    cv::Point(result.box[0], std::max(12, result.box[1] - 5)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 1);
    }
    outResults.swap(results);
    return true;
}

cv::Mat& Antenna_Visioner::get_rga_mat()
{
    return rgaMat_;
}
