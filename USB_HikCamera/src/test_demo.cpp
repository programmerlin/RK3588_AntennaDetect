#include "HikCamera.h"
#include <iostream>
#include <chrono>

int main ()
{
    bool ret;
    cv::Mat img;

    HikCamera uhv(0);
    ret = uhv.Camera_Init();
    if (!ret)
        return 1;

    ret = uhv.Camera_Open();
    if (!ret)
        return 1;
    if (!uhv.start_grabbing())
        return 1;

    const auto start_time = std::chrono::steady_clock::now();
    do {
        ret = uhv.Image_Get(img, 1000);
        if (!ret)
            return 1;
    } while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(2));
    const auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    std::cout << "Capture + convert time: " << duration.count() << "ms" << std::endl;

    if (img.empty()) {
        std::cout << "Image is empty, cannot save!" << std::endl;
        return 1;
    }
    cv::Scalar mean, deviation;
    cv::meanStdDev(img, mean, deviation);
    if (deviation[0] + deviation[1] + deviation[2] <= 0.1) {
        std::cerr << "Camera content is uniform, mean=" << mean << std::endl;
        return 1;
    }

    // Save the image
    cv::Mat bgr;
    cv::cvtColor(img, bgr, cv::COLOR_RGB2BGR);
    bool result = cv::imwrite("hikvision_image.jpg", bgr);
    if (result)
        std::cout << "Image saved successfully!" << std::endl;
    else
        std::cerr << "Failed to save image." << std::endl;

    uhv.stop_grabbing();
    return result && uhv.Camera_Close() ? 0 : 1;
}
