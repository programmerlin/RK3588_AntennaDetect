#ifndef WIDGET_H
#define WIDGET_H

#include <QWidget>
#include <QTimer>
#include <QString>
#include <QPixmap>
#include <QFileInfo>
#include <QFileDialog>
#include <QMessageBox>
#include <atomic>
#include <mutex>
#include <thread>

// OpenCV 头文件
#include <opencv2/opencv.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

// Antenna_Visioner 头文件
#include "Antenna_Visioner.h"
#include "HikCamera.h"

// ResMLP 残差多层感知机 (CPU 推理)
#include "ResMLP.h"

// Modbus 串口通信 (RS232 四路电压输出)
#include "ModbusComm.h"

namespace Ui {
class Widget;
}

class Widget : public QWidget   //继承自 QWidget（QT中自带的写好的窗口类）的类Widget
{
    Q_OBJECT    //宏定义，启用QT的信号与槽机制

public:
    explicit Widget(QWidget *parent = nullptr);
    ~Widget();
    bool runSmoke(bool cameraMode, const QString& screenshotPath);
    bool runVideoSmoke();
    bool runCameraBenchmark();

private slots:
    // 原有功能保留
    void on_startBtn_clicked();
    void on_stopBtn_clicked();
    void on_loadImageBtn_clicked();
    void on_saveImageBtn_clicked();
    void on_processImageBtn_clicked();

    // YOLO检测相关槽函数
    void on_yoloDetectBtn_clicked();
    void on_loadModelBtn_clicked();

    // 视频文件检测槽函数
    void on_loadVideoBtn_clicked();
    void processVideoFrame();

    // 相机处理槽函数
    void processCameraFrame();
    void presentPendingCameraFrame();

    // 图像处理相关槽函数
    void applyGrayscale();
    void applyBlur();
    void applyEdgeDetection();
    void applyFilters();
    void adjustBrightness(int value);
    void adjustContrast(int value);

    // 滑块数值显示更新
    void updateBrightnessValue(int value);
    void updateContrastValue(int value);

private:
    Ui::Widget *ui;

protected:
    // 重写resizeEvent以处理窗口大小变化
    void resizeEvent(QResizeEvent *event) override;
    bool eventFilter(QObject *watched, QEvent *event) override;

    // OpenCV 相关成员
    cv::Mat originalImage;    // 原始图像
    cv::Mat processedImage;   // 处理后的图像
    bool imageLoaded;         // 图像是否已加载标志

    // 图像处理参数 (必须声明在 YOLO 成员之前, 以匹配初始化列表顺序)
    int brightnessValue;
    int contrastValue;

    // YOLO检测相关成员
    HikCamera *camera;              // 相机对象
    Antenna_Visioner *visioner;     // 天线检测器
    QTimer *cameraTimer;            // 相机定时器
    std::vector<DetectionResult> detectionResults; // 检测结果
    bool isDetecting;              // 是否正在检测
    bool modelLoaded;              // 模型是否已加载
    QString modelPath;             // 模型文件路径
    QString labelPath;             // 标签文件路径
    QString samplePath_;
    int cameraIndex_ = 0;
    unsigned int cameraBinning_ = 2;
    MvGvspPixelType cameraPixelFormat_ = PixelType_Gvsp_YUV422_YUYV_Packed;
    float cameraExposureUs_ = 0.0f;
    bool cameraFrameDriven_ = false;
    bool cameraDirectRgbInput_ = false;
    std::atomic<int> cameraFrames_{0};
    std::atomic<int> cameraInferenceOk_{0};
    std::atomic<int> cameraInferenceFailed_{0};
    std::atomic<uint64_t> cameraDisplaySkipped_{0};
    std::atomic<bool> cameraBenchmarkActive_{false};
    std::atomic<uint64_t> cameraInferenceNs_{0};
    std::atomic<uint64_t> cameraTimedInferences_{0};
    int cameraDisplaySubmitted_ = 0;
    int cameraDisplayPainted_ = 0;
    int cameraLastPaintedSubmission_ = 0;

    // 视频文件检测相关成员
    cv::VideoCapture* videoCapture_;  // OpenCV 视频捕获对象
    QTimer* videoTimer_;              // 视频帧处理定时器
    bool videoPlaying_;               // 视频是否正在播放
    int videoTotalFrames_;            // 视频总帧数
    int videoCurrentFrame_;           // 当前播放帧号
    int videoProcessed_ = 0;
    int videoInferenceFailed_ = 0;

    // 初始化方法
    void initComponents();
    bool loadYOLOModel();
    void updateModelState();

    // YOLO检测方法
    void performYOLODetection(const cv::Mat& image);
    void displayYOLOResults(int srcW, int srcH);
    void drawDetections(cv::Mat& image);

    // ResMLP 推理: 从真实世界坐标计算电压
    bool computeVoltages(float worldX, float worldY, float voltages[4]);

    // 真实世界坐标转换
    cv::Mat homographyMatrix_;           // 透视变换矩阵 (3x3)
    static constexpr int CAM_NATIVE_WIDTH = 2048;
    static constexpr int CAM_NATIVE_HEIGHT = 1230;
    static constexpr int MODEL_INPUT_SIZE = 640;
    bool initCoordinateTransform();
    bool pixelToRealWorld(float pixelX, float pixelY, int srcW, int srcH, float& worldX, float& worldY);

    // ResMLP 残差 MLP 推理
    resmlp::ResMLP resMLP_;              // 残差 MLP 模型实例
    bool resMLPLoaded_;                  // 模型是否加载成功

    // 图像处理方法
    bool loadImage(const QString& filePath);
    void displayImage(const cv::Mat& image);
    void displayCameraResults(const QString& summary, const QString& detail);
    void updateImageInfo();
    cv::Mat convertToQtFormat(const cv::Mat& image);

    // 相机方法
    struct CameraFrame {
        cv::Mat original;
        cv::Mat processed;
        std::vector<DetectionResult> detections;
        bool attempted = false;
        bool succeeded = false;
    };

    bool startCamera();
    void stopCamera();
    bool verifyCameraRgbInput();
    void cameraProcessingLoop(Antenna_Visioner* detector);
    CameraFrame detectCameraFrame(const cv::Mat& rgb, Antenna_Visioner* detector);
    void presentCameraFrame(CameraFrame frame);

    std::thread cameraWorker_;
    std::atomic<bool> cameraWorkerRunning_{false};
    std::mutex cameraPresentationMutex_;
    CameraFrame pendingCameraFrame_;
    bool cameraPresentationPosted_ = false;

    // 视频方法
    bool startVideoPlayback(const QString& path);
    void stopVideoPlayback();

    // UI 更新方法
    void updateButtonsState();
    void showProcessingTime();
    void updateStatus(const QString& status);
};

#endif // WIDGET_H
