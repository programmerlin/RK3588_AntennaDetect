#include "../include/widget.h"
#include "ui_widget.h"
#include "calibration_page.h"
#include <QStackedLayout>
#include "dma_alloc.h"
#if defined(ANTENNA_CAMERA_PROFILE)
#include "camera_profile.h"
#endif
#include <QFileDialog>
#include <QMessageBox>
#include <QPixmap>
#include <QFileInfo>
#include <QDebug>
#include <QElapsedTimer>
#include <QEvent>
#include <QResizeEvent>
#include <QApplication>
#include <QDir>
#include <QSettings>
#include <QEventLoop>
#include <QScreen>
#include <QSignalBlocker>
#include <QTemporaryDir>
#include <QPushButton>
#include <algorithm>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace {
bool writeRgbImage(const QString& path, const cv::Mat& rgb)
{
    if (rgb.empty() || rgb.type() != CV_8UC3)
        return false;
    cv::Mat bgr;
    cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
    return cv::imwrite(path.toStdString(), bgr);
}
}

Widget::Widget(QWidget *parent) :
    QWidget(parent),
    ui(new Ui::Widget),
    imageLoaded(false),
    brightnessValue(0),
    contrastValue(0),
    camera(nullptr),
    visioner(nullptr),
    cameraTimer(nullptr),
    isDetecting(false),
    modelLoaded(false),
    videoCapture_(nullptr),
    videoTimer_(nullptr),
    videoPlaying_(false),
    videoTotalFrames_(0),
    videoCurrentFrame_(0),
    resMLPLoaded_(false)
{
    ui->setupUi(this);

    const QDir appDir(QApplication::applicationDirPath());
    QSettings settings(appDir.filePath("qt-device.ini"), QSettings::IniFormat);
    const int configuredWidth = settings.value("display/width", 1024).toInt();
    const int configuredHeight = settings.value("display/height", 600).toInt();
    setFixedSize(configuredWidth > 0 ? configuredWidth : 1024,
                 configuredHeight > 0 ? configuredHeight : 600);
    cameraIndex_ = qMax(0, settings.value("camera/index", 0).toInt());
    const unsigned int configuredBinning = settings.value("camera/binning", 2).toUInt();
    cameraBinning_ = configuredBinning > 0 ? configuredBinning : 2;
    const QString pixelFormat = settings.value("camera/pixel_format", "yuyv422").toString().trimmed().toLower();
    if (pixelFormat == "bayergr8")
        cameraPixelFormat_ = PixelType_Gvsp_BayerGR8;
    else if (pixelFormat != "yuyv422")
        qWarning() << "Unsupported camera pixel format" << pixelFormat << "using YUYV422";
    cameraExposureUs_ = settings.value("camera/exposure_us", 0.0).toFloat();
    cameraFrameDriven_ = settings.value("camera/frame_driven", false).toBool();
    cameraDirectRgbInput_ = settings.value("camera/direct_rgb_input", false).toBool();
#if defined(TARGET_SOC_RK3588)
    cameraUsb3ExposureUs_ = settings.value("camera/usb3_exposure_us", 0.0).toFloat();
    const auto sharedDmaOverride = qgetenv("ANTENNA_SHARED_DMA");
    const bool sharedDmaEnabled = sharedDmaOverride == "1" ||
        (sharedDmaOverride != "0" && settings.value("camera/shared_dma", false).toBool());
    cameraSharedDma_ = cameraFrameDriven_ && cameraDirectRgbInput_ &&
                       sharedDmaEnabled;
#endif
    modelPath = appDir.filePath(settings.value("models/yolo", "yolov8_model/best.rknn").toString());
    labelPath = appDir.filePath(settings.value("models/labels", "yolov8_model/antenna.txt").toString());
    samplePath_ = appDir.filePath(settings.value("models/sample", "yolov8_model/antenna.jpg").toString());

    // 设置初始状态
    ui->stopBtn->setEnabled(false);
    ui->saveImageBtn->setEnabled(false);
    ui->processImageBtn->setEnabled(false);
    ui->yoloDetectBtn->setEnabled(false);
    ui->yoloDetectMiniBtn->setEnabled(false);
    ui->loadVideoBtn->setEnabled(false);

    // setupUi 已连接命名槽及 .ui 中显式声明的信号，避免重复执行。

    // 设置滑块范围
    ui->brightnessSlider->setRange(-100, 100);
    ui->contrastSlider->setRange(-100, 100);

    // 连接滑块值变化信号以更新显示值
    connect(ui->brightnessSlider, &QSlider::valueChanged, this, &Widget::updateBrightnessValue);
    connect(ui->contrastSlider, &QSlider::valueChanged, this, &Widget::updateContrastValue);

    // 设置初始状态文本
    ui->statusLabel->setText("就绪 - 请加载模型和图片开始检测");
    ui->resultsTextEdit->setText(
        "天线检测系统 v2.0\n"
        "━━━━━━━━━━━━━━━━━━\n"
        "功能说明：\n"
        "1. [加载模型] - 选择 YOLO 模型(.rknn)和标签文件(.txt)\n"
        "2. [加载图片] - 选择待检测的图片\n"
        "3. [YOLO检测] - 执行天线目标检测\n"
        "4. [开始检测] - 启动USB相机实时检测\n"
        "5. 右侧面板支持 OpenCV 图像处理"
    );

    // 设置图像标签的初始状态
    ui->imageLabel->setMinimumSize(1, 1);
    ui->imageLabel->setScaledContents(false);
    ui->imageLabel->setAlignment(Qt::AlignCenter);
    ui->imageLabel->setText("等待图像加载...");

    // 初始化相机定时器（用于实时检测）
    cameraTimer = new QTimer(this);
    const int configuredInterval = settings.value("camera/poll_interval_ms", 100).toInt();
    cameraTimer->setInterval(configuredInterval > 0 ? configuredInterval : 100);
    if (cameraTimer->interval() < 100)
        cameraTimer->setTimerType(Qt::PreciseTimer);
    connect(cameraTimer, &QTimer::timeout, this, &Widget::processCameraFrame);

    // 初始化视频定时器（用于视频文件检测）
    videoTimer_ = new QTimer(this);
    videoTimer_->setInterval(33); // ~30fps
    connect(videoTimer_, &QTimer::timeout, this, &Widget::processVideoFrame);

    auto home = new QWidget(this);
    home->setLayout(ui->mainVerticalLayout);
    pages_ = new QStackedLayout(this);
    pages_->setContentsMargins(0,0,0,0);
    pages_->addWidget(home);
    calibration_ = new CalibrationPage(appDir.filePath("calibration"),this);
    pages_->addWidget(calibration_);
    ui->mainVerticalLayout->removeWidget(ui->titleLabel);
    auto bar = new QHBoxLayout;
    bar->addWidget(ui->titleLabel,1);
#if defined(TARGET_SOC_RK3588)
    const bool simulatePower=QApplication::arguments().contains("--smoke-power");
    if (simulatePower || (settings.value("serial/mode","offline").toString()=="manual" &&
        QApplication::arguments().size()==1)) {
        if (!simulatePower)
            powerDevice_=settings.value("serial/device","auto").toString().trimmed();
        bool intervalValid = false;
        const int interval = settings.value("serial/min_write_interval_ms", powerWriteIntervalMs_).toInt(&intervalValid);
        if (intervalValid && interval >= 0)
            powerWriteIntervalMs_ = interval;
        powerButton_=new QPushButton("开始下发 CH7–10");
        powerButton_->setMinimumSize(160,32);
        powerButton_->setEnabled(false);
        powerButton_->setStyleSheet("QPushButton {background:#136850;color:white;font-size:15px;border-radius:4px;}"
                                    "QPushButton:disabled {background:#8898a4;}"
                                    "QPushButton:checked {background:#ae3824;}");
        powerButton_->setCheckable(true);
        bar->addWidget(powerButton_);
        if (!simulatePower)
            connect(powerButton_,&QPushButton::clicked,this,&Widget::togglePower);
        powerTimer_=new QTimer(this);
        powerTimer_->setTimerType(Qt::PreciseTimer);
        connect(powerTimer_,&QTimer::timeout,this,[this] {
            if (power_) power_->tick();
            refreshPower();
        });
        powerTimer_->start(simulatePower || powerWriteIntervalMs_ < 20 ? 5 : 20);
    }
#endif
    calibrationButton_ = new QPushButton("相机标定");
    calibrationButton_->setMinimumSize(150,32);
    calibrationButton_->setStyleSheet("QPushButton {background:#126796;color:white;font-size:15px;border-radius:4px;}"
                                     "QPushButton:disabled {background:#97a8b3;}");
    bar->addWidget(calibrationButton_);
    ui->mainVerticalLayout->insertLayout(0,bar);
    connect(calibrationButton_,&QPushButton::clicked,this,&Widget::openCalibration);
    connect(calibration_,&CalibrationPage::leave,this,[this]{
        pages_->setCurrentIndex(0);
        refreshCalibrationStatus();
        displayCameraResults("等待实时检测","等待下一帧");
    });

    // 初始化 ResMLP 模型（加载权重）
    resMLPLoaded_ = false;
    const QString resMLPWeightPath = appDir.filePath(settings.value("models/resmlp", "model/ResMLP.weights").toString());
    if (resMLP_.load(resMLPWeightPath.toStdString())) {
        resMLPLoaded_ = true;
        qDebug() << "[ResMLP] 模型加载成功:" << resMLPWeightPath;
    } else {
        qWarning() << "[ResMLP] 模型加载失败:" << resMLPWeightPath;
    }

    refreshPower();
    if (QFileInfo::exists(modelPath) && QFileInfo::exists(labelPath))
        modelLoaded = loadYOLOModel();
    updateModelState();
    updateStatus(modelLoaded ? "就绪 - YOLO 模型已加载" : "就绪 - 请加载 YOLO 模型");
}

Widget::~Widget()
{
    // 停止视频播放
    stopVideoPlayback();
    if (videoTimer_) {
        delete videoTimer_;
        videoTimer_ = nullptr;
    }

    stopCamera();

    // 先释放 visioner (其析构会释放模型和DMA内存, 但不关闭相机)
    if (visioner) {
        delete visioner;
        visioner = nullptr;
    }

    // 再关闭并释放相机
    if (camera) {
        camera->Camera_Close();
        delete camera;
        camera = nullptr;
    }

    delete ui;
}

// ============================================================
//  YOLO 模型加载
// ============================================================

void Widget::on_loadModelBtn_clicked()
{
    if (isDetecting)
        return;

    // 选择 RKNN 模型文件
    QString selectedModelPath = QFileDialog::getOpenFileName(
        this,
        "选择 YOLO 模型文件",
        QFileInfo(modelPath).absolutePath(),
        "RKNN 模型 (*.rknn);;所有文件 (*)"
    );

    if (selectedModelPath.isEmpty()) {
        return;
    }

    // 选择标签文件
    QString selectedLabelPath = QFileDialog::getOpenFileName(
        this,
        "选择标签文件",
        QFileInfo(selectedModelPath).absolutePath(),
        "标签文件 (*.txt);;所有文件 (*)"
    );

    if (selectedLabelPath.isEmpty()) {
        return;
    }

    modelPath = selectedModelPath;
    labelPath = selectedLabelPath;

    updateStatus("正在加载模型...");
    ui->statusLabel->setText("正在加载YOLO模型，请稍候...");

    // 处理界面事件，让状态标签刷新
    QApplication::processEvents();

    // 静态模型加载不依赖相机连接。
    if (loadYOLOModel()) {
        modelLoaded = true;
        updateModelState();

        // 更新模型状态指示
        ui->modelStatusLabel->setText("模型已加载");
        ui->modelStatusIcon->setStyleSheet(
            "QLabel { background-color: #27ae60; border-radius: 8px; }"
        );

        QString modelName = QFileInfo(modelPath).fileName();
        QString labelName = QFileInfo(labelPath).fileName();
        updateStatus(QString("模型加载成功: %1 | 标签: %2").arg(modelName, labelName));
        ui->statusLabel->setText("YOLO模型加载成功");
        ui->resultsTextEdit->setText(
            QString("✓ YOLO模型加载成功\n\n"
                    "模型文件: %1\n"
                    "标签文件: %2\n\n"
                    "请加载图片后点击 [YOLO检测] 或启动相机实时检测")
                .arg(modelName, labelName)
        );
    } else {
        modelLoaded = false;
        updateModelState();
        updateStatus("模型加载失败！");
        QMessageBox::warning(this, "模型加载失败",
            "无法加载YOLO模型，请检查:\n"
            "1. 模型文件是否为有效的 RKNN 格式\n"
            "2. 标签文件格式是否正确\n"
            "3. 文件路径是否包含中文或特殊字符");
    }
}

bool Widget::loadYOLOModel()
{
    if (modelPath.isEmpty() || labelPath.isEmpty()) {
        return false;
    }

    try {
        // 先释放旧的 visioner
        if (visioner) {
            delete visioner;
            visioner = nullptr;
        }

        visioner = new Antenna_Visioner(
            modelPath.toStdString(),
            labelPath.toStdString(),
            640,
            640,
            nullptr
        );

        if (!visioner->init_system()) {
            delete visioner;
            visioner = nullptr;
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        qDebug() << "loadYOLOModel exception:" << e.what();
        delete visioner;
        visioner = nullptr;
        return false;
    } catch (...) {
        qDebug() << "loadYOLOModel unknown exception";
        delete visioner;
        visioner = nullptr;
        return false;
    }
}

// ============================================================
//  YOLO 检测
// ============================================================

void Widget::updateModelState()
{
    ui->modelStatusLabel->setText(modelLoaded ? "模型已加载" : "模型未加载");
    ui->modelStatusIcon->setStyleSheet(modelLoaded
        ? "QLabel { background-color: #27ae60; border-radius: 8px; }"
        : "QLabel { background-color: #e74c3c; border-radius: 8px; }");
    calibrationButton_->setEnabled(modelLoaded);
    updateButtonsState();
}

void Widget::on_yoloDetectBtn_clicked()
{
    if (!modelLoaded || !visioner) {
        QMessageBox::warning(this, "提示", "请先加载YOLO模型！");
        return;
    }

    if (!imageLoaded || processedImage.empty()) {
        QMessageBox::warning(this, "提示", "请先加载需要检测的图片！");
        return;
    }

    performYOLODetection(processedImage);
}

void Widget::performYOLODetection(const cv::Mat& image)
{
    if (!visioner || image.empty()) {
        return;
    }

    updateStatus("正在执行YOLO检测...");
    QApplication::processEvents();

    detectionResults.clear();

    // 创建检测用图像副本
    cv::Mat detectImage = image.clone();

    // 执行检测
    QElapsedTimer timer;
    timer.start();

    bool success = visioner->detect_once_rgb(detectImage, detectionResults);

    qint64 elapsed = timer.elapsed();

    if (success) {
        displayImage(detectImage);

        // 更新 processedImage 为带检测框的图像
        processedImage = detectImage.clone();

        // 显示检测结果信息（包含真实世界坐标转换）
        displayYOLOResults();

        updateStatus(QString("YOLO检测完成，耗时 %1 ms").arg(elapsed));
    } else {
        // 检测失败或未检测到目标, 显示原图
        displayImage(detectImage);
        updateStatus("YOLO 推理失败");
        ui->detectResultLabel->setText("推理失败");
        ui->resultsTextEdit->setText("YOLO 推理失败，请检查模型与图像");
    }
}

void Widget::displayYOLOResults()
{
    if (detectionResults.empty()) {
        ui->detectResultLabel->setText("未检测到目标");
        ui->resultsTextEdit->setText("YOLO检测完成\n未检测到目标");
        return;
    }

    ui->detectResultLabel->setText(QString("检测到 %1 个目标").arg(detectionResults.size()));

    QString detail = "YOLO检测结果\n";
    detail += "━━━━━━━━━━━━━━━━━━\n\n";
    detail += QString("检测到 %1 个目标:\n\n").arg(detectionResults.size());

    for (size_t i = 0; i < detectionResults.size(); ++i) {
        const auto& result = detectionResults[i];
        detail += QString("目标 %1:\n").arg(i + 1);
        detail += QString("  类别: %1\n").arg(QString::fromStdString(result.className));
        detail += QString("  置信度: %1%\n").arg(result.prop * 100, 0, 'f', 1);

        // 检测框中心坐标（在当前源图像坐标系中）
        float cx = (result.box[0] + result.box[2]) / 2.0f;
        float cy = (result.box[1] + result.box[3]) / 2.0f;
        detail += QString("  图像坐标: (%1, %2)\n").arg(cx, 0, 'f', 1).arg(cy, 0, 'f', 1);

        detail += "  文件图像仅显示像素坐标\n";
        detail += "\n";
    }

    ui->resultsTextEdit->setText(detail);
}

void Widget::drawDetections(cv::Mat& image)
{
    if (image.empty()) return;

    for (const auto& result : detectionResults) {
        int x1 = result.box[0];
        int y1 = result.box[1];
        int x2 = result.box[2];
        int y2 = result.box[3];

        cv::Scalar color(
            (result.classId * 150) % 255,
            (result.classId * 100) % 255,
            (result.classId * 50) % 255
        );

        cv::rectangle(image, cv::Point(x1, y1), cv::Point(x2, y2), color, 2);

        std::string label = result.className + " " +
            std::to_string(static_cast<int>(result.prop * 100)) + "%";

        int baseline = 0;
        cv::Size labelSize = cv::getTextSize(
            label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);

        int labelY = y1;
        if (labelY - labelSize.height - 5 < 0) {
            labelY = y2 + labelSize.height + 5;
        }

        cv::rectangle(
            image,
            cv::Point(x1, labelY - labelSize.height - 5),
            cv::Point(x1 + labelSize.width + 10, labelY + baseline),
            color,
            cv::FILLED
        );

        cv::putText(
            image,
            label,
            cv::Point(x1 + 5, labelY - 5),
            cv::FONT_HERSHEY_SIMPLEX,
            0.5,
            cv::Scalar(255, 255, 255),
            1
        );
    }
}

// ============================================================
//  真实世界坐标转换（标定映射）
// ============================================================

void Widget::openCalibration()
{
    stopPower();
    if (!modelLoaded) return;
    if (!isDetecting) on_startBtn_clicked();
    if (!isDetecting) return;
    calibration_->begin();
    pages_->setCurrentWidget(calibration_);
}

void Widget::refreshCalibrationStatus()
{
    calibrationButton_->setText(!isDetecting ? "相机标定" :
        (calibration_->calibrated() ? "相机标定 · 已启用" : "相机标定 · 未标定"));
}

// ============================================================
//  ResMLP 推理: 真实世界坐标 → 4 路电压值
// ============================================================

bool Widget::computeVoltages(float worldX, float worldY, float voltages[4])
{
    if (!resMLPLoaded_) {
        return false;
    }

    const auto result = resMLP_.predictFromXYZ(worldX / 1000.0, worldY / 1000.0,
                                              resMLP_.planeHeightMeters());
    if (result.size() != 4) return false;
    std::copy(result.begin(), result.end(), voltages);
    return true;
}

// ============================================================
//  视频文件检测
// ============================================================

void Widget::on_loadVideoBtn_clicked()
{
    // 必须先加载 YOLO 模型
    if (!modelLoaded || !visioner) {
        QMessageBox::warning(this, "提示", "请先加载YOLO模型！");
        return;
    }

    // 选择视频文件
    QString videoPath = QFileDialog::getOpenFileName(
        this,
        "选择视频文件",
        "",
        "视频文件 (*.avi *.mp4 *.mov *.mkv);;所有文件 (*)"
    );

    if (videoPath.isEmpty()) {
        return;
    }

    if (!startVideoPlayback(videoPath))
        QMessageBox::warning(this, "视频加载失败", "无法打开视频文件，请检查格式或路径。");
}

bool Widget::startVideoPlayback(const QString& videoPath)
{
    if (!modelLoaded || !visioner || videoPath.isEmpty())
        return false;
    stopVideoPlayback();

    // 如果相机正在检测，先停止
    if (isDetecting) {
        stopCamera();
        ui->startBtn->setEnabled(true);
        ui->stopBtn->setEnabled(false);
    }

    // 打开视频文件
    videoCapture_ = new cv::VideoCapture(videoPath.toStdString());
    if (!videoCapture_->isOpened()) {
        delete videoCapture_;
        videoCapture_ = nullptr;
        return false;
    }

    // 读取视频信息
    videoTotalFrames_ = (int)videoCapture_->get(cv::CAP_PROP_FRAME_COUNT);
    double fps = videoCapture_->get(cv::CAP_PROP_FPS);
    videoTimer_->setInterval(fps > 0 ? qMax(1, (int)(1000.0 / fps)) : 33);

    videoCurrentFrame_ = 0;
    videoProcessed_ = videoInferenceFailed_ = 0;
    videoPlaying_ = true;

    // 更新按钮状态
    ui->loadVideoBtn->setEnabled(false);
    ui->stopBtn->setEnabled(true);
    ui->loadImageBtn->setEnabled(false);
    ui->saveImageBtn->setEnabled(false);
    ui->loadModelBtn->setEnabled(false);
    ui->loadModelMiniBtn->setEnabled(false);
    ui->startBtn->setEnabled(false);

    ui->statusLabel->setText(QString("视频已加载: %1 (共%2帧, %3 fps) - 正在播放...")
        .arg(QFileInfo(videoPath).fileName())
        .arg(videoTotalFrames_)
        .arg(fps, 0, 'f', 1));

    // 启动视频定时器
    videoTimer_->start();
    return true;
}

void Widget::processVideoFrame()
{
    // 校验状态
    if (!videoCapture_ || !videoPlaying_ || !modelLoaded || !visioner) {
        return;
    }

    // 读取一帧
    cv::Mat decodedBgr;
    bool readOk = videoCapture_->read(decodedBgr);

    if (!readOk || decodedBgr.empty()) {
        // 视频播放完毕
        stopVideoPlayback();
        ui->statusLabel->setText("视频播放完毕");
        ui->loadVideoBtn->setEnabled(true);
        ui->startBtn->setEnabled(true);
        ui->stopBtn->setEnabled(false);
        ui->loadImageBtn->setEnabled(true);
        ui->loadModelBtn->setEnabled(true);
        ui->loadModelMiniBtn->setEnabled(true);
        ui->saveImageBtn->setEnabled(true);
        return;
    }

    videoCurrentFrame_++;
    cv::Mat frame;
    cv::cvtColor(decodedBgr, frame, cv::COLOR_BGR2RGB);

    // 执行 YOLO 检测（复用单图检测路径）
    detectionResults.clear();
    cv::Mat detectImage = frame.clone();
    bool success = visioner->detect_once_rgb(detectImage, detectionResults);
    ++videoProcessed_;
    if (!success)
        ++videoInferenceFailed_;

    // 显示图像
    displayImage(detectImage);
    originalImage = frame.clone();
    processedImage = detectImage.clone();
    imageLoaded = true;

    // Video files do not establish camera identity or ROI.
    if (success && !detectionResults.empty()) {
        const auto& first = detectionResults[0];
        float cx = (first.box[0] + first.box[2]) / 2.0f;
        float cy = (first.box[1] + first.box[3]) / 2.0f;

        ui->detectResultLabel->setText(QString("%1 %2%")
            .arg(QString::fromStdString(first.className)).arg(first.prop*100,0,'f',1));

        // 详细结果文本框
        QString detail = QString("视频检测结果 — 帧 %1/%2\n"
                                 "━━━━━━━━━━━━━━━━━━\n\n"
                                 "目标: %3\n"
                                 "置信度: %4%\n"
                                 "图像坐标: (%5, %6)\n")
                            .arg(videoCurrentFrame_)
                            .arg(videoTotalFrames_)
                            .arg(QString::fromStdString(first.className))
                            .arg(first.prop * 100, 0, 'f', 1)
                            .arg(cx, 0, 'f', 1)
                            .arg(cy, 0, 'f', 1);

        detail += "视频仅显示像素坐标\n";

        if (detectionResults.size() > 1) {
            detail += QString("\n... 还有 %1 个目标\n").arg(detectionResults.size() - 1);
        }

        ui->resultsTextEdit->setText(detail);
    } else {
        ui->detectResultLabel->setText(success ? "未检测到目标" : "推理失败");
        ui->resultsTextEdit->setText(success ? "视频推理完成\n未检测到目标" : "视频推理失败");
    }

    // 更新状态栏进度
    QString progress = QString("视频播放中... 帧 %1/%2")
                           .arg(videoCurrentFrame_)
                           .arg(videoTotalFrames_);
    ui->statusLabel->setText(progress);
}

void Widget::stopVideoPlayback()
{
    if (videoTimer_ && videoTimer_->isActive()) {
        videoTimer_->stop();
    }

    videoPlaying_ = false;

    if (videoCapture_) {
        videoCapture_->release();
        delete videoCapture_;
        videoCapture_ = nullptr;
    }

    videoCurrentFrame_ = 0;
    videoTotalFrames_ = 0;
}

// ============================================================
//  相机控制
// ============================================================

bool Widget::startCamera()
{
    if (isDetecting) return true;

    if (!camera) {
        updateStatus("正在初始化相机...");
        camera = new HikCamera(cameraIndex_);
        camera->open_grab_callback();
        const bool initialized = camera->Camera_Init();
        float exposureUs = cameraExposureUs_;
#if defined(TARGET_SOC_RK3588)
        const auto tunedUsbSerial = qgetenv("ANTENNA_ELF2_USB3_SERIAL");
        if (initialized && cameraUsb3ExposureUs_ > 0 && !tunedUsbSerial.isEmpty() &&
            camera->usbSerial() == tunedUsbSerial.constData())
            exposureUs = cameraUsb3ExposureUs_;
#endif
        if (!initialized || !camera->Camera_Open(cameraBinning_, cameraPixelFormat_, exposureUs)) {
            delete camera;
            camera = nullptr;
            updateStatus("相机初始化或打开失败");
            return false;
        }
    }

    calibration_->attach({QString::fromStdString(camera->usbSerial()),
                          camera->captureWidth(),camera->captureHeight(),
                          camera->offsetX(),camera->offsetY(),
                          int(cameraBinning_),int(cameraPixelFormat_)});
    qInfo() << "[Calibration] capture" << camera->captureWidth() << camera->captureHeight()
            << "ROI" << camera->offsetX() << camera->offsetY() << "active" << calibration_->calibrated();
    if (!camera->start_grabbing()) {
        delete camera;
        camera = nullptr;
        updateStatus("相机启动失败");
        return false;
    }
    isDetecting = true;
    refreshCalibrationStatus();
    if (cameraFrameDriven_) {
        cameraWorkerRunning_ = true;
        try {
            cameraWorker_ = std::thread(&Widget::cameraProcessingLoop, this, modelLoaded ? visioner : nullptr);
        } catch (const std::system_error& error) {
            qWarning() << "Camera detection thread startup failed:" << error.what();
            stopCamera();
            updateStatus("相机检测线程启动失败");
            return false;
        }
    } else {
        cameraTimer->start();
    }
    updateStatus(modelLoaded ? "相机已启动，实时检测中" : "相机已启动，预览中");
    return true;
}

void Widget::stopCamera()
{
    stopPower();
    if (cameraTimer && cameraTimer->isActive()) {
        cameraTimer->stop();
    }

    isDetecting = false;
    refreshCalibrationStatus();
    cameraWorkerRunning_ = false;
    if (cameraWorker_.joinable()) {
        camera->wake_frame_waiters();
        cameraWorker_.join();
        std::lock_guard<std::mutex> lock(cameraPresentationMutex_);
        pendingCameraFrame_ = {};
        cameraPresentationPosted_ = false;
    }

    // 暂停相机取流管线（停止RGA线程和SDK取流）
    if (camera) {
        camera->stop_grabbing();
    }

    updateStatus("相机已停止");
}

void Widget::processCameraFrame()
{
    if (!isDetecting)
        return;

    cv::Mat rgb;
    if (camera->get_converted_frame(rgb, 0))
        presentCameraFrame(detectCameraFrame(rgb, modelLoaded ? visioner : nullptr));
}

Widget::CameraFrame Widget::detectCameraFrame(const cv::Mat& rgb, Antenna_Visioner* detector,
                                             const DmaBuffer_t* dma)
{
#if defined(ANTENNA_CAMERA_PROFILE)
    using namespace CameraProfile;
    const auto previewStarted = mark();
#endif
    ++cameraFrames_;
    CameraFrame frame;
    if (dma && dma_sync_device_to_cpu(dma->dmaFd) != 0)
        throw std::runtime_error("Shared RGB DMA CPU access failed");
    try {
        rgb.copyTo(frame.original);
    } catch (...) {
        if (dma)
            dma_sync_cpu_to_device(dma->dmaFd);
        throw;
    }
    if (dma && dma_sync_cpu_to_device(dma->dmaFd) != 0)
        throw std::runtime_error("Shared RGB DMA sync failed");
    frame.processed = frame.original.clone();
#if defined(ANTENNA_CAMERA_PROFILE)
    record(Stage::PreviewPrep, previewStarted);
#endif
    frame.attempted = detector != nullptr;
    if (frame.attempted) {
        QElapsedTimer elapsed;
        if (cameraBenchmarkActive_)
            elapsed.start();
#if defined(ANTENNA_CAMERA_PROFILE)
        const auto detectionStarted = mark();
#endif
        if (dma)
            frame.succeeded = detector->detect_dma_frame(*dma, frame.processed, frame.detections);
        else if (cameraDirectRgbInput_)
            frame.succeeded = detector->detect_rgb_frame(rgb, frame.processed, frame.detections);
        else
            frame.succeeded = detector->detect_once_rgb(frame.processed, frame.detections);
#if defined(ANTENNA_CAMERA_PROFILE)
        if (frame.succeeded)
            record(Stage::Detect, detectionStarted);
#endif
        if (elapsed.isValid()) {
            cameraInferenceNs_ += elapsed.nsecsElapsed();
            ++cameraTimedInferences_;
        }
        if (frame.succeeded) {
            ++cameraInferenceOk_;
        } else {
            ++cameraInferenceFailed_;
            frame.processed = frame.original.clone();
        }
    }
    return frame;
}

void Widget::cameraProcessingLoop(Antenna_Visioner* detector)
{
    cv::Mat rgb;
    while (cameraWorkerRunning_) {
        std::chrono::steady_clock::time_point convertedAt;
        CameraFrame frame;
        const bool timed = cameraBenchmarkActive_;
        try {
            if (cameraSharedDma_ && detector) {
                auto dma = camera->wait_for_dma_frame(cameraWorkerRunning_);
                if (!dma)
                    continue;
                convertedAt = dma->convertedAt;
#if defined(ANTENNA_CAMERA_PROFILE)
                CameraProfile::record(CameraProfile::Stage::DetectWait, convertedAt);
#endif
                const cv::Mat view(dma->height, dma->width, CV_8UC3, dma->virtAddr);
                frame = detectCameraFrame(view, detector, dma.get());
#if defined(ANTENNA_CAMERA_PROFILE)
                frame.callbackAt = dma->callbackAt;
#endif
            } else {
                if (!camera->wait_for_converted_frame(rgb, cameraWorkerRunning_, &convertedAt))
                    continue;
                frame = detectCameraFrame(rgb, detector);
            }
        } catch (const std::exception& error) {
            ++cameraInferenceFailed_;
            qWarning() << "Camera frame processing failed:" << error.what();
            continue;
        }
        frame.inputAt = convertedAt;
        if (frame.succeeded && timed && cameraBenchmarkActive_) {
            cameraRgaToResultNs_ += std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - convertedAt).count();
            ++cameraRgaToResultCount_;
        }
        if (!cameraWorkerRunning_)
            break;

        {
            std::lock_guard<std::mutex> lock(cameraPresentationMutex_);
            if (!pendingCameraFrame_.processed.empty())
                ++cameraDisplaySkipped_;
#if defined(ANTENNA_CAMERA_PROFILE)
            frame.queuedForGuiAt = CameraProfile::mark();
#endif
            pendingCameraFrame_ = std::move(frame);
            if (cameraPresentationPosted_)
                continue;
            cameraPresentationPosted_ = true;
        }
        QMetaObject::invokeMethod(this, "presentPendingCameraFrame", Qt::QueuedConnection);
    }
}

void Widget::presentPendingCameraFrame()
{
    CameraFrame frame;
    {
        std::lock_guard<std::mutex> lock(cameraPresentationMutex_);
        frame = std::move(pendingCameraFrame_);
        cameraPresentationPosted_ = false;
    }
    if (isDetecting && !frame.processed.empty())
        presentCameraFrame(std::move(frame));
}

void Widget::presentCameraFrame(CameraFrame frame)
{
    if (pages_->currentWidget() == calibration_) {
        calibration_->consume(frame.original,frame.processed,frame.detections,frame.succeeded);
        return;
    }
#if defined(ANTENNA_CAMERA_PROFILE)
    using namespace CameraProfile;
    record(Stage::GuiWait, frame.queuedForGuiAt);
    cameraPaintCallbackAt_ = frame.callbackAt;
    const auto guiStarted = mark();
#endif
    originalImage = std::move(frame.original);
    processedImage = std::move(frame.processed);
    imageLoaded = true;
    displayImage(processedImage);
#if defined(ANTENNA_CAMERA_PROFILE)
    record(Stage::GuiSubmit, guiStarted);
#endif

    if (!frame.attempted) {
        stopPower();
        return;
    }
    detectionResults = std::move(frame.detections);
    if (!frame.succeeded) {
        stopPower();
        displayCameraResults("推理失败", "实时推理失败");
        return;
    }

    if (!detectionResults.empty()) {
        const auto& first = detectionResults[0];
        float cx = (first.box[0] + first.box[2]) / 2.0f;
        float cy = (first.box[1] + first.box[3]) / 2.0f;

        float worldX, worldY;
        bool atBoundary = false;
        const bool hasCoord = detectionResults.size() == 1 &&
            processedImage.cols == Plane::Side && processedImage.rows == Plane::Side &&
            calibration_->projectForControl(first, worldX, worldY, atBoundary);

        QString coordInfo;
        const QString coordinateLabel = atBoundary ? "边界控制坐标" : "真实坐标";
        if (hasCoord) {
            coordInfo = QString(" | %1: (%2, %3) mm").arg(coordinateLabel)
                            .arg(worldX, 0, 'f', 1)
                            .arg(worldY, 0, 'f', 1);
        }

        // ResMLP 电压计算
        float voltages[4] = {0};
        bool hasVoltage = false;
        if (hasCoord) {
            hasVoltage = computeVoltages(worldX, worldY, voltages);
        }
        if (hasCoord && !hasVoltage)
            stopPower();
        else
            offerPower(hasVoltage ? voltages : nullptr,frame.inputAt);

        QString voltageInfo;
        if (hasVoltage) {
            voltageInfo = QString(" | 电压: %1/%2/%3/%4 V")
                              .arg(voltages[0], 0, 'f', 2)
                              .arg(voltages[1], 0, 'f', 2)
                              .arg(voltages[2], 0, 'f', 2)
                              .arg(voltages[3], 0, 'f', 2);

        }

        const QString summary = QString("%1 %2%3%4")
            .arg(QString::fromStdString(first.className))
            .arg(first.prop * 100, 0, 'f', 1)
            .arg(coordInfo)
            .arg(voltageInfo);

        // 在结果文本框中也显示详细信息（第一个目标）
        QString detail = QString("实时检测结果 — %1\n"
                                 "━━━━━━━━━━━━━━━━━━\n\n"
                                 "目标: %2\n"
                                 "置信度: %3%\n"
                                 "图像坐标: (%4, %5)\n")
                            .arg(QString::fromStdString(first.className))
                            .arg(QString::fromStdString(first.className))
                            .arg(first.prop * 100, 0, 'f', 1)
                            .arg(cx, 0, 'f', 1).arg(cy, 0, 'f', 1);

        if (hasCoord) {
            detail += QString("%1: (%2, %3) mm\n").arg(coordinateLabel)
                          .arg(worldX, 0, 'f', 1)
                          .arg(worldY, 0, 'f', 1);
        }

        if (!hasCoord) {
            detail += !calibration_->calibrated() ? "相机未标定\n" :
                detectionResults.size() != 1 ? "多目标，暂停坐标换算\n" : "目标不完整或坐标换算失败\n";
        }

        if (hasVoltage) {
            detail += QString("\n控制电压（Z = %1 mm）\n").arg(resMLP_.planeHeightMeters()*1000,0,'f',1);
            const int firstChannel = resMLP_.usesCalibratedVoltages() ? 7 : 1;
            for (int i = 0; i < 4; ++i)
                detail += QString("  CH%1  %2 V\n").arg(firstChannel+i).arg(voltages[i],0,'f',3);
        } else if (hasCoord) {
            detail += resMLPLoaded_ ? "控制电压解算失败\n" : "波控模型未加载\n";
        }

        if (detectionResults.size() > 1) {
            detail += QString("\n... 还有 %1 个目标\n").arg(detectionResults.size() - 1);
        }

        displayCameraResults(summary, detail);
    } else {
        offerPower(nullptr,frame.inputAt);
        displayCameraResults("未检测到目标", "实时推理完成\n未检测到目标");
    }
}

// ============================================================
//  开始/停止 按钮
// ============================================================

void Widget::on_startBtn_clicked()
{
    // 如果视频正在播放，先停止
    if (videoPlaying_) {
        stopVideoPlayback();
    }

    if (!startCamera()) {
        QMessageBox::warning(this, "相机错误", "无法启动相机，请检查连接。");
        return;
    }

    ui->startBtn->setEnabled(false);//设置相应按钮状态（可用/禁用）
    ui->stopBtn->setEnabled(true);
    ui->loadImageBtn->setEnabled(false);
    ui->loadVideoBtn->setEnabled(false);
    ui->loadModelBtn->setEnabled(false);
    ui->loadModelMiniBtn->setEnabled(false);
}

void Widget::on_stopBtn_clicked()
{
    // 如果视频正在播放，停止视频
    if (videoPlaying_) {
        stopVideoPlayback();
        ui->startBtn->setEnabled(true);
        ui->stopBtn->setEnabled(false);
        ui->loadImageBtn->setEnabled(true);
        ui->loadVideoBtn->setEnabled(true);
        ui->loadModelBtn->setEnabled(true);
        ui->loadModelMiniBtn->setEnabled(true);
        ui->statusLabel->setText("视频已停止");
        return;
    }

    stopCamera();

    ui->startBtn->setEnabled(true);
    ui->stopBtn->setEnabled(false);
    ui->loadImageBtn->setEnabled(true);
    ui->loadVideoBtn->setEnabled(true);
    ui->loadModelBtn->setEnabled(true);
    ui->loadModelMiniBtn->setEnabled(true);
}

// ============================================================
//  图片加载与保存
// ============================================================

void Widget::on_loadImageBtn_clicked()
{
    QString imagePath = QFileDialog::getOpenFileName(
        this,
        "选择图片",
        "",
        "图片文件 (*.jpg *.jpeg *.png *.bmp *.tiff)"
    );

    if (imagePath.isEmpty()) {
        return;
    }

    if (loadImage(imagePath)) {
        ui->resultsTextEdit->setText(
            "图片加载成功！\n"
            "可使用右侧面板进行图像处理。\n\n"
            "如果已加载YOLO模型，点击 [YOLO检测] 进行目标检测。\n\n"
            "支持的格式：JPG, JPEG, PNG, BMP, TIFF"
        );
    }
}

bool Widget::loadImage(const QString& filePath)
{
    const cv::Mat bgr = cv::imread(filePath.toStdString(), cv::IMREAD_COLOR);

    if (bgr.empty()) {
        QMessageBox::warning(this, "警告", "无法读取图片！");
        return false;
    }

    cv::cvtColor(bgr, originalImage, cv::COLOR_BGR2RGB);
    processedImage = originalImage.clone();
    imageLoaded = true;

    displayImage(processedImage);
    updateButtonsState();
    updateImageInfo();

    ui->statusLabel->setText(QString("已加载图片: %1").arg(QFileInfo(filePath).fileName()));

    return true;
}

void Widget::on_saveImageBtn_clicked()
{
    if (!imageLoaded) return;

    QString savePath = QFileDialog::getSaveFileName(
        this,
        "保存图片",
        "",
        "图片文件 (*.jpg *.jpeg *.png *.bmp)"
    );

    if (savePath.isEmpty()) {
        return;
    }

    QString ext = QFileInfo(savePath).suffix().toLower();
    if (ext != "jpg" && ext != "jpeg" && ext != "png" && ext != "bmp") {
        savePath += ".jpg";
    }

    bool success = writeRgbImage(savePath, processedImage);

    if (success) {
        ui->statusLabel->setText(QString("图片已保存: %1").arg(QFileInfo(savePath).fileName()));
        QMessageBox::information(this, "成功", "图片保存成功！");
    } else {
        QMessageBox::warning(this, "警告", "图片保存失败！");
    }
}

// ============================================================
//  图像处理
// ============================================================

void Widget::on_processImageBtn_clicked()
{
    if (!imageLoaded) return;

    processedImage = originalImage.clone();
    applyFilters();

    ui->statusLabel->setText("图像处理完成");
    ui->resultsTextEdit->setText("图像处理完成");
}

void Widget::applyGrayscale()
{
    if (!imageLoaded) return;

    if (ui->grayscaleCheck->isChecked()) {
        cv::cvtColor(processedImage, processedImage, cv::COLOR_RGB2GRAY);
        cv::cvtColor(processedImage, processedImage, cv::COLOR_GRAY2RGB);
    }

    displayImage(processedImage);
}

void Widget::applyBlur()
{
    if (!imageLoaded) return;

    if (ui->blurCheck->isChecked()) {
        cv::GaussianBlur(processedImage, processedImage, cv::Size(5, 5), 0);
    }

    displayImage(processedImage);
}

void Widget::applyEdgeDetection()
{
    if (!imageLoaded) return;

    if (ui->edgeCheck->isChecked()) {
        cv::Mat gray;
        cv::cvtColor(processedImage, gray, cv::COLOR_RGB2GRAY);

        cv::Mat edges;
        cv::Canny(gray, edges, 50, 150);

        cv::cvtColor(edges, processedImage, cv::COLOR_GRAY2RGB);
    }

    displayImage(processedImage);
}

void Widget::adjustBrightness(int value)
{
    brightnessValue = value;
    applyFilters();
}

void Widget::adjustContrast(int value)
{
    contrastValue = value;
    applyFilters();
}

void Widget::applyFilters()
{
    if (!imageLoaded) return;

    processedImage = originalImage.clone();

    applyGrayscale();
    applyBlur();
    applyEdgeDetection();

    if (brightnessValue != 0 || contrastValue != 0) {
        double alpha = 1.0 + (double)contrastValue / 100.0;
        int beta = brightnessValue;

        processedImage.convertTo(processedImage, -1, alpha, beta);
    }

    displayImage(processedImage);
    showProcessingTime();
}

void Widget::updateBrightnessValue(int value)
{
    ui->brightnessValueLabel->setText(QString::number(value));
}

void Widget::updateContrastValue(int value)
{
    ui->contrastValueLabel->setText(QString::number(value));
}

// ============================================================
//  图像显示
// ============================================================

void Widget::displayCameraResults(const QString& summary, const QString& detail)
{
    if (ui->detectResultLabel->text() != summary)
        ui->detectResultLabel->setText(summary);
    if (ui->resultsTextEdit->toPlainText() != detail)
        ui->resultsTextEdit->setPlainText(detail);
}

void Widget::displayImage(const cv::Mat& image)
{
    if (image.empty()) {
        ui->imageLabel->clear();
        ui->imageLabel->setText("等待图像加载...");
        return;
    }

    cv::Mat rgbImage;
    if (image.type() == CV_8UC3) {
        rgbImage = image;
    } else if (image.type() == CV_8UC1) {
        cv::cvtColor(image, rgbImage, cv::COLOR_GRAY2RGB);
    } else if (image.type() == CV_8UC4) {
        cv::cvtColor(image, rgbImage, cv::COLOR_RGBA2RGB);
    } else {
        ui->imageLabel->clear();
        ui->imageLabel->setText("不支持的图像格式");
        return;
    }

    QImage qImage(
        rgbImage.data,
        rgbImage.cols,
        rgbImage.rows,
        rgbImage.step,
        QImage::Format_RGB888
    );

    // 创建深拷贝，确保 QImage 持有独立的数据
    QImage imgCopy = qImage.copy();
    QPixmap pixmap = QPixmap::fromImage(imgCopy);

    // 缩放图片以适应显示区域
    QSize viewportSize = ui->scrollArea->viewport()->size();
    if (viewportSize.width() > 0 && viewportSize.height() > 0) {
        int margin = 10;
        int availableWidth = viewportSize.width() - margin;
        int availableHeight = viewportSize.height() - margin;

        double scaleWidth = (double)availableWidth / pixmap.width();
        double scaleHeight = (double)availableHeight / pixmap.height();
        double scale = qMin(scaleWidth, scaleHeight);

        scale = qMin(scale, 1.0);

        if (scale > 0) {
            QSize scaledSize(
                qRound(pixmap.width() * scale),
                qRound(pixmap.height() * scale)
            );
            pixmap = pixmap.scaled(scaledSize, Qt::KeepAspectRatio, Qt::SmoothTransformation);
        }
    }

    ui->imageLabel->setPixmap(pixmap);
    if (cameraBenchmarkActive_)
        ++cameraDisplaySubmitted_;
}

bool Widget::eventFilter(QObject *watched, QEvent *event)
{
    if (watched == ui->imageLabel && event->type() == QEvent::Paint &&
        cameraLastPaintedSubmission_ != cameraDisplaySubmitted_) {
        ++cameraDisplayPainted_;
        cameraLastPaintedSubmission_ = cameraDisplaySubmitted_;
#if defined(ANTENNA_CAMERA_PROFILE)
        CameraProfile::record(CameraProfile::Stage::CallbackToPaint, cameraPaintCallbackAt_);
#endif
    }
    return QWidget::eventFilter(watched, event);
}

void Widget::updateImageInfo()
{
    if (!imageLoaded) return;

    QString info = "=== 图像信息 ===\n\n";
    info += QString("原始尺寸: %1 x %2 像素\n").arg(originalImage.cols).arg(originalImage.rows);
    info += QString("通道数: %1\n").arg(originalImage.channels());
    info += QString("位深度: %1\n").arg(originalImage.depth());

    if (modelLoaded) {
        info += "\n=== YOLO模型 ===\n\n";
        info += QString("模型: %1\n").arg(QFileInfo(modelPath).fileName());
        info += QString("标签: %1\n").arg(QFileInfo(labelPath).fileName());
        info += QString("检测目标: %1 个\n").arg(detectionResults.size());
    }

    if (imageLoaded) {
        info += "\n=== 处理状态 ===\n\n";
        info += "亮度调整: " + QString::number(brightnessValue) + "\n";
        info += "对比度调整: " + QString::number(contrastValue) + "\n";
        info += QString("灰度效果: ") + (ui->grayscaleCheck->isChecked() ? "✓" : "✗") + "\n";
        info += QString("模糊效果: ") + (ui->blurCheck->isChecked() ? "✓" : "✗") + "\n";
        info += QString("边缘检测: ") + (ui->edgeCheck->isChecked() ? "✓" : "✗") + "\n";
    }

    ui->resultsTextEdit->setText(info);
}

// ============================================================
//  UI 更新辅助
// ============================================================

void Widget::updateButtonsState()
{
    bool hasImage = imageLoaded;
    ui->saveImageBtn->setEnabled(hasImage);
    ui->processImageBtn->setEnabled(hasImage);
    ui->grayscaleCheck->setEnabled(hasImage);
    ui->blurCheck->setEnabled(hasImage);
    ui->edgeCheck->setEnabled(hasImage);
    ui->brightnessSlider->setEnabled(hasImage);
    ui->contrastSlider->setEnabled(hasImage);

    // YOLO检测按钮仅在模型已加载且有图片时启用
    ui->yoloDetectBtn->setEnabled(modelLoaded && hasImage);
    ui->yoloDetectMiniBtn->setEnabled(modelLoaded && hasImage);

    // 视频加载按钮: 模型已加载且视频未在播放时启用
    ui->loadVideoBtn->setEnabled(modelLoaded && !videoPlaying_);
}

void Widget::showProcessingTime()
{
    static QElapsedTimer timer;
    static bool started = false;

    if (!started) {
        timer.start();
        started = true;
    } else {
        qint64 elapsed = timer.elapsed();
        ui->statusLabel->setText(QString("处理完成，耗时: %1 ms").arg(elapsed));
        started = false;
    }
}

void Widget::updateStatus(const QString& status)
{
    ui->statusLabel->setText(status);
    qDebug() << "[Status]" << status;
}

void Widget::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);

    if (imageLoaded && !processedImage.empty()) {
        displayImage(processedImage);
    }
}

void Widget::initComponents()
{
    // 组件初始化 - 在需要时由具体功能触发初始化
    // 相机在 loadYOLOModel() 或 startCamera() 中延迟初始化
    // YOLO 模型在 loadYOLOModel() 中初始化
}

bool Widget::verifyImageColorPath()
{
    QTemporaryDir fixture;
    if (!fixture.isValid())
        return false;
    const QString sourcePath = fixture.filePath("source.png");
    const QString outputPath = fixture.filePath("saved.png");
    cv::Mat sourceBgr(32, 64, CV_8UC3, cv::Scalar(0, 0, 255));
    sourceBgr.colRange(32, 64).setTo(cv::Scalar(255, 0, 0));
    if (!cv::imwrite(sourcePath.toStdString(), sourceBgr) || !loadImage(sourcePath))
        return false;

#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
    const QImage preview = ui->imageLabel->pixmap(Qt::ReturnByValue).toImage();
#else
    const auto* pixmap = ui->imageLabel->pixmap();
    const QImage preview = pixmap ? pixmap->toImage() : QImage{};
#endif
    if (preview.width() < 4 || preview.pixelColor(preview.width() / 4, preview.height() / 2) != Qt::red ||
        preview.pixelColor(3 * preview.width() / 4, preview.height() / 2) != Qt::blue) {
        qWarning() << "RGB smoke: red/blue preview mismatch";
        return false;
    }
    if (!writeRgbImage(outputPath, processedImage))
        return false;

    const cv::Mat saved = cv::imread(outputPath.toStdString(), cv::IMREAD_COLOR);
    if (saved.size() != sourceBgr.size() || saved.type() != sourceBgr.type() ||
        cv::norm(saved, sourceBgr, cv::NORM_INF) != 0) {
        qWarning() << "RGB smoke: PNG round trip mismatch";
        return false;
    }

    cv::Mat expectedGray;
    cv::cvtColor(sourceBgr, expectedGray, cv::COLOR_BGR2GRAY);
    cv::cvtColor(expectedGray, expectedGray, cv::COLOR_GRAY2RGB);
    const QSignalBlocker blockGrayscaleToggle(ui->grayscaleCheck);
    const bool grayscaleWasChecked = ui->grayscaleCheck->isChecked();
    ui->grayscaleCheck->setChecked(true);
    applyGrayscale();
    const bool grayscaleMatches = cv::norm(processedImage, expectedGray, cv::NORM_INF) == 0;
    ui->grayscaleCheck->setChecked(grayscaleWasChecked);
    if (!grayscaleMatches) {
        qWarning() << "RGB smoke: grayscale pixel mismatch";
        return false;
    }
    qInfo() << "PASS: RGB preview colors, grayscale and PNG round trip";
    return true;
}

bool Widget::verifyCameraRgbInput()
{
    const double scale = static_cast<double>(MODEL_INPUT_SIZE) / qMax(originalImage.cols, originalImage.rows);
    const int width = qMax(1, qRound(originalImage.cols * scale));
    const int height = qMax(1, qRound(originalImage.rows * scale));
    cv::Mat square(MODEL_INPUT_SIZE, MODEL_INPUT_SIZE, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat region = square(cv::Rect((MODEL_INPUT_SIZE - width) / 2, (MODEL_INPUT_SIZE - height) / 2,
                                   width, height));
    cv::resize(originalImage, region, region.size());
    const cv::Mat rgb = square.clone();
    cv::Mat referenceImage = square.clone();
    const cv::Mat blank = cv::Mat::zeros(square.size(), square.type());
    cv::Mat blankOutput = blank.clone();
    std::vector<DetectionResult> reference, direct;
    std::vector<DetectionResult> blankResults;
    // 交替送入空图和天线图，验证输入缓冲在两条路径间正确更新。
    if (!visioner->detect_once_rgb(blankOutput, blankResults) || !blankResults.empty() ||
        !visioner->detect_rgb_frame(rgb, square, direct) ||
        !visioner->detect_once_rgb(referenceImage, reference) ||
        !visioner->detect_rgb_frame(blank, blankOutput, blankResults) || !blankResults.empty() ||
        reference.empty() || reference.size() != direct.size() ||
        cv::norm(referenceImage, square, cv::NORM_INF) != 0)
        return false;
    for (size_t index = 0; index < reference.size(); ++index) {
        if (reference[index].classId != direct[index].classId ||
            qAbs(reference[index].prop - direct[index].prop) > 0.00001f ||
            !std::equal(std::begin(reference[index].box), std::end(reference[index].box), direct[index].box))
            return false;
    }
    qInfo() << "PASS: camera RGB input matches RGA preprocessing fixture" << direct.size();
    if (cameraSharedDma_) {
        DmaBufferPool pool;
        if (!pool.alloc_pool(2, rgb.cols, rgb.rows, BufferFormat::RGB888))
            return false;
        HikCamera::DmaFrame shared(pool.get_buffer(), {&pool});
        HikCamera::DmaFrame empty(pool.get_buffer(), {&pool});
        if (!shared || !empty)
            return false;
        const auto writeFixture = [](const cv::Mat& image, DmaBuffer_t& buffer) {
            if (dma_sync_device_to_cpu(buffer.dmaFd) != 0)
                return false;
            cv::Mat view(buffer.height, buffer.width, CV_8UC3, buffer.virtAddr);
            image.copyTo(view);
            return dma_sync_cpu_to_device(buffer.dmaFd) == 0;
        };
        if (!writeFixture(rgb, *shared) || !writeFixture(blank, *empty))
            return false;
        std::vector<DetectionResult> sharedResults;
        for (int trial = 0; trial < 2; ++trial) {
            cv::Mat sharedOutput = rgb.clone();
            if (!visioner->detect_dma_frame(*empty, blankOutput, blankResults) || !blankResults.empty() ||
                !visioner->detect_dma_frame(*shared, sharedOutput, sharedResults) ||
                sharedResults.size() != direct.size() ||
                cv::norm(sharedOutput, square, cv::NORM_INF) != 0)
                return false;
            for (size_t index = 0; index < direct.size(); ++index) {
                if (direct[index].classId != sharedResults[index].classId ||
                    qAbs(direct[index].prop - sharedResults[index].prop) > 0.00001f ||
                    !std::equal(std::begin(direct[index].box), std::end(direct[index].box), sharedResults[index].box))
                    return false;
            }
        }
        qInfo() << "PASS: shared DMA matches copied RGB on alternating buffers" << direct.size();
    }
    return true;
}

bool Widget::runSmoke(bool cameraMode, const QString& screenshotPath)
{
    const auto* screen = QApplication::primaryScreen();
    qInfo() << "[Qt smoke] platform" << QApplication::platformName()
            << "screen" << (screen ? screen->geometry().size() : QSize())
            << "widget" << size();
    if (!modelLoaded || !visioner || !resMLPLoaded_ || calibration_->calibrated())
        return false;

    if (!cameraMode) {
        if (camera || !QFileInfo::exists(samplePath_))
            return false;
        if (!verifyImageColorPath()) {
            qWarning() << "FAIL: RGB image color path";
            return false;
        }
        if (!loadImage(samplePath_))
            return false;
        if (!ui->yoloDetectBtn->isEnabled())
            return false;
        ui->yoloDetectBtn->click();
        if (detectionResults.size() != 1 || detectionResults.front().className != "antenna" ||
            detectionResults.front().prop < BOX_THRESH || processedImage.empty())
            return false;
        qInfo() << "PASS: Qt sample image inference and display"
                << "detections" << detectionResults.size() << "confidence" << detectionResults.front().prop;
        if (cameraDirectRgbInput_ && !verifyCameraRgbInput()) {
            qWarning() << "FAIL: camera RGB input comparison";
            return false;
        }
    } else {
        for (int round = 0; round < 2; ++round) {
            cameraFrames_ = cameraInferenceOk_ = cameraInferenceFailed_ = 0;
            if (!startCamera())
                return false;
            const auto before = camera->stats();
            QEventLoop loop;
            bool pageOk = false;
            if (round == 1) {
                QTimer::singleShot(1000,&loop,[this]{ calibrationButton_->click(); });
                QTimer::singleShot(2600,&loop,[this,&pageOk]{
                    pageOk = pages_->currentWidget() == calibration_ && calibration_->cameraReady();
                    calibration_->returnToDetection();
                    pageOk = pageOk && pages_->currentIndex() == 0;
                });
            }
            QTimer::singleShot(5000, &loop, &QEventLoop::quit);
            loop.exec();
            on_stopBtn_clicked();
            const auto after = camera->stats();
            const int frames = cameraFrames_.load();
            const int inferenceOk = cameraInferenceOk_.load();
            const int inferenceFailed = cameraInferenceFailed_.load();
            qInfo() << "QT_CAMERA_ROUND" << round + 1 << "frames" << frames
                    << "inference_ok" << inferenceOk << "inference_failed" << inferenceFailed;
            if (round == 1 && !pageOk) return false;
            if (round == 1) qInfo() << "PASS: entered calibration with live camera and returned to detection";
            if (frames < 5 || inferenceOk != frames || inferenceFailed ||
                before.invalid != after.invalid || before.cpuConverted != after.cpuConverted ||
                before.conversionFailed != after.conversionFailed || !camera->yoloTaskQueue.empty() ||
                processedImage.empty())
                return false;
        }
        qInfo() << "PASS: Qt camera timer, image display, NPU inference and restart";
    }

    QApplication::processEvents();
    return screenshotPath.isEmpty() || grab().save(screenshotPath, "PNG");
}

bool Widget::runCameraBenchmark(bool profile)
{
    if (!modelLoaded || !startCamera())
        return false;

    QEventLoop warmup;
    QTimer::singleShot(3000, &warmup, &QEventLoop::quit);
    warmup.exec();

    cameraDisplaySubmitted_ = cameraDisplayPainted_ = cameraLastPaintedSubmission_ = 0;
    const int okBefore = cameraInferenceOk_.load();
    const int failedBefore = cameraInferenceFailed_.load();
    const uint64_t skippedDisplayBefore = cameraDisplaySkipped_.load();
    const uint64_t inferenceNsBefore = cameraInferenceNs_.load();
    const uint64_t timedBefore = cameraTimedInferences_.load();
    const uint64_t rgaToResultNsBefore = cameraRgaToResultNs_.load();
    const uint64_t rgaToResultCountBefore = cameraRgaToResultCount_.load();
    const auto before = camera->stats();
    ui->imageLabel->installEventFilter(this);
    cameraBenchmarkActive_ = true;

    QEventLoop loop;
    QElapsedTimer elapsed;
#if defined(ANTENNA_CAMERA_PROFILE)
#if defined(__linux__)
    const auto cpuBefore = profile ? CameraProfile::readCpu() : CameraProfile::CpuSample{};
#endif
    if (profile)
        CameraProfile::begin();
#endif
    elapsed.start();
    QTimer::singleShot(profile ? 60000 : 30000, Qt::PreciseTimer, &loop, &QEventLoop::quit);
    loop.exec();
    const double seconds = elapsed.nsecsElapsed() / 1e9;
#if defined(ANTENNA_CAMERA_PROFILE)
    if (profile)
        CameraProfile::end();
#if defined(__linux__)
    const auto cpuAfter = profile ? CameraProfile::readCpu() : CameraProfile::CpuSample{};
#endif
#endif
    const auto after = camera->stats();
    const int inference = cameraInferenceOk_.load() - okBefore;
    const int failures = cameraInferenceFailed_.load() - failedBefore;
    const uint64_t skippedDisplay = cameraDisplaySkipped_.load() - skippedDisplayBefore;
    const uint64_t timed = cameraTimedInferences_.load() - timedBefore;
    const uint64_t inferenceNs = cameraInferenceNs_.load() - inferenceNsBefore;
    const uint64_t rgaToResultNs = cameraRgaToResultNs_.load() - rgaToResultNsBefore;
    const uint64_t rgaToResultCount = cameraRgaToResultCount_.load() - rgaToResultCountBefore;

    cameraBenchmarkActive_ = false;
    ui->imageLabel->removeEventFilter(this);
    stopCamera();
#if defined(ANTENNA_CAMERA_PROFILE)
    if (profile) {
        CameraProfile::print();
#if defined(__linux__)
        CameraProfile::printCpu(cpuBefore, cpuAfter, seconds);
#endif
    }
#endif

    qInfo() << "CAMERA_BENCHMARK"
            << "platform" << QApplication::platformName()
            << "frame_driven" << cameraFrameDriven_
            << "direct_rgb" << cameraDirectRgbInput_
            << "shared_dma" << cameraSharedDma_
            << "seconds" << seconds << "poll_ms" << cameraTimer->interval()
            << "received" << after.received - before.received
            << "capture_fps" << (after.received - before.received) / seconds
            << "rga" << after.hardwareConverted - before.hardwareConverted
            << "rga_fps" << (after.hardwareConverted - before.hardwareConverted) / seconds
            << "cpu_resize" << after.cpuConverted - before.cpuConverted
            << "skipped" << after.skipped - before.skipped
            << "pool_dropped" << after.dropped - before.dropped
            << "invalid" << after.invalid - before.invalid
            << "conversion_failed" << after.conversionFailed - before.conversionFailed
            << "inference" << inference
            << "inference_failed" << failures
            << "detection_fps" << inference / seconds
            << "mean_detection_ms" << (timed ? inferenceNs / (timed * 1e6) : 0)
            << "mean_rga_to_result_ms" << (rgaToResultCount ? rgaToResultNs / (rgaToResultCount * 1e6) : 0)
            << "display_skipped" << skippedDisplay
            << "submitted" << cameraDisplaySubmitted_
            << "painted" << cameraDisplayPainted_
            << "display_fps" << cameraDisplayPainted_ / seconds;
    return inference > 0 && cameraDisplayPainted_ > 0 &&
           failures == 0 && after.invalid == before.invalid &&
           after.conversionFailed == before.conversionFailed;
}

bool Widget::runVideoSmoke()
{
    if (!modelLoaded || !visioner || !resMLPLoaded_ || camera || calibration_->calibrated())
        return false;
    QTemporaryDir fixture;
    if (!fixture.isValid())
        return false;
    cv::Mat sample = cv::imread(samplePath_.toStdString(), cv::IMREAD_COLOR);
    if (sample.empty())
        return false;
    cv::resize(sample, sample, cv::Size(640, 480));
    const QString path = fixture.filePath("sample.avi");
    cv::VideoWriter writer(path.toStdString(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                           10.0, sample.size());
    if (!writer.isOpened())
        return false;
    for (int i = 0; i < 8; ++i)
        writer.write(sample);
    writer.release();
    if (!startVideoPlayback(path))
        return false;

    QEventLoop loop;
    QTimer poll;
    poll.setInterval(50);
    connect(&poll, &QTimer::timeout, &loop, [&]() {
        if (!videoPlaying_)
            loop.quit();
    });
    QTimer::singleShot(5000, &loop, &QEventLoop::quit);
    poll.start();
    loop.exec();
    const bool complete = !videoPlaying_ && !videoCapture_ && videoProcessed_ == 8 &&
                          videoInferenceFailed_ == 0 && !processedImage.empty();
    if (videoPlaying_)
        stopVideoPlayback();
    qInfo() << "QT_VIDEO" << "frames" << videoProcessed_ << "inference_failed" << videoInferenceFailed_;
    if (complete)
        qInfo() << "PASS: Qt local MJPEG video inference and EOF cleanup";
    return complete;
}
