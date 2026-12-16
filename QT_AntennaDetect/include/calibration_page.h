#pragma once

#include "plane_calibration.h"
#include <QFrame>
#include <QTimer>

class QLabel;
class QPushButton;
class QDoubleSpinBox;
struct DetectionResult;

class CalibrationPage final : public QFrame {
    Q_OBJECT
public:
    explicit CalibrationPage(const QString& directory, QWidget* parent = nullptr);
    void attach(const Plane::Camera& camera);
    void begin();
    bool cameraReady() const { return camera_.valid() && previewReceived_; }
    void returnToDetection();
    void consume(const cv::Mat& original, const cv::Mat& annotated,
                 const std::vector<DetectionResult>& detections, bool success);
    bool calibrated() const { return !active_.h.empty(); }
    bool projectForControl(const DetectionResult& target, float& x, float& y, bool& atBoundary) const;
    bool runSelfTest(const QString& screenshot);
    static bool usableTarget(const DetectionResult& detection, const cv::Rect& roi);

signals:
    void leave();

private:
    void select(int index);
    void refresh();
    void updateSaveState();
    void capture();
    void cancel(const QString& message);
    void complete();
    void save();
    void resetDraft();
    QString activePath() const;
    QString pointName(int index) const;

    QString directory_, session_;
    Plane::Camera camera_;
    Plane::Points points_ = Plane::defaults();
    Plane::Mapping active_, candidate_;
    int selected_ = 0;
    bool previewReceived_ = false;
    QTimer deadline_;
    std::vector<cv::Point2f> samples_;
    std::vector<cv::Mat> images_;
    std::vector<float> confidence_;

    QLabel *preview_, *live_, *message_, *stats_, *summary_, *state_, *progress_;
    QDoubleSpinBox *x_, *y_, *limit_;
    QPushButton *sample_, *apply_, *reset_, *disable_, *back_;
    std::array<QPushButton*, Plane::Count> buttons_{};
};
