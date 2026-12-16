#pragma once

#include <QJsonObject>
#include <QString>
#include <opencv2/core.hpp>
#include <array>
#include <vector>

namespace Plane {
constexpr int FitCount = 9;
constexpr int Count = FitCount + 4;
constexpr int Frames = 30;
constexpr int Side = 640;

struct Camera {
    QString serial;
    int width = 0, height = 0;
    int offsetX = -1, offsetY = -1;
    int binning = 0, format = 0;
    bool valid() const;
    cv::Rect content() const;
    QJsonObject describe() const;
};

struct Point {
    cv::Point2f mm, pixel;
    double jitter = 0;
    QString sampleId;
    bool ready() const { return !sampleId.isEmpty(); }
};
using Points = std::array<Point, Count>;
Points defaults();
cv::Point2f median(const std::vector<cv::Point2f>& samples, double& jitter);

struct Mapping {
    cv::Mat h;
    std::vector<cv::Point2f> hull;
    std::vector<cv::Point2f> worldHull;
    std::array<double, Count> errors{};
    double fitMax = 0, checkMax = 0, checkRms = 0;
    bool project(cv::Point2f pixel, cv::Point2f& mm) const;
    bool projectForControl(cv::Point2f pixel, cv::Point2f& mm, bool& atBoundary) const;
    QString solve(const Points& points, const Camera& camera);
};

bool writeAtomic(const QString& name, const QByteArray& bytes);
QByteArray encode(const Mapping& mapping, const Points& points, const Camera& camera, double tolerance);
bool load(const QString& path, const Camera& camera, Mapping& result);
}
