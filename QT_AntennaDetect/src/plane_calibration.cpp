#include "plane_calibration.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace Plane {
cv::Rect Camera::content() const
{
    // Same integer alignment as HikCamera::rga_letterbox. Coordinates include padding.
    if (width <= 0 || height <= 0) return {};
    const float scale = std::min(float(Side) / width, float(Side) / height);
    const int w = int(width * scale) & ~3, h = int(height * scale) & ~1;
    return {((Side - w) / 2) & ~1, ((Side - h) / 2) & ~1, w, h};
}

bool Camera::valid() const
{
    return !serial.isEmpty() && offsetX >= 0 && offsetY >= 0 && binning > 0 &&
           format != 0 && content().area() > 0;
}

QJsonObject Camera::describe() const
{
    return {{"serial", serial}, {"width", width}, {"height", height},
            {"offset_x", offsetX}, {"offset_y", offsetY}, {"binning", binning},
            {"pixel_format", format}, {"space", "rga-640x640-letterbox-v1"}};
}

Points defaults()
{
    Points points{};
    for (int i = 0; i < FitCount; ++i)
        points[i].mm = {float(i % 3 - 1) * 300, float(i / 3 - 1) * 300};
    for (int i = 0; i < Count - FitCount; ++i)
        points[FitCount + i].mm = {i % 2 ? 150.f : -150.f, i / 2 ? 150.f : -150.f};
    return points;
}

cv::Point2f median(const std::vector<cv::Point2f>& samples, double& jitter)
{
    CV_Assert(samples.size() == Frames);
    std::array<float, Frames> x{}, y{};
    for (int i = 0; i < Frames; ++i) {
        x[i] = samples[i].x;
        y[i] = samples[i].y;
    }
    std::sort(x.begin(), x.end());
    std::sort(y.begin(), y.end());
    const int k = Frames / 2;
    const cv::Point2f center((x[k-1]+x[k])/2, (y[k-1]+y[k])/2);
    double sum = 0;
    for (const auto& p : samples) sum += (p-center).dot(p-center);
    jitter = std::sqrt(sum / samples.size());
    return center;
}

static bool transform(const cv::Mat& h, cv::Point2f p, cv::Point2f& mm)
{
    const double* a = h.ptr<double>();
    const double w = a[6]*p.x + a[7]*p.y + a[8];
    if (!std::isfinite(w) || std::abs(w) < 1e-9) return false;
    mm = {float((a[0]*p.x + a[1]*p.y + a[2])/w), float((a[3]*p.x + a[4]*p.y + a[5])/w)};
    return std::isfinite(mm.x) && std::isfinite(mm.y);
}

bool Mapping::project(cv::Point2f pixel, cv::Point2f& mm) const
{
    return !h.empty() && std::isfinite(pixel.x) && std::isfinite(pixel.y) &&
           cv::pointPolygonTest(hull, pixel, false) >= 0 && transform(h, pixel, mm);
}

static bool clampToHull(const std::vector<cv::Point2f>& polygon, cv::Point2f& point)
{
    if (cv::pointPolygonTest(polygon, point, false) >= 0) return false;
    auto nearest = polygon.front();
    float bestDistance = std::numeric_limits<float>::infinity();
    auto previous = polygon.back();
    for (const auto& vertex : polygon) {
        const auto edge = vertex - previous;
        const float fraction = std::max(0.f, std::min(1.f, (point - previous).dot(edge) / edge.dot(edge)));
        const auto candidate = previous + fraction * edge;
        const auto delta = point - candidate;
        const float distance = delta.dot(delta);
        if (distance < bestDistance) {
            bestDistance = distance;
            nearest = candidate;
        }
        previous = vertex;
    }
    point = nearest;
    return true;
}

bool Mapping::projectForControl(cv::Point2f pixel, cv::Point2f& mm, bool& atBoundary) const
{
    if (h.empty() || hull.empty() || worldHull.empty() || !std::isfinite(pixel.x) || !std::isfinite(pixel.y))
        return false;
    const bool pixelClamped = clampToHull(hull, pixel);
    if (!transform(h, pixel, mm)) return false;
    // The fitted transform can overshoot the measured millimeter boundary slightly.
    const bool worldClamped = clampToHull(worldHull, mm);
    atBoundary = pixelClamped || worldClamped;
    return true;
}

QString Mapping::solve(const Points& points, const Camera& camera)
{
    *this = Mapping{};
    if (!camera.valid()) return "无法核对相机，请检查序列号和采集区域";
    const cv::Rect2f roi = camera.content();
    std::vector<cv::Point2f> src, dst, polygon, world;
    for (int i = 0; i < Count; ++i) {
        const auto& p = points[i];
        if (!p.ready() || !roi.contains(p.pixel) || !std::isfinite(p.mm.x) ||
            !std::isfinite(p.mm.y) || !std::isfinite(p.jitter) || p.jitter < 0)
            return "采样不完整或坐标无效";
        for (int j = 0; j < i; ++j) {
            if (cv::norm(points[j].pixel-p.pixel) < 1 || cv::norm(points[j].mm-p.mm) < 0.01)
                return QString("点 %1 与点 %2 重合，请检查后重采").arg(j+1).arg(i+1);
        }
        if (i < FitCount) {
            src.push_back(p.pixel);
            dst.push_back(p.mm);
        }
    }
    cv::convexHull(src, polygon);
    cv::convexHull(dst, world);
    if (cv::contourArea(polygon) < 1 || cv::contourArea(world) < 1)
        return "标定点共线或覆盖范围过小";
    for (int i = FitCount; i < Count; ++i) {
        if (cv::pointPolygonTest(polygon, points[i].pixel, false) < 0 ||
            cv::pointPolygonTest(world, points[i].mm, false) < 0)
            return QString("验证点 V%1 超出标定范围").arg(i-FitCount+1);
    }
    cv::Mat matrix;
    try {
        matrix = cv::findHomography(src, dst, 0);
    } catch (const cv::Exception&) {
        return "无法拟合，请检查点位";
    }
    cv::Mat inverse;
    if (matrix.empty() || !cv::checkRange(matrix) || cv::invert(matrix, inverse, cv::DECOMP_SVD) < 1e-12)
        return "标定矩阵退化，请检查点位";
    const double* a = matrix.ptr<double>();
    double sign = 0;
    for (int i = 0; i < Count; ++i) {
        const auto& p = points[i];
        const double w = a[6]*p.pixel.x+a[7]*p.pixel.y+a[8];
        cv::Point2f predicted;
        if (sign*w < 0 || !transform(matrix, p.pixel, predicted))
            return "映射在工作区内不连续，请检查点位";
        sign = w;
        errors[i] = cv::norm(predicted-p.mm);
        if (i < FitCount) fitMax = std::max(fitMax, errors[i]);
        else {
            checkMax = std::max(checkMax, errors[i]);
            checkRms += errors[i]*errors[i];
        }
    }
    checkRms = std::sqrt(checkRms/(Count-FitCount));
    h = matrix;
    hull = polygon;
    worldHull = world;
    return {};
}

bool writeAtomic(const QString& name, const QByteArray& bytes)
{
    QSaveFile out(name);
    return out.open(QIODevice::WriteOnly) && out.write(bytes) == bytes.size() && out.commit();
}

QByteArray encode(const Mapping& m, const Points& points, const Camera& camera, double tolerance)
{
    if (m.h.empty() || !std::isfinite(tolerance) || tolerance <= 0 ||
        std::max(m.fitMax, m.checkMax) > tolerance) return {};
    QJsonArray matrix, data;
    for (int i = 0; i < 9; ++i) matrix.append(m.h.ptr<double>()[i]);
    for (int i = 0; i < Count; ++i) {
        const auto& p = points[i];
        data.append(QJsonObject{{"role", i < FitCount ? "fit" : "check"}, {"sample", p.sampleId},
            {"x_mm", p.mm.x}, {"y_mm", p.mm.y}, {"u", p.pixel.x}, {"v", p.pixel.y},
            {"rms_px", p.jitter}, {"error_mm", m.errors[i]}});
    }
    return QJsonDocument(QJsonObject{{"version", 1}, {"camera", camera.describe()},
        {"matrix", matrix}, {"points", data}, {"frames_per_point", Frames},
        {"limit_mm", tolerance}, {"check_rms_mm", m.checkRms},
        {"check_max_mm", m.checkMax}, {"fit_max_mm", m.fitMax}}).toJson();
}

bool load(const QString& path, const Camera& camera, Mapping& result)
{
    result = Mapping{};
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly) || file.size() > 65536) return false;
    const auto doc = QJsonDocument::fromJson(file.readAll()).object();
    const auto data = doc["points"].toArray(), matrix = doc["matrix"].toArray();
    const double limit = doc["limit_mm"].toDouble();
    if (doc["version"].toInt() != 1 || doc["camera"].toObject() != camera.describe() ||
        doc["frames_per_point"].toInt() != Frames || data.size() != Count || matrix.size() != 9 ||
        limit <= 0 || !std::isfinite(limit)) return false;
    const double bad = std::numeric_limits<double>::quiet_NaN();
    Points points{};
    for (int i = 0; i < Count; ++i) {
        const auto p = data[i].toObject();
        if (p["role"].toString() != (i < FitCount ? "fit" : "check")) return false;
        points[i] = {{float(p["x_mm"].toDouble(bad)), float(p["y_mm"].toDouble(bad))},
                     {float(p["u"].toDouble(bad)), float(p["v"].toDouble(bad))},
                     p["rms_px"].toDouble(bad), p["sample"].toString()};
    }
    Mapping check;
    if (!check.solve(points,camera).isEmpty() || std::max(check.fitMax,check.checkMax) > limit)
        return false;
    for (int i = 0; i < 9; ++i) {
        const double v = matrix[i].toDouble(bad);
        if (!std::isfinite(v) || std::abs(v-check.h.ptr<double>()[i]) > 1e-7*(1+std::abs(v)))
            return false;
    }
    result = check;
    return true;
}
}
