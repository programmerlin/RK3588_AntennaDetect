#include "calibration_page.h"
#include "Antenna_Visioner.h"
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QGridLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTextStream>
#include <QStyle>
#include <QUuid>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>

namespace {
QDoubleSpinBox* millimeters(double min, double max)
{
    auto spin = new QDoubleSpinBox;
    spin->setDecimals(1);
    spin->setRange(min, max);
    spin->setSingleStep(1);
    spin->setMinimumHeight(36);
    spin->setAccelerated(true);
    return spin;
}

QString number(double n) { return QString::number(n, 'f', 2); }
}

CalibrationPage::CalibrationPage(const QString& directory, QWidget* parent)
    : QFrame(parent), directory_(directory)
{
    setObjectName("calibration");
    setStyleSheet(R"(
        #calibration {background:#eff4f8;}
        QLabel {font-size:15px;color:#243c52;}
        QLabel#heading {font-size:20px;font-weight:bold;}
        QLabel#summary {color:#10548a;background:#dfeef9;padding:6px;border-radius:5px;}
        QPushButton,QDoubleSpinBox {background:white;color:#203a50;border:1px solid #bbcbd9;
            border-radius:5px;font-size:15px;min-height:34px;padding:0 6px;}
        QPushButton[done="true"] {background:#d9f3ea;color:#106453;border-color:#74bba4;}
        QPushButton:checked {background:#175d9a;color:white;border:2px solid #0f4477;}
        QPushButton#capture {background:#1767a4;color:white;}
        QPushButton#apply {background:#08735e;color:white;}
        QPushButton:pressed {background:#a3cbe8;color:#152d42;}
        QPushButton:disabled,QPushButton#apply:disabled {background:#e2e8ee;color:#748494;}
        QDoubleSpinBox::up-button,QDoubleSpinBox::down-button {width:24px;}
    )");
    auto layout = new QHBoxLayout(this);
    layout->setContentsMargins(16,12,16,12);
    layout->setSpacing(20);
    auto left = new QVBoxLayout;
    auto right = new QVBoxLayout;
    left->setSpacing(8);
    right->setSpacing(6);
    layout->addLayout(left, 1);
    layout->addLayout(right, 1);

    auto heading = new QHBoxLayout;
    back_ = new QPushButton("返回检测");
    heading->addWidget(back_);
    auto title = new QLabel("相机平面标定");
    title->setObjectName("heading");
    heading->addWidget(title);
    heading->addStretch();
    state_ = new QLabel;
    heading->addWidget(state_);
    left->addLayout(heading);
    preview_ = new QLabel;
    preview_->setAlignment(Qt::AlignCenter);
    preview_->setMinimumSize(1,1);
    preview_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    preview_->setStyleSheet("background:#112332;color:#ffffff;border-radius:6px;");
    left->addWidget(preview_,1);
    live_ = new QLabel;
    left->addWidget(live_);
    auto hint = new QLabel("固定相机和焦距，保持目标在同一平面。只保留一根完整天线，移到所选位置并静止后再采集。");
    hint->setWordWrap(true);
    left->addWidget(hint);
    auto ops = new QHBoxLayout;
    reset_ = new QPushButton("重置本轮采样");
    disable_ = new QPushButton("停用已保存标定");
    ops->addWidget(reset_);
    ops->addWidget(disable_);
    left->addLayout(ops);

    progress_ = new QLabel;
    right->addWidget(progress_);
    auto grid = new QGridLayout;
    grid->setSpacing(5);
    auto checks = new QGridLayout;
    checks->setSpacing(5);
    for (int i = 0; i < Plane::Count; ++i) {
        auto button = buttons_[i] = new QPushButton;
        button->setCheckable(true);
        button->setMinimumHeight(39);
        connect(button,&QPushButton::clicked,this,[this,i]{ select(i); });
        if (i < Plane::FitCount) grid->addWidget(button,i/3,i%3);
        else checks->addWidget(button,(i-Plane::FitCount)/2,(i-Plane::FitCount)%2);
    }
    right->addLayout(grid);
    right->addWidget(new QLabel("独立验证点  ·  不参与拟合"));
    right->addLayout(checks);
    auto coords = new QHBoxLayout;
    x_ = millimeters(-9999,9999);
    y_ = millimeters(-9999,9999);
    coords->addWidget(new QLabel("X (mm)"));
    coords->addWidget(x_,1);
    coords->addWidget(new QLabel("Y (mm)"));
    coords->addWidget(y_,1);
    right->addLayout(coords);
    stats_ = new QLabel;
    right->addWidget(stats_);
    sample_ = new QPushButton;
    sample_->setObjectName("capture");
    right->addWidget(sample_);
    message_ = new QLabel;
    message_->setWordWrap(true);
    message_->setMinimumHeight(38);
    right->addWidget(message_);
    summary_ = new QLabel;
    summary_->setObjectName("summary");
    summary_->setWordWrap(true);
    summary_->setMinimumHeight(50);
    right->addWidget(summary_);
    auto saveRow = new QHBoxLayout;
    limit_ = millimeters(0.1,100);
    limit_->setValue(10);
    saveRow->addWidget(new QLabel("误差上限 (mm)"));
    saveRow->addWidget(limit_,1);
    apply_ = new QPushButton("保存并启用");
    apply_->setObjectName("apply");
    saveRow->addWidget(apply_,1);
    right->addLayout(saveRow);
    deadline_.setSingleShot(true);
    connect(&deadline_,&QTimer::timeout,this,[this]{cancel("采集超时，请确认目标完整、静止且只有一个");});
    connect(sample_,&QPushButton::clicked,this,&CalibrationPage::capture);
    connect(apply_,&QPushButton::clicked,this,&CalibrationPage::save);
    connect(limit_,static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
            this,[this]{ refresh(); });
    for (auto spin : {x_, y_})
        connect(spin,static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
                this,&CalibrationPage::updateSaveState);
    connect(back_,&QPushButton::clicked,this,&CalibrationPage::returnToDetection);
    connect(reset_,&QPushButton::clicked,this,[this]{
        if (QMessageBox::question(this,"重新采样","清空本轮点位？已保存的标定和图片会保留。")
                == QMessageBox::Yes) resetDraft();
    });
    connect(disable_,&QPushButton::clicked,this,[this]{
        if (QMessageBox::question(this,"停用标定","归档当前标定并停止显示物理坐标？")
                != QMessageBox::Yes) return;
        const auto backup = directory_ + "/disabled-" + QUuid::createUuid().toString() + ".json";
        if (!QFile::rename(activePath(),backup)) {
            message_->setText("无法归档，原标定保持不变");
            return;
        }
        active_ = {};
        cancel("已停用。重新采集或确认当前数据后可再次保存。");
    });
}

QString CalibrationPage::activePath() const { return directory_ + "/current.json"; }

void CalibrationPage::attach(const Plane::Camera& camera)
{
    const bool changed = camera_.describe() != camera.describe();
    camera_ = camera;
    Plane::load(activePath(),camera_,active_);
    if (changed) resetDraft();
    else cancel({});
}

void CalibrationPage::begin()
{
    previewReceived_ = false;
    preview_->setText("等待实时画面");
    live_->setText("等待检测结果");
    select(selected_);
    if (!camera_.valid()) message_->setText("无法确认相机序列号或采集区域，标定已禁用");
    else if (!calibrated() && QFile::exists(activePath()))
        message_->setText("已有文件无效或与当前相机不匹配，未启用");
}

void CalibrationPage::returnToDetection()
{
    cancel({});
    emit leave();
}

void CalibrationPage::resetDraft()
{
    session_ = QUuid::createUuid().toString().mid(1,36);
    points_ = Plane::defaults();
    candidate_ = {};
    select(0);
}

QString CalibrationPage::pointName(int i) const
{
    return i < Plane::FitCount ? QString("P%1").arg(i+1) : QString("V%1").arg(i-Plane::FitCount+1);
}

void CalibrationPage::select(int i)
{
    selected_ = i;
    x_->setValue(points_[i].mm.x);
    y_->setValue(points_[i].mm.y);
    cancel("坐标可微调，修改后需重新采集本点。");
}

void CalibrationPage::refresh()
{
    const bool busy = deadline_.isActive();
    const auto& p = points_[selected_];
    int total = 0;
    for (int i = 0; i < Plane::Count; ++i) {
        auto b = buttons_[i];
        const auto& pt = points_[i];
        b->setText(QString("%1  %2, %3").arg(pointName(i)).arg(pt.mm.x).arg(pt.mm.y));
        b->setProperty("done",pt.ready());
        b->setChecked(i == selected_);
        b->setEnabled(!busy);
        b->style()->unpolish(b);
        b->style()->polish(b);
        if (pt.ready()) ++total;
    }
    state_->setText(calibrated() ? "已启用标定" : "未标定");
    progress_->setText(QString("标定点  ·  毫米                          已采集 %1 / %2").arg(total).arg(Plane::Count));
    stats_->setText(p.ready() ? QString("%1  中心 (%2, %3)  抖动 %4 px%5")
        .arg(pointName(selected_)).arg(p.pixel.x).arg(p.pixel.y).arg(number(p.jitter))
        .arg(candidate_.h.empty() ? QString() : "  误差 " + number(candidate_.errors[selected_]) + " mm")
        : pointName(selected_) + "  待采集");
    sample_->setText(busy ? "取消采集" : (p.ready() ? "重新采集 30 帧" : "采集 30 帧"));
    sample_->setEnabled(camera_.valid());
    reset_->setEnabled(!busy);
    disable_->setEnabled(!busy && calibrated());
    x_->setEnabled(!busy);
    y_->setEnabled(!busy);
    limit_->setEnabled(!busy);
    if (!candidate_.h.empty()) {
        const bool valid = std::max(candidate_.fitMax,candidate_.checkMax) <= limit_->value();
        summary_->setText(QString("拟合最大 %1 mm    验证最大 %2 mm\n验证均方根 %3 mm    %4")
            .arg(number(candidate_.fitMax)).arg(number(candidate_.checkMax)).arg(number(candidate_.checkRms))
            .arg(valid ? "误差在上限内" : "超限，请检查点位"));
    } else if (total < Plane::Count) {
        summary_->setText("绿色表示已采集。完成 9 个标定点和 4 个验证点后自动计算，请按实际精度要求设置误差上限。");
    }
    updateSaveState();
}

void CalibrationPage::updateSaveState()
{
    const auto& point = points_[selected_];
    const bool modified = point.ready() && (float(x_->value()) != point.mm.x || float(y_->value()) != point.mm.y);
    apply_->setText(modified ? "请重采本点" : "保存并启用");
    apply_->setEnabled(!modified && !deadline_.isActive() && !candidate_.h.empty() &&
                       std::max(candidate_.fitMax,candidate_.checkMax) <= limit_->value());
}

void CalibrationPage::cancel(const QString& message)
{
    deadline_.stop();
    images_.clear();
    samples_.clear();
    confidence_.clear();
    message_->setText(message);
    refresh();
}

void CalibrationPage::capture()
{
    if (deadline_.isActive()) { cancel("已取消，本点原有数据保留"); return; }
    deadline_.start(15000);
    message_->setText("正在采集，请保持目标静止");
    refresh();
}

bool CalibrationPage::usableTarget(const DetectionResult& d, const cv::Rect& roi)
{
    return std::isfinite(d.prop) && d.prop >= BOX_THRESH && d.className == "antenna" &&
        d.box[0] > roi.x && d.box[1] > roi.y && d.box[2] > d.box[0] && d.box[3] > d.box[1] &&
        d.box[2] < roi.x+roi.width-1 && d.box[3] < roi.y+roi.height-1;
}

void CalibrationPage::consume(const cv::Mat& original, const cv::Mat& annotated,
                              const std::vector<DetectionResult>& detections, bool success)
{
    if (original.size() != cv::Size(Plane::Side,Plane::Side) || original.type()!=CV_8UC3 ||
        annotated.size() != original.size() || annotated.type()!=CV_8UC3) {
        cancel("相机图像规格不匹配");
        return;
    }
    // Crop the preview only. All saved images and pixel coordinates retain the full 640 square.
    auto roi = camera_.content();
    if (roi.area() == 0) return;
    const auto view = annotated(roi);
    const QImage image(view.data,view.cols,view.rows,int(view.step),QImage::Format_RGB888);
    preview_->setPixmap(QPixmap::fromImage(image.scaled(preview_->size(),Qt::KeepAspectRatio,Qt::FastTransformation)));
    previewReceived_ = true;
    if (!success || detections.size()!=1 || !usableTarget(detections.front(),roi)) {
        live_->setText(!success ? "推理失败" : detections.empty() ? "未检测到天线" :
            detections.size()>1 ? "检测到多个目标" : "请让天线完整进入画面");
        if (deadline_.isActive()) {
            samples_.clear();
            images_.clear();
            confidence_.clear();
            message_->setText("等待连续 30 帧有效检测，当前 0 / 30");
        }
        return;
    }
    const auto& d = detections.front();
    cv::Point2f center((d.box[0]+d.box[2])/2.f,(d.box[1]+d.box[3])/2.f);
    live_->setText(QString("检测中心 (%1, %2) px     置信度 %3%")
        .arg(center.x).arg(center.y).arg(number(d.prop*100)));
    if (!deadline_.isActive()) return;
    samples_.push_back(center);
    images_.push_back(original); // Independent CPU copy, never retain a DMA pool buffer.
    confidence_.push_back(d.prop);
    message_->setText(QString("保持静止    %1 / 30").arg(int(samples_.size())));
    if (samples_.size()==Plane::Frames) complete();
}

void CalibrationPage::complete()
{
    deadline_.stop();
    Plane::Point point;
    point.mm = {float(x_->value()),float(y_->value())};
    point.pixel = Plane::median(samples_,point.jitter);
    point.sampleId = session_ + "/" + pointName(selected_) + "-" + QUuid::createUuid().toString().mid(1,8);
    const QString folder = directory_ + "/" + point.sampleId;
    if (!QDir().mkpath(folder)) { cancel("无法创建采样目录，原点位未变"); return; }

    int best = 0;
    QByteArray raw;
    QTextStream csv(&raw,QIODevice::WriteOnly);
    csv << "frame,x_mm,y_mm,u_px,v_px,confidence\n";
    for (int i=0; i<Plane::Frames; ++i) {
        if (cv::norm(samples_[i]-point.pixel) < cv::norm(samples_[best]-point.pixel)) best=i;
        csv << (i+1) << ',' << point.mm.x << ',' << point.mm.y << ','
            << samples_[i].x << ',' << samples_[i].y << ',' << confidence_[i] << '\n';
    }
    csv.flush();
    std::vector<uchar> png;
    try {
        cv::Mat bgr;
        cv::cvtColor(images_[best],bgr,cv::COLOR_RGB2BGR);
        if (!cv::imencode(".png",bgr,png,{cv::IMWRITE_PNG_COMPRESSION,1})) png.clear();
    } catch (const cv::Exception&) {
        png.clear();
    }
    if (png.empty() || !Plane::writeAtomic(folder+"/samples.csv",raw) ||
        !Plane::writeAtomic(folder+QString("/frame-%1.png").arg(best+1),
            QByteArray::fromRawData(reinterpret_cast<const char*>(png.data()),int(png.size())))) {
        cancel("写入采样文件失败，请检查存储空间");
        return;
    }
    points_[selected_] = point;
    const auto saved = pointName(selected_) + QString(" 已采集，中心 (%1, %2)，抖动 %3 px")
        .arg(point.pixel.x).arg(point.pixel.y).arg(number(point.jitter));
    for (int i=1; i<Plane::Count; ++i) {
        const int next = (selected_+i)%Plane::Count;
        if (!points_[next].ready()) {
            select(next);
            message_->setText(saved);
            return;
        }
    }
    const auto error = candidate_.solve(points_,camera_);
    if (!error.isEmpty()) summary_->setText(error);
    cancel(saved);
}

void CalibrationPage::save()
{
    if (!apply_->isEnabled()) return;
    const auto data = Plane::encode(candidate_,points_,camera_,limit_->value());
    if (data.isEmpty() || deadline_.isActive()) return;
    const auto archive = directory_+"/"+session_+"/mapping.json";
    Plane::Mapping verified;
    if (!Plane::writeAtomic(archive,data) || !Plane::load(archive,camera_,verified) ||
        !Plane::writeAtomic(activePath(),data)) {
        message_->setText("保存或回读失败，原标定保持不变");
        return;
    }
    active_ = verified;
    cancel("标定已保存并生效，返回检测查看毫米坐标。");
}

bool CalibrationPage::projectForControl(const DetectionResult& d, float& x, float& y, bool& atBoundary) const
{
    if (!calibrated() || !usableTarget(d,camera_.content())) return false;
    cv::Point2f mm;
    if (!active_.projectForControl({(d.box[0]+d.box[2])/2.f,(d.box[1]+d.box[3])/2.f}, mm, atBoundary))
        return false;
    x = mm.x;
    y = mm.y;
    return true;
}
