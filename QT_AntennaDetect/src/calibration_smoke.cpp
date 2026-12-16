#include "widget.h"
#include "calibration_page.h"
#include <QApplication>
#include <QDebug>
#include <QDoubleSpinBox>
#include <QFile>
#include <QPushButton>
#include <QStackedLayout>
#include <QScopedValueRollback>
#include <QTemporaryDir>

#define CHECK_CAL(expr) do { if (!(expr)) { qWarning() << "Calibration check failed" << __LINE__ << #expr; return false; } } while (false)

bool Widget::runCalibrationSmoke()
{
    if (camera || isDetecting) return false;
    pages_->setCurrentWidget(calibration_);
    QApplication::processEvents();
    const bool ok = calibration_->runSelfTest("qt_smoke_calibration.png");
    pages_->setCurrentIndex(0);
    return ok;
}

bool CalibrationPage::runSelfTest(const QString& screenshot)
{
    // No physical samples, camera access or files in the real calibration directory.
    QTemporaryDir temp;
    CHECK_CAL(temp.isValid());
    QScopedValueRollback<QString> testPath(directory_,temp.path());
    Plane::Camera setup{"synthetic",1024,614,0,0,4,int(PixelType_Gvsp_BayerGR8)};
    attach(setup);
    begin();
    CHECK_CAL(setup.content()==cv::Rect(0,128,640,382));
    CHECK_CAL(!calibrated() && !apply_->isEnabled());
    cv::Mat frame(640,640,CV_8UC3,cv::Scalar(114,114,114));
    frame(setup.content()).setTo(cv::Scalar(22,47,71));
    auto point = [](int x,int y) {
        return DetectionResult{"antenna",0,0.98f,{x-9,y-9,x+9,y+9}};
    };
    auto d = point(320,320);
    sample_->click();
    consume(frame,frame,{d},true);
    CHECK_CAL(samples_.size()==1);
    consume(frame,frame,{d,d},true);
    CHECK_CAL(samples_.empty());
    consume(frame,frame,{point(200,130)},true);
    CHECK_CAL(samples_.empty());
    sample_->click();
    CHECK_CAL(!deadline_.isActive());
    for (int i=0;i<Plane::Count;++i) {
        CHECK_CAL(selected_==i);
        const int x = 320+int(points_[i].mm.x*0.5);
        const int y = 320+int(points_[i].mm.y*0.4);
        sample_->click();
        for (int j=0;j<Plane::Frames;++j) {
            const auto target = point(x+j%3-1,y);
            auto annotated = frame.clone();
            cv::rectangle(annotated,cv::Rect(x-9,y-9,19,19),cv::Scalar(122,236,209),2);
            consume(frame,annotated,{target},true);
        }
        CHECK_CAL(points_[i].ready() && points_[i].pixel==cv::Point2f(x,y));
        CHECK_CAL(points_[i].jitter>0.8 && points_[i].jitter<0.83);
        QFile csv(directory_+"/"+points_[i].sampleId+"/samples.csv");
        CHECK_CAL(csv.open(QIODevice::ReadOnly) && csv.readAll().count('\n')==31);
        CHECK_CAL(QFile::exists(directory_+"/"+points_[i].sampleId+"/frame-2.png"));
    }
    CHECK_CAL(apply_->isEnabled() && candidate_.checkMax < 0.001 && !calibrated());
    x_->setValue(151);
    CHECK_CAL(!apply_->isEnabled());
    x_->setValue(150);
    CHECK_CAL(apply_->isEnabled());
    apply_->click();
    CHECK_CAL(calibrated());
    QApplication::processEvents();
    CHECK_CAL(grab().save(screenshot));
    CHECK_CAL(rect().contains(apply_->geometry()) && rect().contains(back_->geometry()));
    active_ = {};
    attach(setup);
    float x=0,y=0;
    bool atBoundary = false;
    CHECK_CAL(projectForControl(point(395,260), x, y, atBoundary) && !atBoundary &&
              std::abs(x-150)<0.01 && std::abs(y+150)<0.01);
    cv::Point2f outside;
    CHECK_CAL(!active_.project({600, 260}, outside));
    CHECK_CAL(projectForControl(point(600,260), x, y, atBoundary) && atBoundary &&
              std::abs(x-300)<0.01 && std::abs(y+150)<0.01);
    CHECK_CAL(projectForControl(point(600,480), x, y, atBoundary) && atBoundary &&
              std::abs(x-300)<0.01 && std::abs(y-300)<0.01);
    CHECK_CAL(!projectForControl(point(638,480), x, y, atBoundary));
    auto source = points_;
    source[9].mm.x+=22;
    Plane::Mapping test;
    CHECK_CAL(test.solve(source,setup).isEmpty() && test.fitMax<0.001 &&
              std::abs(test.checkMax-22)<0.01 && std::abs(test.checkRms-11)<0.01);
    CHECK_CAL(Plane::encode(test,source,setup,10).isEmpty());
    source[1].pixel = source[0].pixel;
    CHECK_CAL(!test.solve(source,setup).isEmpty() && test.h.empty());
    source=points_;
    for (auto& p:source) p.pixel.y=300;
    CHECK_CAL(!test.solve(source,setup).isEmpty());
    source=points_;
    for (auto& p:source) {
        const double w = 1.0 + 0.00025*p.mm.x - 0.00015*p.mm.y;
        p.pixel = {float(315+(0.49*p.mm.x-0.025*p.mm.y)/w),
                   float(316+(0.018*p.mm.x+0.41*p.mm.y)/w)};
    }
    CHECK_CAL(test.solve(source,setup).isEmpty() && test.checkMax < 0.001);
    setup.offsetX=4;
    attach(setup);
    CHECK_CAL(!calibrated());
    setup.offsetX=0;
    setup.serial="different";
    attach(setup);
    CHECK_CAL(!calibrated());
    setup.serial="synthetic";
    CHECK_CAL(Plane::writeAtomic(activePath(),"{}"));
    attach(setup);
    CHECK_CAL(!calibrated());
    qInfo() << "PASS: calibration 13x30, projection and boundary coordinates, JSON, mismatch, invalid input";
    return true;
}
