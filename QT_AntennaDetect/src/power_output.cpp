#include "widget.h"
#include "ui_widget.h"
#include "calibration_page.h"
#include <QDir>
#include <QDebug>
#include <QPushButton>
#include <QRegularExpression>
#include <QStackedLayout>
#include <QScopedValueRollback>
#include <QTemporaryDir>
#include <algorithm>
#include <array>
#include <cmath>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <fcntl.h>
#include <unistd.h>

namespace {
using Link = modbus::PowerLink;

QStringList serialDevices(const QString& selection)
{
    QStringList result;
    const QRegularExpression usb("^tty(USB|ACM)[0-9]+$");
    for (const QString& name : QDir("/sys/class/tty").entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
        if (!usb.match(name).hasMatch()) continue;
        const QString node="/dev/"+name;
        if (selection!="auto" && selection!=node) continue;
        struct stat st{};
        QFile dev("/sys/class/tty/"+name+"/dev");
        if (::lstat(node.toLocal8Bit().constData(),&st)!=0 || !S_ISCHR(st.st_mode) ||
            !dev.open(QIODevice::ReadOnly)) continue;
        const QByteArray id=QByteArray::number(major(st.st_rdev))+":"+QByteArray::number(minor(st.st_rdev));
        if (dev.readAll().trimmed()==id) result.append(node);
    }
    return result;
}

QString progress(const Link& link)
{
    return QString("本组回执 %1/4").arg(link.acknowledged());
}
}

void Widget::offerPower(const float* volts, Link::Clock::time_point when)
{
    if (!isDetecting || !resMLPLoaded_ || !resMLP_.usesCalibratedVoltages() ||
        pages_->currentWidget()==calibration_ || !calibration_->calibrated()) {
        validPowerAt_ = {};
        if (power_ && power_->active()) stopPower();
        return;
    }
    validPowerAt_ = volts ? when : Link::Clock::time_point{};
    if (power_ && power_->active()) power_->submit(volts,when);
}

void Widget::stopPower()
{
    validPowerAt_={};
    if (power_ && power_->active()) power_->stop();
    refreshPower();
}

void Widget::refreshPower()
{
    if (!powerButton_) {
        ui->titleLabel->setText("天线检测系统 | 电源离线");
        return;
    }
    const bool active=power_ && power_->active();
    const bool ready=isDetecting && calibration_->calibrated() &&
        validPowerAt_!=Link::Clock::time_point{} &&
        Link::Clock::now()-validPowerAt_<=std::chrono::milliseconds(350);
    powerButton_->setChecked(active);
    powerButton_->setEnabled(active || ready);
    powerButton_->setText(active ? "停止下发" : "开始下发 CH7–10");
    QString text;
    if (!power_) {
        text=ready ? "天线检测 | 可下发 CH7–10" : "天线检测 | 下发关闭，等待标定和单目标";
    } else if (power_->state()==Link::State::Fault) {
        text=QString("下发中止 · %1 · %2 · 请核对电源")
            .arg(QString::fromStdString(power_->error()),progress(*power_));
    } else if (!active) {
        text="已停止下发，未关闭电源 · "+progress(*power_);
    } else if (power_->state()==Link::State::Confirmed) {
        text=QString(ready ? "CH7–10 第%1组回执" : "目标暂时无效 · 保持第%1组").arg(power_->groups());
        for (auto cv:power_->batch()) text+=" "+QString::number(cv/100.0,'f',2);
        text+=" V";
    } else if (!ready && power_->state()==Link::State::Waiting) {
        text="下发已启用 · 等待有效目标";
    } else {
        text=QString("CH7–10 第%1组 · %2").arg(power_->groups()+1).arg(progress(*power_));
        if (!ready) text.prepend("目标暂时无效 · 完成当前组 · ");
    }
    if (text!=ui->titleLabel->text()) {
        ui->titleLabel->setText(text);
        qInfo() << "[Power]" << text;
    }
}

void Widget::togglePower()
{
    if (!powerButton_ || powerDevice_.isEmpty()) return;
    if (power_ && power_->active()) { stopPower(); return; }
    refreshPower();
    if (!powerButton_->isEnabled()) return;
    const auto ports=serialDevices(powerDevice_);
    if (ports.size()!=1) {
        QMessageBox::warning(this,"未下发",ports.isEmpty() ?
            "未找到可用的 USB 串口，请检查转接线和设备节点。" :
            "有多个 USB 串口，请在 qt-device.ini 的 serial/device 指定电源串口。");
        return;
    }
    // Open only after an explicit selection. Discard any pre-arm camera frames.
    if (QMessageBox::question(this,"确认电源下发",
        QString("通过 %1 连续设置 CH7–10，范围 0.20–14.00 V。\n"
                "请确认该串口连接电源。四路依次写入，停止下发不会关闭电源。").arg(ports.first()),
        QMessageBox::Yes|QMessageBox::No,QMessageBox::No)!=QMessageBox::Yes) return;
    refreshPower();
    if (!powerButton_->isEnabled() || ports!=serialDevices(powerDevice_)) return;
    power_.reset(new Link(ports.first().toStdString(), std::chrono::milliseconds(powerWriteIntervalMs_)));
    power_->start();
    refreshPower();
}

// Exercise the packaged ResMLP and the real transmitter on a private PTY only.
bool Widget::runPowerSmoke()
{
    using Ms = std::chrono::milliseconds;
    if (!powerButton_ || !powerDevice_.isEmpty() || camera || !resMLPLoaded_ ||
        !resMLP_.usesCalibratedVoltages() || powerButton_->isEnabled()) return false;
    QTemporaryDir tmp;
    if (!tmp.isValid()) return false;
    Plane::Camera setup{"synthetic",1024,614,0,0,4,int(PixelType_Gvsp_BayerGR8)};
    auto points=Plane::defaults();
    for (auto& p:points) {
        p.sampleId="test";
        p.pixel={320+0.5f*p.mm.x,320+0.4f*p.mm.y};
    }
    Plane::Mapping mapping;
    if (!mapping.solve(points,setup).isEmpty() ||
        !Plane::writeAtomic(tmp.filePath("current.json"),Plane::encode(mapping,points,setup,10))) return false;
    CalibrationPage simulated(tmp.path());
    QScopedValueRollback<CalibrationPage*> replace(calibration_,&simulated);
    QScopedValueRollback<bool> detecting(isDetecting,true);
    const DetectionResult target{"antenna",0,0.98f,{166,195,184,213}};
    auto simulate=[&](int count, int xOffset = 0) {
        CameraFrame frame;
        frame.original=cv::Mat(640,640,CV_8UC3,cv::Scalar(114,114,114));
        frame.processed=frame.original.clone();
        frame.attempted=frame.succeeded=true;
        auto shiftedTarget = target;
        shiftedTarget.box[0] += xOffset;
        shiftedTarget.box[2] += xOffset;
        frame.detections.assign(count, shiftedTarget);
        presentCameraFrame(std::move(frame));
        refreshPower();
    };
    simulate(1);
    if (powerButton_->isEnabled()) return false;
    simulated.attach(setup);
    simulate(2);
    if (powerButton_->isEnabled()) return false;
    simulate(1);
    if (!powerButton_->isEnabled()) return false;
    struct Master {
        int fd=::posix_openpt(O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        ~Master() { if (fd>=0) ::close(fd); }
    } master;
    if (master.fd<0 || grantpt(master.fd)!=0 || unlockpt(master.fd)!=0) return false;
    const char* path=ptsname(master.fd);
    if (!path || !QString::fromLocal8Bit(path).startsWith("/dev/pts/")) return false;
    power_.reset(new Link(path, Ms(0)));
    auto& link=*power_;
    if (!link.start()) return false;
    const int registers[]={710,810,910,1010};
    const int reference[]={1236,1382,1105,1120};
    const auto start=Link::Clock::now();
    int count=0;
    QEventLoop loop;
    QTimer timer;
    bool ok=true;
    connect(&timer,&QTimer::timeout,&loop,[&] {
        const auto elapsed = Link::Clock::now() - start;
        if (link.groups() == 0 || elapsed < Ms(300))
            simulate(1);
        else
            simulate(elapsed < Ms(600) ? 0 : 2);
        uint8_t frame[8];
        ssize_t n=::read(master.fd,frame,sizeof(frame));
        if (n>0) {
            ok=count<4 && n==8 && frame[0]==1 && frame[1]==6 &&
                ((frame[2]<<8)|frame[3])==registers[count] &&
                ((frame[4]<<8)|frame[5])==reference[count] &&
                modbus::ModbusComm::crc16(frame,8)==0 && ::write(master.fd,frame,8)==8;
            if (ok) qInfo() << "[PTY] CH" << 7+count << "centivolts" << reference[count];
            ++count;
        }
        if (!ok || !link.active() || elapsed > Ms(800))
            loop.quit();
    });
    timer.start(35);
    loop.exec();
    timer.stop();
    if (!ok || !link.active() || link.groups()!=1 || count!=4 || link.state()!=Link::State::Confirmed)
        return false;
    if (!grab().save("qt_smoke_power.png")) return false;
    simulate(0);
    if (!link.active() || !ui->titleLabel->text().contains("保持第1组")) return false;
    qInfo() << "PASS: synthetic calibrated target to ResMLP to CH7-10, four echoes, dedup, hold on target loss (private PTY)";

    float boundaryVoltages[4]{};
    if (!computeVoltages(-300.f, -290.f, boundaryVoltages)) return false;
    const unsigned initialGroups = link.groups();
    constexpr unsigned motionGroups = 8;
    constexpr Ms wireDelay{21}; // Two 8-byte frames at 9600 8N1 plus turnaround silence.
    const auto motionStart = Link::Clock::now();
    auto nextFrame = motionStart;
    auto echoAt = Link::Clock::time_point{};
    auto lastGroupAt = Link::Clock::time_point{};
    std::array<uint8_t, 8> echo{};
    unsigned framesReceived = 0;
    unsigned confirmedGroups = 0;
    double boundaryIntervalMs = 0;
    double maxPeriodMs = 0;
    double totalPeriodMs = 0;
    QEventLoop motionLoop;
    QTimer motionTimer;
    motionTimer.setTimerType(Qt::PreciseTimer);
    connect(&motionTimer, &QTimer::timeout, &motionLoop, [&] {
        const auto now = Link::Clock::now();
        const auto elapsed = std::chrono::duration_cast<Ms>(now - motionStart);
        if (now >= nextFrame) {
            // The fixture uses 0.5 px/mm and the target moves along X at 60 mm/s.
            simulate(1, -10 + int(elapsed.count() * 3 / 100));
            nextFrame = now + Ms(33);
        }
        std::array<uint8_t, 8> request{};
        const ssize_t n = ::read(master.fd, request.data(), request.size());
        if (n > 0) {
            const auto channel = framesReceived % 4;
            ok = echoAt == Link::Clock::time_point{} && n == ssize_t(request.size()) &&
                 request[0] == 1 && request[1] == 6 &&
                 ((request[2] << 8) | request[3]) == registers[channel] &&
                 ((request[4] << 8) | request[5]) == link.batch()[channel] &&
                 modbus::ModbusComm::crc16(request.data(), request.size()) == 0;
            if (framesReceived < 4) {
                const auto boundary = std::lround(boundaryVoltages[channel] * modbus::VOLTAGE_SCALE);
                ok = ok && link.batch()[channel] == boundary;
            }
            echo = request;
            echoAt = now + wireDelay;
            ++framesReceived;
        }
        if (ok && echoAt != Link::Clock::time_point{} && now >= echoAt) {
            ok = ::write(master.fd, echo.data(), echo.size()) == ssize_t(echo.size());
            echoAt = {};
        }
        const unsigned motionGroupsConfirmed = link.groups() - initialGroups;
        if (motionGroupsConfirmed > confirmedGroups) {
            if (confirmedGroups > 0) {
                const double period = std::chrono::duration<double, std::milli>(now - lastGroupAt).count();
                // Group one holds the same boundary voltage until the target enters the area.
                if (confirmedGroups == 1) {
                    boundaryIntervalMs = period;
                } else {
                    totalPeriodMs += period;
                    maxPeriodMs = std::max(maxPeriodMs, period);
                }
            }
            lastGroupAt = now;
            confirmedGroups = motionGroupsConfirmed;
        }
        if (!ok || !link.active() || confirmedGroups == motionGroups || elapsed >= Ms(2000))
            motionLoop.quit();
    });
    motionTimer.start(5);
    motionLoop.exec();
    motionTimer.stop();
    simulate(0);
    if (!ok || !link.active() || confirmedGroups != motionGroups) {
        qWarning() << "FAIL: PTY motion" << "confirmed groups" << confirmedGroups
                   << "boundary transition ms" << boundaryIntervalMs << "max steady interval ms" << maxPeriodMs;
        return false;
    }
    qInfo() << "PASS: PTY motion 60 mm/s, confirmed groups" << confirmedGroups
            << "boundary transition ms" << boundaryIntervalMs
            << "mean steady group interval ms" << totalPeriodMs / (confirmedGroups - 2)
            << "max ms" << maxPeriodMs;
    qInfo() << "PASS: valid target resumed output without rearming";
    stopPower();
    return true;
}
