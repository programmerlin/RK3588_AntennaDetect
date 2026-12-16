#include "../include/widget.h"
#include <QApplication>
#include <QFileInfo>
#include <QSettings>
#include <QDebug>
#include <QStringList>
#include <cstdlib>

int main(int argc, char *argv[])
{
    if (qgetenv("QT_QPA_PLATFORM").isEmpty()) {
        const QString config = QFileInfo(QString::fromLocal8Bit(argv[0])).absolutePath() + "/qt-device.ini";
        QSettings settings(config, QSettings::IniFormat);
#if defined(TARGET_SOC_RK3588)
        const QString defaultPlatform = "eglfs";
#else
        const QString defaultPlatform = "linuxfb";
#endif
        qputenv("QT_QPA_PLATFORM", settings.value("display/platform", defaultPlatform).toString().toUtf8());
    }
    QApplication a(argc, argv);
    Widget w;
    const QString platform = QApplication::platformName();
    if (platform == "eglfs" || platform == "linuxfb")
        w.showFullScreen();
    else
        w.show();

    const QStringList args = a.arguments();
    if (args.contains("--smoke-power")) {
        QTimer::singleShot(100, &w, [&]() {
            a.exit(w.runPowerSmoke() ? EXIT_SUCCESS : EXIT_FAILURE);
        });
    } else if (args.contains("--smoke-calibration")) {
        QTimer::singleShot(100, &w, [&]() {
            a.exit(w.runCalibrationSmoke() ? EXIT_SUCCESS : EXIT_FAILURE);
        });
    } else if (args.contains("--benchmark-camera")
#if defined(ANTENNA_CAMERA_PROFILE)
        || args.contains("--profile-camera")
#endif
    ) {
        const bool profile = args.contains("--profile-camera");
        QTimer::singleShot(100, &w, [&]() {
            a.exit(w.runCameraBenchmark(profile) ? EXIT_SUCCESS : EXIT_FAILURE);
        });
    } else if (args.contains("--smoke-static") || args.contains("--smoke-camera") || args.contains("--smoke-video")) {
        const bool cameraMode = args.contains("--smoke-camera");
        const bool videoMode = args.contains("--smoke-video");
        QTimer::singleShot(100, &w, [&]() {
            const QString capture = cameraMode ? "qt_smoke_camera.png" : "qt_smoke_static.png";
            const bool ok = videoMode ? w.runVideoSmoke() : w.runSmoke(cameraMode, capture);
            qInfo() << (ok ? "PASS: Qt application smoke" : "FAIL: Qt application smoke");
            a.exit(ok ? EXIT_SUCCESS : EXIT_FAILURE);
        });
    }

    return a.exec();
}
