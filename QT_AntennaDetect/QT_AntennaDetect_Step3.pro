QT += core gui widgets
TEMPLATE = app
TARGET = QT_AntennaDetect_Step3

isEmpty(TARGET_SOC): TARGET_SOC = rk3568
!equals(TARGET_SOC, rk3568):!equals(TARGET_SOC, rk3588): error("Unsupported TARGET_SOC: $$TARGET_SOC")
DEFINES += ZERO_COPY QT_DEPRECATED_WARNINGS
CONFIG += c++14 release
QMAKE_CFLAGS += -std=gnu99

OBJECTS_DIR = $$OUT_PWD/obj
MOC_DIR = $$OUT_PWD/moc
RCC_DIR = $$OUT_PWD/rcc
UI_DIR = $$OUT_PWD/ui
DESTDIR = $$PWD/install/$$TARGET_SOC
equals(CAMERA_PROFILE, 1) {
    DEFINES += ANTENNA_CAMERA_PROFILE
    DESTDIR = $$PWD/install/$${TARGET_SOC}-profile
}

THIRD_PARTY = $$PWD/../3rdparty
equals(TARGET_SOC, rk3588) {
    DEFINES += LIBRGA_IM2D_HANDLE TARGET_SOC_RK3588 RKNN_INPUT_DMA32
    RGA_LIB = $$THIRD_PARTY/librga/lib/librga.so
} else {
    DEFINES += TARGET_SOC_RK3568
    RGA_LIB = $$THIRD_PARTY/librga/lib/librga.a
}

INCLUDEPATH += $$PWD/include \
               $$PWD/../Antenna_Visioner/include \
               $$PWD/../USB_HikCamera/include \
               $$PWD/../dma_buffer_pool/include \
               $$PWD/../ResMLP/include \
               $$PWD/../Serial_Modbus/include \
               $$THIRD_PARTY/opencv/include \
               $$THIRD_PARTY/utils \
               $$THIRD_PARTY/allocator/include \
               $$THIRD_PARTY/libhikvision/include \
               $$THIRD_PARTY/librga/include \
               $$THIRD_PARTY/rknpu2/include \
               $$THIRD_PARTY/jpeg_turbo/include \
               $$THIRD_PARTY/stb_image \
               $$THIRD_PARTY/libdrm/include \
               $$THIRD_PARTY/libdrm/include/libdrm

SOURCES += src/main.cpp \
           src/plane_calibration.cpp \
           src/calibration_page.cpp \
           src/calibration_smoke.cpp \
           src/widget.cpp \
           src/power_output.cpp \
           ../Antenna_Visioner/src/Antenna_visioner.cpp \
           ../Antenna_Visioner/src/postprocess.cc \
           ../Antenna_Visioner/src/yolov8_zero_copy.cc \
           ../USB_HikCamera/src/HikCamera.cpp \
           ../dma_buffer_pool/src/dma_buffer_pool.cpp \
           ../3rdparty/utils/file_utils.c \
           ../3rdparty/utils/image_utils.c \
           ../3rdparty/allocator/dma_alloc.cpp \
           ../ResMLP/src/ResMLP.cpp \
           ../Serial_Modbus/src/PowerLink.cpp \
           ../Serial_Modbus/src/ModbusComm.cpp
HEADERS += include/widget.h include/plane_calibration.h include/calibration_page.h
FORMS += ui/widget.ui

LIBS += $$THIRD_PARTY/rknpu2/lib/librknnrt.so \
        $$THIRD_PARTY/opencv/lib/libopencv_calib3d.so \
        $$THIRD_PARTY/libhikvision/lib/libMvCameraControl.so \
        $$THIRD_PARTY/opencv/lib/libopencv_videoio.so \
        $$THIRD_PARTY/opencv/lib/libopencv_imgcodecs.so \
        $$THIRD_PARTY/opencv/lib/libopencv_imgproc.so \
        $$THIRD_PARTY/opencv/lib/libopencv_core.so \
        $$RGA_LIB $$THIRD_PARTY/jpeg_turbo/lib/libturbojpeg.a \
        -lpthread -ldl -lm
QMAKE_LFLAGS += -Wl,-rpath-link,$$THIRD_PARTY/libhikvision/lib \
                -Wl,-rpath-link,$$THIRD_PARTY/libhikvision/lib/ThirdParty \
                -Wl,-rpath-link,$$THIRD_PARTY/opencv/lib
