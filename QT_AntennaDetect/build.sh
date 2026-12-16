#!/bin/bash
set -e

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_SOC="${1:-rk3568}"
if [[ "$TARGET_SOC" == "--help" || "$TARGET_SOC" == "-h" ]]; then
    printf 'Usage: bash build.sh [rk3568|rk3588]\n'
    exit 0
fi
source "$PROJECT_DIR/../platforms/common/select-toolchain.sh"
if [[ ! -x "$QMAKE" ]]; then
    printf 'Qt SDK qmake not found for %s: %s\n' "$TARGET_SOC" "$QMAKE" >&2
    exit 1
fi
"$QMAKE" -query QT_VERSION

BUILD_DIR="$PROJECT_DIR/build/$TARGET_SOC"
INSTALL_DIR="$PROJECT_DIR/install/$TARGET_SOC"
CAMERA_PROFILE="${CAMERA_PROFILE:-0}"
if [[ "$CAMERA_PROFILE" == 1 ]]; then
    BUILD_DIR="$BUILD_DIR-profile"
    INSTALL_DIR="$INSTALL_DIR-profile"
fi
mkdir -p "$BUILD_DIR" "$INSTALL_DIR/lib" "$INSTALL_DIR/model" "$INSTALL_DIR/yolov8_model"
cd "$BUILD_DIR"
"$QMAKE" "$PROJECT_DIR/QT_AntennaDetect_Step3.pro" "TARGET_SOC=$TARGET_SOC" "CAMERA_PROFILE=$CAMERA_PROFILE"
make -j"${JOBS:-4}"
test -x "$INSTALL_DIR/QT_AntennaDetect_Step3"

THIRD_PARTY="$PROJECT_DIR/../3rdparty"
MODEL_DIR="$PROJECT_DIR/../Antenna_Visioner/model/yolov8"
MODEL=best.rknn
if [[ "$TARGET_SOC" == rk3588 ]]; then
    MODEL=best_rk3588.rknn
    cp -a "$THIRD_PARTY/librga/lib/librga.so" "$INSTALL_DIR/lib/"
fi
cp -a "$THIRD_PARTY/rknpu2/lib/librknnrt.so" "$INSTALL_DIR/lib/"
cp -a "$THIRD_PARTY/libhikvision/lib/." "$INSTALL_DIR/lib/"
for name in core imgproc imgcodecs videoio calib3d features2d flann highgui; do
    cp -a "$THIRD_PARTY/opencv/lib/libopencv_${name}.so"* "$INSTALL_DIR/lib/"
done
cp "$MODEL_DIR/$MODEL" "$INSTALL_DIR/yolov8_model/best.rknn"
cp "$MODEL_DIR/antenna.txt" "$MODEL_DIR/antenna.jpg" "$INSTALL_DIR/yolov8_model/"
cp "$PROJECT_DIR/../ResMLP/model/ResMLP.weights" "$INSTALL_DIR/model/"
if [[ "$TARGET_SOC" == rk3588 ]]; then
    cp "$PROJECT_DIR/../ResMLP/model/ResMLP_1211.weights" "$INSTALL_DIR/model/"
fi
cp "$PROJECT_DIR/../platforms/$TARGET_SOC/qt-device.ini" "$INSTALL_DIR/qt-device.ini"
cp "$PROJECT_DIR/run.sh" "$INSTALL_DIR/run.sh"
chmod +x "$INSTALL_DIR/run.sh"
printf 'Installed %s into %s\n' "$TARGET_SOC" "$INSTALL_DIR"
