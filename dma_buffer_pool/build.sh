#!/bin/bash
set -e

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_SOC="${1:-rk3568}"

if [[ "$TARGET_SOC" == "--help" || "$TARGET_SOC" == "-h" ]]; then
    printf 'Usage: bash build.sh [rk3568|rk3588]\n'
    exit 0
fi

source "$PROJECT_DIR/../platforms/common/select-toolchain.sh"

BUILD_DIR="$PROJECT_DIR/build/$TARGET_SOC"
INSTALL_DIR="$PROJECT_DIR/install/$TARGET_SOC"

mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

cmake "$PROJECT_DIR" \
    -DCMAKE_TOOLCHAIN_FILE="$PLATFORMS_DIR/common/toolchain.cmake" \
    -DCMAKE_BUILD_TYPE=Release \
    -DTARGET_SOC="$TARGET_SOC" \
    -DCMAKE_INSTALL_PREFIX="$INSTALL_DIR"
cmake --build . -- -j"${JOBS:-4}"
cmake --build . --target install

printf 'DMA %s artifacts: %s\n' "$TARGET_SOC" "$INSTALL_DIR"
