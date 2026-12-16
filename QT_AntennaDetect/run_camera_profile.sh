#!/bin/bash
set -euo pipefail

board="${1:?usage: bash run_camera_profile.sh root@BOARD_IP}"
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ssh_options=(-o BatchMode=yes -o ConnectTimeout=5)
ssh "${ssh_options[@]}" "$board" '
    if pidof QT_AntennaDetect_Step3 >/dev/null; then
        echo "Close the active camera app before profiling." >&2
        exit 2
    fi
    test -x /root/AntennaDetect/run.sh
'

CAMERA_PROFILE=1 bash "$project_dir/build.sh" rk3588
stage="$(ssh "${ssh_options[@]}" "$board" 'mktemp -d /tmp/antenna-profile.XXXXXXXX')"
scp "${ssh_options[@]}" "$project_dir/install/rk3588-profile/QT_AntennaDetect_Step3" "$board:$stage/"
ssh "${ssh_options[@]}" "$board" sh -s -- "$stage" <<'BOARD_SCRIPT'
set -eu
if pidof QT_AntennaDetect_Step3 >/dev/null; then
    echo "Close the active camera app before profiling." >&2
    exit 2
fi
stage=$1
cd "$stage"
formal=/root/AntennaDetect
ln -s "$formal/lib" "$formal/model" "$formal/yolov8_model" .
cp "$formal/run.sh" "$formal/qt-device.ini" .
unset ANTENNA_SHARED_DMA
printf 'Profile log: %s/camera-profile.log\n' "$stage"
if ! QT_QPA_PLATFORM=eglfs ./run.sh --profile-camera >camera-profile.log 2>&1; then
    tail -60 camera-profile.log >&2
    exit 3
fi
grep -E 'CAMERA_(STAGE|CPU|BENCHMARK)' camera-profile.log
grep -q 'CAMERA_BENCHMARK.*shared_dma true ' camera-profile.log
grep -q '^CAMERA_STAGE sdk_callback_to_qt_paint ' camera-profile.log
BOARD_SCRIPT
