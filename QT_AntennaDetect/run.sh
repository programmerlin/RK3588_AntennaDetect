#!/bin/bash
set -e
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="$APP_DIR/lib:$APP_DIR/lib/ThirdParty${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$APP_DIR"
exec "$APP_DIR/QT_AntennaDetect_Step3" "$@"
