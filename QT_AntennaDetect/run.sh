#!/bin/bash
set -e
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="$APP_DIR/lib:$APP_DIR/lib/ThirdParty${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$APP_DIR"
app="$APP_DIR/QT_AntennaDetect_Step3"
unset ANTENNA_ELF2_USB3_SERIAL

for argument in "$@"; do
    case "$argument" in
        --smoke-static|--smoke-video|--smoke-calibration|--smoke-power) exec "$app" "$@" ;;
    esac
done

if ! grep -qsE '^usb3_exposure_us[[:space:]]*=[[:space:]]*[1-9][0-9]*(\.[0-9]+)?[[:space:]]*$' qt-device.ini ||
   [[ ! -r /sys/firmware/devicetree/base/model ]] ||
   [[ "$(tr -d '\000' </sys/firmware/devicetree/base/model)" != "ELF 2 Board" ]]; then
    exec "$app" "$@"
fi

usb_serial=
for usb in /sys/bus/usb/devices/*; do
    [[ -r "$usb/idVendor" && -r "$usb/idProduct" && -r "$usb/speed" && -s "$usb/serial" ]] || continue
    [[ "$(<"$usb/idVendor")" == 2bdf && "$(<"$usb/idProduct")" == 0001 && "$(<"$usb/speed")" == 5000 ]] || continue
    [[ "$(readlink -f "$usb")" == */fcd00000.usb/* ]] || continue
    usb_serial=$(<"$usb/serial")
    break
done

if [[ -z "$usb_serial" ]]; then
    exec "$app" "$@"
fi

if (( EUID != 0 )) || ! command -v flock >/dev/null || ! command -v devmem >/dev/null; then
    echo "ELF2 USB3 performance mode needs root, flock and devmem. Using the standard exposure." >&2
    exec "$app" "$@"
fi

exec {performance_lock}>/run/lock/antenna-elf2-usb3.lock
if ! flock -n "$performance_lock"; then
    echo "An AntennaDetect USB3 instance already holds the ELF2 performance settings." >&2
    exit 1
fi

dmc=/sys/class/devfreq/dmc
ddr_target=1560000000
qos_register=0xfdf3a608
old_min=$(<"$dmc/min_freq")
old_qos=$(devmem "$qos_register" 32)
if [[ "$(devmem 0xfdf3a60c 32)" != 0x00000003 || ! "$old_qos" =~ ^0x[[:xdigit:]]{8}$ ]] ||
   ! grep -qw "$ddr_target" "$dmc/available_frequencies" ||
   (( $(<"$dmc/max_freq") < ddr_target )); then
    echo "ELF2 USB3 performance settings are unavailable. Using the standard exposure." >&2
    exec "$app" "$@" {performance_lock}>&-
fi

printf -v target_qos '0x%08x' "$(((old_qos & ~0x707) | 0x505))"
ddr_changed=0
qos_changed=0
child=

restore_performance() {
    local status=$?
    if (( qos_changed )) &&
       { ! devmem "$qos_register" 32 "$old_qos" || [[ "$(devmem "$qos_register" 32)" != "$old_qos" ]]; }; then
        echo "Failed to restore ELF2 PHP QoS priority." >&2
        status=1
    fi
    if (( ddr_changed )) &&
       { ! printf '%s\n' "$old_min" > "$dmc/min_freq" || [[ "$(<"$dmc/min_freq")" != "$old_min" ]]; }; then
        echo "Failed to restore ELF2 DDR minimum frequency." >&2
        status=1
    fi
    exit "$status"
}

stop_app() {
    if [[ -n "$child" ]]; then
        kill -TERM "$child" 2>/dev/null || :
        wait "$child" || :
    fi
    exit "$1"
}

trap restore_performance EXIT
trap 'stop_app 129' HUP
trap 'stop_app 130' INT
trap 'stop_app 143' TERM

if (( old_min < ddr_target )); then
    ddr_changed=1
    printf '%s\n' "$ddr_target" > "$dmc/min_freq"
fi
if (( $(<"$dmc/cur_freq") < ddr_target )); then
    echo "Failed to reach the ELF2 DDR frequency required for the USB3 performance mode." >&2
    exit 1
fi
if (( old_qos != target_qos )); then
    qos_changed=1
    devmem "$qos_register" 32 "$target_qos"
    if [[ "$(devmem "$qos_register" 32)" != "$target_qos" ]]; then
        echo "Failed to set the ELF2 PHP QoS priority." >&2
        exit 1
    fi
fi

export ANTENNA_ELF2_USB3_SERIAL="$usb_serial"
"$app" "$@" {performance_lock}>&- &
child=$!
wait "$child"
