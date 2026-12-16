#!/bin/sh
set -eu

app_dir=$(cd "${1:?pass the RK3588 installation directory}" && pwd)
output=$(mktemp -d "${TMPDIR:-/tmp}/antenna-cpu-ab.XXXXXX")
cd "$app_dir"

if pidof QT_AntennaDetect_Step3 >/dev/null; then
    printf '%s\n' 'Stop the running Qt app before starting the benchmark.' >&2
    exit 2
fi

cores=$(awk '/^cpu[0-9]/ { count++ } END {print count}' /proc/stat)
printf 'logs=%s logical_cpus=%s\n' "$output" "$cores"

sample() {
    awk 'NR==1 { print $1 }' /proc/uptime
    awk '/^cpu / { for (column=2;column<=9;column++) total+=$column; print total, $5+$6 }' /proc/stat
    awk '{ sub(/^.*\) /, ""); print $12, $13 }' "/proc/$pid/stat"
}

pid=
trap '[ -z "$pid" ] || kill "$pid" 2>/dev/null || true' EXIT
trap 'exit 1' HUP INT TERM

for run in A1 B1 B2 A2; do
    case "$run" in A*) shared=0; expected=false ;; B*) shared=1; expected=true ;; esac
    ANTENNA_SHARED_DMA=$shared QT_QPA_PLATFORM=eglfs ./run.sh --benchmark-camera >"$output/$run.log" 2>&1 &
    pid=$!
    sleep 6
    if ! kill -0 "$pid" 2>/dev/null; then tail -35 "$output/$run.log"; exit 3; fi
    first=$(sample)
    sleep 25
    second=$(sample)
    wait "$pid" || { tail -35 "$output/$run.log"; exit 4; }
    pid=
    printf '%s\n%s\n' "$first" "$second" | tee "$output/$run.cpu" | awk -v cores="$cores" -v run="$run" '
        NR==1 { start=$1 } NR==2 { total=$1; idle=$2 } NR==3 { process=$1+$2 }
        NR==4 { duration=$1-start } NR==5 { all=$1-total; busy=all-($2-idle) }
        NR==6 { ticks=$1+$2-process }
        END {
            if (NR!=6 || all<=0 || duration<=0) exit 1
            printf "%s seconds=%.2f process_pct_one_core=%.2f process_pct_all_cores=%.2f system_pct=%.2f\n", run, duration, 100*cores*ticks/all, 100*ticks/all, 100*busy/all
        }'
    grep "CAMERA_BENCHMARK.*shared_dma $expected " "$output/$run.log"
    sleep 3
done
