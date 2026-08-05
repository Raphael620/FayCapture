#!/usr/bin/env bash
set -euo pipefail

# Production-oriented launcher for NanoPi-M6/RK3588.  The capture process is
# deliberately separate from Basalt and RKNN so a slow algorithm consumer can
# be restarted without destroying the SDK session.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNTIME_DIR="${FAY_RUNTIME_DIR:-/tmp/fay-runtime}"
CONFIG="${FAY_CONFIG:-$ROOT_DIR/config/fays_vikit_rk3588.yaml}"
OUTPUT_ROOT="${FAY_OUTPUT_ROOT:-/home/pi/captures}"
MODE="${FAY_MODE:-mpp}"
DURATION="${FAY_DURATION:-0}"
MPP_QP="${FAY_MPP_QP:-10}"

# Validated on the NanoPi-M6: two big cores for capture/MPP, two big cores for
# Basalt, and little cores for the NPU application's CPU-side preprocessing.
CAPTURE_CPUS="${FAY_CAPTURE_CPUS:-4,5}"
VIO_CPUS="${FAY_VIO_CPUS:-6,7}"
HAND_CPUS="${FAY_HAND_CPUS:-0-3}"

PREVIEW_SHM="${FAY_PREVIEW_SHM:-/fay_capture_preview}"
VIO_SHM="${FAY_VIO_SHM:-/fay_capture_vio}"
PREVIEW_FPS="${FAY_PREVIEW_FPS:-10}"
VIO_ENABLED="${FAY_ENABLE_VIO:-1}"
HAND_ENABLED="${FAY_ENABLE_HAND:-1}"
PREVIEW_ENABLED="${FAY_ENABLE_PREVIEW:-0}"

DETECTOR="${FAY_HAND_DETECTOR:-$ROOT_DIR/models/hand_detector.rknn}"
LANDMARK="${FAY_HAND_LANDMARK:-$ROOT_DIR/models/hand_landmarks.rknn}"
HAND_CALIB="${FAY_HAND_CALIB:-$ROOT_DIR/config/fays_factory_calib_3500000262160090.yaml}"
VIO_CALIB="${FAY_VIO_CALIB:-$ROOT_DIR/config/fays_basalt_calib.json}"
VIO_CONFIG="${FAY_VIO_CONFIG:-$ROOT_DIR/config/basalt_realtime.json}"
PREVIEW_PORT="${FAY_PREVIEW_PORT:-8001}"

mkdir -p "$RUNTIME_DIR"
CAPTURE_LOG="$RUNTIME_DIR/capture.log"
VIO_LOG="$RUNTIME_DIR/vio.log"
HAND_LOG="$RUNTIME_DIR/hand.log"
PREVIEW_LOG="$RUNTIME_DIR/preview.log"
VIO_OUTPUT="$RUNTIME_DIR/vio.csv"
HAND_OUTPUT="$RUNTIME_DIR/hands.jsonl"
VIO_STATUS="$RUNTIME_DIR/vio-status.json"
HAND_STATUS="$RUNTIME_DIR/hand-status.json"

capture_pid=""
vio_pid=""
hand_pid=""
preview_pid=""
session_dir=""

stop_children() {
    set +e
    for pid in "$preview_pid" "$hand_pid" "$vio_pid" "$capture_pid"; do
        if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
            kill -TERM "$pid" 2>/dev/null
        fi
    done
    for pid in "$preview_pid" "$hand_pid" "$vio_pid" "$capture_pid"; do
        if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
    done
    if [[ -n "$session_dir" ]] && [[ -d "$session_dir" ]]; then
        [[ -s "$VIO_OUTPUT" ]] && cp "$VIO_OUTPUT" "$session_dir/vio.csv"
        [[ -s "$HAND_OUTPUT" ]] && cp "$HAND_OUTPUT" "$session_dir/hands.jsonl"
        {
            printf '{\n'
            printf '  "capture_cpus": "%s",\n' "$CAPTURE_CPUS"
            printf '  "vio_cpus": "%s",\n' "$VIO_CPUS"
            printf '  "hand_cpus": "%s",\n' "$HAND_CPUS"
            printf '  "vio_status": "%s",\n' "$VIO_STATUS"
            printf '  "hand_status": "%s"\n' "$HAND_STATUS"
            printf '}\n'
        } >"$session_dir/algorithm_runtime.json"
    fi
}
trap stop_children EXIT INT TERM

capture_args=(
    --config "$CONFIG" --mode "$MODE" --output "$OUTPUT_ROOT"
    --mpp-qp "$MPP_QP" --preview-shm "$PREVIEW_SHM" --preview-fps "$PREVIEW_FPS"
    --vio-shm "$VIO_SHM" --duration "$DURATION"
)
taskset -c "$CAPTURE_CPUS" stdbuf -oL -eL "$ROOT_DIR/build/fay_capture" \
    "${capture_args[@]}" >"$CAPTURE_LOG" 2>&1 &
capture_pid=$!

for _ in $(seq 1 100); do
    if [[ -f "$CAPTURE_LOG" ]]; then
        session_dir="$(sed -n 's/^Recording to: "\(.*\)"$/\1/p' "$CAPTURE_LOG" | tail -1)"
        [[ -n "$session_dir" ]] && break
    fi
    if ! kill -0 "$capture_pid" 2>/dev/null; then
        echo "fay_capture exited before publishing its session path" >&2
        tail -50 "$CAPTURE_LOG" >&2 || true
        exit 1
    fi
    sleep 0.1
done

if [[ "$VIO_ENABLED" == "1" ]]; then
    taskset -c "$VIO_CPUS" stdbuf -oL -eL "$ROOT_DIR/build/fay_vio_basalt" \
        --shm "$VIO_SHM" --calib "$VIO_CALIB" --config "$VIO_CONFIG" \
        --trajectory "$VIO_OUTPUT" --status "$VIO_STATUS" >"$VIO_LOG" 2>&1 &
    vio_pid=$!
fi

if [[ "$HAND_ENABLED" == "1" ]]; then
    taskset -c "$HAND_CPUS" stdbuf -oL -eL "$ROOT_DIR/build/fay_hand_tracker" \
        --shm "$PREVIEW_SHM" --detector "$DETECTOR" --landmark "$LANDMARK" \
        --calib "$HAND_CALIB" --output "$HAND_OUTPUT" --status "$HAND_STATUS" \
        --max-fps "${FAY_HAND_FPS:-12}" >"$HAND_LOG" 2>&1 &
    hand_pid=$!
fi

if [[ "$PREVIEW_ENABLED" == "1" ]]; then
    "$ROOT_DIR/build/fay_preview" --shm "$PREVIEW_SHM" --port "$PREVIEW_PORT" \
        --trajectory "$VIO_OUTPUT" --vio-status "$VIO_STATUS" >"$PREVIEW_LOG" 2>&1 &
    preview_pid=$!
fi

echo "Fay pipeline started: capture=$capture_pid vio=$vio_pid hand=$hand_pid preview=$preview_pid"
echo "Capture log: $CAPTURE_LOG"
if [[ -n "$session_dir" ]]; then echo "Session: $session_dir"; fi
wait "$capture_pid"
