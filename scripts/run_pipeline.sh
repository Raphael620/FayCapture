#!/usr/bin/env bash
set -euo pipefail

# Production launcher for RK3588/aarch64 and Ubuntu x86_64. Capture remains
# isolated from Basalt, Hand and HTTP preview so consumers cannot block the SDK.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNTIME_DIR="${FAY_RUNTIME_DIR:-/tmp/fay-runtime}"
ARCH="$(uname -m)"
case "$ARCH" in
    aarch64|arm64)
        PLATFORM="rk3588"
        DEFAULT_PIPELINE_CONFIG="$ROOT_DIR/config/pipeline_rk3588.conf"
        DEFAULT_CAPTURE_CPUS="4,5"
        DEFAULT_VIO_CPUS="6,7"
        DEFAULT_HAND_CPUS="0-3"
        DEFAULT_PREVIEW_CPUS="0-3"
        DEFAULT_UI_MODE="portrait"
        ;;
    x86_64|amd64)
        PLATFORM="x86_64"
        DEFAULT_PIPELINE_CONFIG="$ROOT_DIR/config/pipeline_x86_64.conf"
        LAST_CPU="$(( $(nproc) - 1 ))"
        DEFAULT_CAPTURE_CPUS="0-$LAST_CPU"
        DEFAULT_VIO_CPUS="0-$LAST_CPU"
        DEFAULT_HAND_CPUS="0-$LAST_CPU"
        DEFAULT_PREVIEW_CPUS="0-$LAST_CPU"
        DEFAULT_UI_MODE="landscape"
        ;;
    *) echo "Unsupported architecture: $ARCH" >&2; exit 2 ;;
esac
PIPELINE_CONFIG="${FAY_PIPELINE_CONFIG:-$DEFAULT_PIPELINE_CONFIG}"
if [[ -x "$ROOT_DIR/bin/fay_capture" ]]; then BIN_DIR="$ROOT_DIR/bin"; else BIN_DIR="$ROOT_DIR/build"; fi

arguments=("$@")
for ((argument_index = 0; argument_index < ${#arguments[@]}; ++argument_index)); do
    if [[ "${arguments[$argument_index]}" == "--pipeline-config" ]]; then
        if (( argument_index + 1 >= ${#arguments[@]} )); then
            echo "--pipeline-config requires a path" >&2
            exit 2
        fi
        PIPELINE_CONFIG="${arguments[$((argument_index + 1))]}"
    fi
done

config_value() {
    local key="$1"
    local fallback="$2"
    local value=""
    if [[ -f "$PIPELINE_CONFIG" ]]; then
        value="$(awk -F= -v wanted="$key" '
            /^[[:space:]]*(#|$)/ { next }
            {
                name=$1
                gsub(/^[[:space:]]+|[[:space:]]+$/, "", name)
                if (name == wanted) {
                    result=substr($0, index($0, "=") + 1)
                    gsub(/^[[:space:]]+|[[:space:]]+$/, "", result)
                    print result
                }
            }
        ' "$PIPELINE_CONFIG" | tail -n 1)"
    fi
    printf '%s' "${value:-$fallback}"
}

normalize_bool() {
    case "${1,,}" in
        1|true|on|yes|enabled) printf '1' ;;
        0|false|off|no|disabled) printf '0' ;;
        *) echo "invalid boolean value: $1" >&2; return 2 ;;
    esac
}

CONFIG_FROM_FILE="$(config_value CAMERA_CONFIG config/fays_vikit_rk3588.yaml)"
if [[ "$CONFIG_FROM_FILE" != /* ]]; then CONFIG_FROM_FILE="$ROOT_DIR/$CONFIG_FROM_FILE"; fi
CONFIG="${FAY_CONFIG:-$CONFIG_FROM_FILE}"
CONFIG_OUTPUT_ROOT="$(config_value OUTPUT_ROOT "")"
FALLBACK_OUTPUT_ROOT="$(config_value FALLBACK_OUTPUT_ROOT "$HOME/captures")"
FALLBACK_OUTPUT_ROOT="${FALLBACK_OUTPUT_ROOT//\$HOME/$HOME}"

find_sd_output_root() {
    command -v findmnt >/dev/null 2>&1 || return 1
    while read -r source target; do
        [[ "$source" =~ ^/dev/mmcblk0p[0-9]+$ ]] || continue
        [[ "$target" != "/" && "$target" != /boot && "$target" != /boot/* ]] || continue
        [[ -d "$target" && -w "$target" ]] || continue
        local candidate="$target/FayCapture/captures"
        if mkdir -p "$candidate" 2>/dev/null && [[ -w "$candidate" ]]; then
            printf '%s' "$candidate"
            return 0
        fi
    done < <(findmnt -rn -o SOURCE,TARGET 2>/dev/null)
    return 1
}

if [[ -n "${FAY_OUTPUT_ROOT:-}" ]]; then
    OUTPUT_ROOT="$FAY_OUTPUT_ROOT"
    OUTPUT_ROOT_SOURCE="environment"
elif [[ -n "$CONFIG_OUTPUT_ROOT" ]]; then
    OUTPUT_ROOT="$CONFIG_OUTPUT_ROOT"
    OUTPUT_ROOT_SOURCE="configuration"
elif [[ "$PLATFORM" == "rk3588" ]] && OUTPUT_ROOT="$(find_sd_output_root || true)" && [[ -n "$OUTPUT_ROOT" ]]; then
    OUTPUT_ROOT_SOURCE="sd-card"
else
    OUTPUT_ROOT="$FALLBACK_OUTPUT_ROOT"
    OUTPUT_ROOT_SOURCE="fallback"
fi
MODE="${FAY_MODE:-$(config_value MODE preview)}"
DURATION="${FAY_DURATION:-0}"
VIDEO_FPS="${FAY_VIDEO_FPS:-$(config_value VIDEO_FPS 25)}"
H265_BACKEND="${FAY_H265_BACKEND:-$(config_value H265_BACKEND auto)}"
H265_QUALITY="${FAY_H265_QUALITY:-${FAY_MPP_QP:-$(config_value H265_QUALITY 18)}}"
RECORD_MODE="${FAY_RECORD_MODE:-$(config_value RECORD_MODE h265)}"

# Validated on the NanoPi-M6: two big cores for capture/MPP, two big cores for
# Basalt, and little cores for the NPU application's CPU-side preprocessing.
CAPTURE_CPUS="${FAY_CAPTURE_CPUS:-$DEFAULT_CAPTURE_CPUS}"
VIO_CPUS="${FAY_VIO_CPUS:-$DEFAULT_VIO_CPUS}"
HAND_CPUS="${FAY_HAND_CPUS:-$DEFAULT_HAND_CPUS}"
PREVIEW_CPUS="${FAY_PREVIEW_CPUS:-$DEFAULT_PREVIEW_CPUS}"
PREVIEW_NICE="${FAY_PREVIEW_NICE:-10}"

PREVIEW_SHM="${FAY_PREVIEW_SHM:-/fay_capture_preview}"
VIO_SHM="${FAY_VIO_SHM:-/fay_capture_vio}"
PREVIEW_FPS="${FAY_PREVIEW_FPS:-25}"
SPATIAL_ENABLED="$(normalize_bool "${FAY_ENABLE_SPATIAL:-$(config_value SPATIAL_ENABLED 1)}")"
VIO_ENABLED="$(normalize_bool "${FAY_ENABLE_VIO:-$(config_value VIO_ENABLED 1)}")"
HAND_ENABLED="$(normalize_bool "${FAY_ENABLE_HAND:-$(config_value HAND_ENABLED 1)}")"
PREVIEW_ENABLED="$(normalize_bool "${FAY_ENABLE_PREVIEW:-$(config_value PREVIEW_ENABLED 1)}")"
UI_MODE="${FAY_UI_MODE:-$(config_value UI_MODE "$DEFAULT_UI_MODE")}"
case "$UI_MODE" in
    portrait|landscape) ;;
    *) echo "invalid UI_MODE: $UI_MODE (expected portrait or landscape)" >&2; exit 2 ;;
esac

GPIO_ENABLED="$(normalize_bool "${FAY_ENABLE_GPIO:-$(config_value GPIO_ENABLED 0)}")"
GPIO_BUTTON_ENABLED="$(normalize_bool "${FAY_GPIO_BUTTON_ENABLED:-$(config_value GPIO_BUTTON_ENABLED 0)}")"
BUTTON_GPIO_LINE="${FAY_BUTTON_GPIO_LINE:-$(config_value BUTTON_GPIO_LINE PIN_07,PIN_7)}"
BUTTON_GPIO_CHIP="${FAY_BUTTON_GPIO_CHIP:-$(config_value BUTTON_GPIO_CHIP gpiochip4)}"
BUTTON_GPIO_OFFSET="${FAY_BUTTON_GPIO_OFFSET:-$(config_value BUTTON_GPIO_OFFSET 8)}"
BUTTON_ACTIVE_LOW="$(normalize_bool "${FAY_BUTTON_ACTIVE_LOW:-$(config_value BUTTON_ACTIVE_LOW 1)}")"
BUTTON_DEBOUNCE_MS="${FAY_BUTTON_DEBOUNCE_MS:-$(config_value BUTTON_DEBOUNCE_MS 60)}"
MODULE_LED_GPIO_ENABLED="$(normalize_bool "${FAY_MODULE_LED_GPIO_ENABLED:-$(config_value MODULE_LED_GPIO_ENABLED 0)}")"
MODULE_LED_GPIO_LINE="${FAY_MODULE_LED_GPIO_LINE:-$(config_value MODULE_LED_GPIO_LINE PIN_11)}"
MODULE_LED_GPIO_CHIP="${FAY_MODULE_LED_GPIO_CHIP:-$(config_value MODULE_LED_GPIO_CHIP gpiochip4)}"
MODULE_LED_GPIO_OFFSET="${FAY_MODULE_LED_GPIO_OFFSET:-$(config_value MODULE_LED_GPIO_OFFSET 9)}"
MODULE_LED_ACTIVE_LOW="$(normalize_bool "${FAY_MODULE_LED_ACTIVE_LOW:-$(config_value MODULE_LED_ACTIVE_LOW 0)}")"
BOARD_LED_ENABLED="$(normalize_bool "${FAY_BOARD_LED_ENABLED:-$(config_value BOARD_LED_ENABLED 1)}")"
BOARD_LED_GPIO_LINE="${FAY_BOARD_LED_GPIO_LINE:-$(config_value BOARD_LED_GPIO_LINE GPIO1_A6_LED1,GPIO1_A6,LED1)}"
BOARD_LED_GPIO_CHIP="${FAY_BOARD_LED_GPIO_CHIP:-$(config_value BOARD_LED_GPIO_CHIP gpiochip1)}"
BOARD_LED_GPIO_OFFSET="${FAY_BOARD_LED_GPIO_OFFSET:-$(config_value BOARD_LED_GPIO_OFFSET 6)}"
BOARD_LED_ACTIVE_LOW="$(normalize_bool "${FAY_BOARD_LED_ACTIVE_LOW:-$(config_value BOARD_LED_ACTIVE_LOW 1)}")"
BOARD_LED_SYSFS="${FAY_BOARD_LED_SYSFS:-$(config_value BOARD_LED_SYSFS /sys/class/leds/user_led,/sys/class/leds/led1)}"

RKNN_DETECTOR="$ROOT_DIR/models/rknn/hand_detector.rknn"
RKNN_LANDMARK="$ROOT_DIR/models/rknn/hand_landmarks.rknn"
ONNX_ROOT="${FAY_ONNX_MODEL_DIR:-$ROOT_DIR/models/onnx/mediapipe_hand-onnx-float}"
ONNX_DETECTOR="$ONNX_ROOT/hand_detector_op11.onnx"
ONNX_LANDMARK="$ONNX_ROOT/hand_landmark_detector_op11.onnx"
ONNX_ANCHORS="$ONNX_ROOT/anchors_palm.npy"
if [[ -n "${FAY_HAND_DETECTOR:-}" ]]; then
  DETECTOR="$FAY_HAND_DETECTOR"
  LANDMARK="${FAY_HAND_LANDMARK:?FAY_HAND_LANDMARK is required with FAY_HAND_DETECTOR}"
elif [[ -x "$BIN_DIR/fay_rknn_inspect" && -s "$RKNN_DETECTOR" && -s "$RKNN_LANDMARK" ]]; then
  DETECTOR="$RKNN_DETECTOR"
  LANDMARK="$RKNN_LANDMARK"
else
  DETECTOR="$ONNX_DETECTOR"
  LANDMARK="$ONNX_LANDMARK"
fi
ANCHORS="${FAY_HAND_ANCHORS:-$ONNX_ANCHORS}"
HAND_CALIB="${FAY_HAND_CALIB:-$ROOT_DIR/config/fays_factory_calib_3500000262160090.yaml}"
VIO_CALIB="${FAY_VIO_CALIB:-$ROOT_DIR/config/fays_basalt_calib.json}"
VIO_CONFIG="${FAY_VIO_CONFIG:-$ROOT_DIR/config/basalt_realtime.json}"
PREVIEW_PORT="${FAY_PREVIEW_PORT:-8001}"
CONTROL_SOCKET="${FAY_CONTROL_SOCKET:-/tmp/fay_capture_control.sock}"
ALGORITHM_SOCKET="${FAY_ALGORITHM_CONTROL_SOCKET:-/tmp/fay_algorithm_control.sock}"

show_usage() {
    cat <<EOF
Usage: $0 [options]
  --pipeline-config PATH  Pipeline configuration file
  --spatial BOOL          Initial aggregate VIO + Hand switch
  --vio BOOL              Allow Basalt VIO when spatial is enabled
  --hand BOOL             Allow Hand tracker when spatial is enabled
  --preview BOOL          Enable the HTTP preview service
  --mode MODE             initial capture mode: preview, h265, raw, or ffv1
  --record-mode MODE      browser Start recording default (h265, ffv1, or raw)
  --video-fps FPS         encoded video frame rate
  --h265-backend NAME     auto, mpp, or ffmpeg
  --h265-quality VALUE    MPP QP / libx265 CRF (0-51)
  --duration SEC          stop automatically after SEC seconds (0 means until stopped)
  --output PATH           Recording root
  --ui-mode MODE          Preview layout: portrait or landscape
  --enable-spatial / --disable-spatial
  --enable-vio / --disable-vio
  --enable-hand / --disable-hand
EOF
}

while (( $# > 0 )); do
    case "$1" in
        --pipeline-config) shift 2 ;;
        --spatial) SPATIAL_ENABLED="$(normalize_bool "$2")"; shift 2 ;;
        --vio) VIO_ENABLED="$(normalize_bool "$2")"; shift 2 ;;
        --hand) HAND_ENABLED="$(normalize_bool "$2")"; shift 2 ;;
        --preview) PREVIEW_ENABLED="$(normalize_bool "$2")"; shift 2 ;;
        --mode) MODE="$2"; shift 2 ;;
        --record-mode) RECORD_MODE="$2"; shift 2 ;;
        --video-fps) VIDEO_FPS="$2"; shift 2 ;;
        --h265-backend) H265_BACKEND="$2"; shift 2 ;;
        --h265-quality) H265_QUALITY="$2"; shift 2 ;;
        --duration) DURATION="$2"; shift 2 ;;
        --output) OUTPUT_ROOT="$2"; OUTPUT_ROOT_SOURCE="command-line"; shift 2 ;;
        --ui-mode) UI_MODE="$2"; shift 2 ;;
        --enable-spatial) SPATIAL_ENABLED=1; shift ;;
        --disable-spatial) SPATIAL_ENABLED=0; shift ;;
        --enable-vio) VIO_ENABLED=1; shift ;;
        --disable-vio) VIO_ENABLED=0; shift ;;
        --enable-hand) HAND_ENABLED=1; shift ;;
        --disable-hand) HAND_ENABLED=0; shift ;;
        -h|--help) show_usage; exit 0 ;;
        *) echo "unknown launcher argument: $1" >&2; show_usage >&2; exit 2 ;;
    esac
done

case "$UI_MODE" in
    portrait|landscape) ;;
    *) echo "invalid --ui-mode: $UI_MODE" >&2; exit 2 ;;
esac

mkdir -p "$RUNTIME_DIR"
exec 9>"$RUNTIME_DIR/pipeline.lock"
if ! flock -n 9; then
    echo "FayCapture is already running; refusing a duplicate launch." >&2
    exit 0
fi
PID_FILE="$RUNTIME_DIR/pipeline.pid"
printf '%s\n' "$$" >"$PID_FILE"
CAPTURE_LOG="$RUNTIME_DIR/capture.log"
VIO_LOG="$RUNTIME_DIR/vio.log"
HAND_LOG="$RUNTIME_DIR/hand.log"
PREVIEW_LOG="$RUNTIME_DIR/preview.log"
HARDWARE_LOG="$RUNTIME_DIR/hardware.log"
SUPERVISOR_LOG="$RUNTIME_DIR/algorithm-supervisor.log"
VIO_OUTPUT="$RUNTIME_DIR/vio.csv"
HAND_OUTPUT="$RUNTIME_DIR/hands.jsonl"
VIO_STATUS="$RUNTIME_DIR/vio-status.json"
HAND_STATUS="$RUNTIME_DIR/hand-status.json"
SPATIAL_STATUS="$RUNTIME_DIR/spatial-status.json"

# A launcher run is one acquisition timeline. Dynamic algorithm restarts append
# to these files, but stale data from an older capture must never leak in.
rm -f "$VIO_OUTPUT" "$HAND_OUTPUT" "$VIO_STATUS" "$HAND_STATUS" "$SPATIAL_STATUS"
rm -f "$CONTROL_SOCKET" "$ALGORITHM_SOCKET"

# Device node numbers are not stable across RK3588 boots. Build a per-launch
# copy so the shipped reference configuration remains immutable.
if [[ "${FAY_AUTO_DETECT_CAMERA:-1}" == "1" ]]; then
    RUNTIME_CAMERA_CONFIG="$RUNTIME_DIR/capture_config.yaml"
    if "$ROOT_DIR/scripts/prepare_camera_config.sh" "$CONFIG" "$RUNTIME_CAMERA_CONFIG"; then
        CONFIG="$RUNTIME_CAMERA_CONFIG"
    fi
fi

capture_pid=""
preview_pid=""
supervisor_pid=""
hardware_pid=""
session_dir=""
capture_rc=""
preview_rc=""
supervisor_rc=""
cleanup_done=0
algorithm_failure=0

child_alive() {
    local pid="$1"
    [[ -n "$pid" ]] || return 1
    [[ -r "/proc/$pid/stat" ]] || return 1
    local state
    state="$(awk '{print $3}' "/proc/$pid/stat" 2>/dev/null || true)"
    [[ "$state" != "Z" ]]
}

reap_child() {
    local name="$1"
    local pid="$2"
    local variable="$3"
    local mark_failure="${4:-1}"
    local rc
    wait "$pid" 2>/dev/null || rc=$?
    rc="${rc:-0}"
    printf '%s pid=%s exited rc=%s\n' "$name" "$pid" "$rc" >&2
    printf -v "$variable" '%s' "$rc"
    if [[ "$mark_failure" == "1" && "$rc" != "0" ]]; then algorithm_failure=1; fi
}

wait_child_with_timeout() {
    local name="$1"
    local pid="$2"
    local timeout_seconds="$3"
    local deadline=$((SECONDS + timeout_seconds))
    local forced=0
    if ! child_alive "$pid"; then
        reap_child "$name" "$pid" "${name}_rc" 0
        return
    fi
    kill -TERM "$pid" 2>/dev/null || true
    while child_alive "$pid" && (( SECONDS < deadline )); do
        sleep 0.1
    done
    if child_alive "$pid"; then
        forced=1
        printf '%s pid=%s did not exit within %ss; sending SIGKILL\n' \
            "$name" "$pid" "$timeout_seconds" >&2
        kill -KILL "$pid" 2>/dev/null || true
        while child_alive "$pid"; do sleep 0.05; done
    fi
    reap_child "$name" "$pid" "${name}_rc" "$forced"
}

copy_if_present() {
    local source="$1"
    local destination="$2"
    if [[ -s "$source" ]]; then
        cp "$source" "$destination"
    fi
}

stop_children() {
    if (( cleanup_done )); then return; fi
    cleanup_done=1
    set +e
    # Capture owns the SDK and storage.  It should already have stopped when
    # this trap runs; give it a bounded fallback for Ctrl+C or launcher errors.
    if child_alive "$capture_pid"; then
        wait_child_with_timeout capture "$capture_pid" 8
    elif [[ -n "$capture_pid" && -z "$capture_rc" ]]; then
        reap_child capture "$capture_pid" capture_rc
    fi
    if [[ -n "$capture_rc" && "$capture_rc" != "0" ]]; then algorithm_failure=1; fi
    if [[ -n "$preview_pid" ]]; then wait_child_with_timeout preview "$preview_pid" 3; fi
    if [[ -n "$hardware_pid" ]]; then wait_child_with_timeout hardware "$hardware_pid" 3; fi
    if [[ -n "$supervisor_pid" ]]; then
        wait_child_with_timeout supervisor "$supervisor_pid" 6
    fi
    if [[ -n "$session_dir" ]] && [[ -d "$session_dir" ]]; then
        copy_if_present "$VIO_OUTPUT" "$session_dir/vio.csv"
        copy_if_present "$HAND_OUTPUT" "$session_dir/hands.jsonl"
        copy_if_present "$VIO_STATUS" "$session_dir/vio_status.json"
        copy_if_present "$HAND_STATUS" "$session_dir/hand_status.json"
        copy_if_present "$SPATIAL_STATUS" "$session_dir/spatial_status.json"
        {
            printf '{\n'
            printf '  "completion": "%s",\n' "$([[ "$algorithm_failure" == "0" ]] && echo complete || echo partial)"
            printf '  "capture_exit_code": %s,\n' "${capture_rc:-null}"
            printf '  "capture_cpus": "%s",\n' "$CAPTURE_CPUS"
            printf '  "vio_cpus": "%s",\n' "$VIO_CPUS"
            printf '  "hand_cpus": "%s",\n' "$HAND_CPUS"
            printf '  "preview_cpus": "%s",\n' "$PREVIEW_CPUS"
            printf '  "preview_nice": %s,\n' "$PREVIEW_NICE"
            printf '  "spatial_enabled_at_start": %s,\n' "$([[ "$SPATIAL_ENABLED" == "1" ]] && echo true || echo false)"
            printf '  "vio_configured": %s,\n' "$([[ "$VIO_ENABLED" == "1" ]] && echo true || echo false)"
            printf '  "hand_configured": %s,\n' "$([[ "$HAND_ENABLED" == "1" ]] && echo true || echo false)"
            printf '  "algorithm_supervisor_exit_code": %s,\n' "${supervisor_rc:-null}"
            printf '  "preview_exit_code": %s\n' "${preview_rc:-null}"
            printf '}\n'
        } >"$session_dir/algorithm_runtime.json"
    fi
    if [[ -f "$PID_FILE" ]] && [[ "$(cat "$PID_FILE" 2>/dev/null)" == "$$" ]]; then
        rm -f "$PID_FILE"
    fi
}
trap stop_children EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

capture_args=(
    --config "$CONFIG" --mode "$MODE" --output "$OUTPUT_ROOT"
    --record-mode "$RECORD_MODE" --video-fps "$VIDEO_FPS"
    --h265-backend "$H265_BACKEND" --h265-quality "$H265_QUALITY"
    --preview-shm "$PREVIEW_SHM" --preview-fps "$PREVIEW_FPS"
    --vio-shm "$VIO_SHM" --duration "$DURATION" --control-socket "$CONTROL_SOCKET"
)
taskset -c "$CAPTURE_CPUS" stdbuf -oL -eL "$BIN_DIR/fay_capture" \
    "${capture_args[@]}" >"$CAPTURE_LOG" 2>&1 &
capture_pid=$!

for _ in $(seq 1 100); do
    if [[ -f "$CAPTURE_LOG" ]]; then
        if [[ "$MODE" == "preview" ]]; then
            if grep -q '^Preview-only:' "$CAPTURE_LOG"; then break; fi
        else
            session_dir="$(sed -n 's/^Recording to: "\(.*\)"$/\1/p' "$CAPTURE_LOG" | tail -1)"
            [[ -n "$session_dir" ]] && break
        fi
    fi
    if ! kill -0 "$capture_pid" 2>/dev/null; then
        echo "fay_capture exited before publishing its startup state" >&2
        tail -50 "$CAPTURE_LOG" >&2 || true
        exit 1
    fi
    sleep 0.1
done

stdbuf -oL -eL "$BIN_DIR/fay_algorithm_supervisor" \
    --socket "$ALGORITHM_SOCKET" --status "$SPATIAL_STATUS" \
    --enabled "$SPATIAL_ENABLED" --vio-enabled "$VIO_ENABLED" \
    --hand-enabled "$HAND_ENABLED" --vio-cpus "$VIO_CPUS" --hand-cpus "$HAND_CPUS" \
    --vio-executable "$BIN_DIR/fay_vio_basalt" \
    --hand-executable "$BIN_DIR/fay_hand_tracker" \
    --vio-shm "$VIO_SHM" --preview-shm "$PREVIEW_SHM" \
    --vio-calib "$VIO_CALIB" --vio-config "$VIO_CONFIG" \
    --trajectory "$VIO_OUTPUT" --vio-status "$VIO_STATUS" \
     --detector "$DETECTOR" --landmark "$LANDMARK" --anchors "$ANCHORS" \
     --hand-calib "$HAND_CALIB" \
    --hands "$HAND_OUTPUT" --hand-status "$HAND_STATUS" \
    --vio-log "$VIO_LOG" --hand-log "$HAND_LOG" \
    --hand-fps "${FAY_HAND_FPS:-20}" \
    --detector-interval "${FAY_HAND_DETECTOR_INTERVAL:-5}" \
    >"$SUPERVISOR_LOG" 2>&1 &
supervisor_pid=$!

if [[ "$PREVIEW_ENABLED" == "1" ]]; then
    taskset -c "$PREVIEW_CPUS" nice -n "$PREVIEW_NICE" \
        "$BIN_DIR/fay_preview" --shm "$PREVIEW_SHM" --port "$PREVIEW_PORT" \
        --ui-mode "$UI_MODE" \
            --trajectory "$VIO_OUTPUT" --vio-status "$VIO_STATUS" --imu-shm "$VIO_SHM" \
        --hands "$HAND_OUTPUT" --hand-status "$HAND_STATUS" \
        --calib "$HAND_CALIB" \
        --control-socket "$CONTROL_SOCKET" --algorithm-socket "$ALGORITHM_SOCKET" \
        >"$PREVIEW_LOG" 2>&1 &
    preview_pid=$!
fi

if [[ "$GPIO_ENABLED" == "1" && -x "$BIN_DIR/fay_hardware_controller" ]]; then
    hardware_args=(
        --control-socket "$CONTROL_SOCKET" --algorithm-socket "$ALGORITHM_SOCKET"
        --button-enabled "$GPIO_BUTTON_ENABLED"
        --button-line "$BUTTON_GPIO_LINE" --button-chip "$BUTTON_GPIO_CHIP"
        --button-offset "$BUTTON_GPIO_OFFSET" --button-active-low "$BUTTON_ACTIVE_LOW"
        --button-debounce-ms "$BUTTON_DEBOUNCE_MS"
        --module-led-enabled "$MODULE_LED_GPIO_ENABLED"
        --module-led-line "$MODULE_LED_GPIO_LINE" --module-led-chip "$MODULE_LED_GPIO_CHIP"
        --module-led-offset "$MODULE_LED_GPIO_OFFSET" --module-led-active-low "$MODULE_LED_ACTIVE_LOW"
        --board-led-enabled "$BOARD_LED_ENABLED" --board-led-line "$BOARD_LED_GPIO_LINE"
        --board-led-chip "$BOARD_LED_GPIO_CHIP" --board-led-offset "$BOARD_LED_GPIO_OFFSET"
        --board-led-active-low "$BOARD_LED_ACTIVE_LOW" --board-led-sysfs "$BOARD_LED_SYSFS"
    )
    stdbuf -oL -eL "$BIN_DIR/fay_hardware_controller" \
        "${hardware_args[@]}" >"$HARDWARE_LOG" 2>&1 &
    hardware_pid=$!
fi

echo "Fay pipeline started: capture=$capture_pid algorithms=$supervisor_pid preview=$preview_pid hardware=$hardware_pid"
echo "Output root: $OUTPUT_ROOT (source=$OUTPUT_ROOT_SOURCE)"
echo "UI mode: $UI_MODE"
echo "Spatial initial=$SPATIAL_ENABLED vio=$VIO_ENABLED hand=$HAND_ENABLED"
echo "Capture log: $CAPTURE_LOG"
if [[ -n "$session_dir" ]]; then echo "Session: $session_dir"; fi

# Keep the capture process authoritative.  Consumers are observed while it is
# running, but an algorithm crash must never stall or terminate recording.
while child_alive "$capture_pid"; do
    if [[ -z "$session_dir" ]] && [[ -f "$CAPTURE_LOG" ]]; then
        session_dir="$(sed -n 's/^Recording to: "\(.*\)"$/\1/p' "$CAPTURE_LOG" | tail -1)"
    fi
    if [[ -n "$supervisor_pid" ]] && ! child_alive "$supervisor_pid"; then
        reap_child supervisor "$supervisor_pid" supervisor_rc
        supervisor_pid=""
    fi
    if [[ -n "$preview_pid" ]] && ! child_alive "$preview_pid"; then
        reap_child preview "$preview_pid" preview_rc
        preview_pid=""
    fi
    if [[ -n "$hardware_pid" ]] && ! child_alive "$hardware_pid"; then
        reap_child hardware "$hardware_pid" hardware_rc 0
        hardware_pid=""
    fi
    sleep 0.25
done
reap_child capture "$capture_pid" capture_rc

if [[ "${capture_rc:-1}" != "0" ]]; then
    exit "${capture_rc:-1}"
fi
if (( algorithm_failure )); then
    exit 2
fi
exit 0
