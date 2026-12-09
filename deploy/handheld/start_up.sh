#!/bin/bash
# Handheld systemd edition of the v1.8.0 MID360 deployment launcher.
set -eo pipefail
drone_id=2
camera_device=${SPIKIVE_CAMERA_DEVICE:-/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0}
start_items() {
    boot_driver Lidar_Driver /livox_lidar_publisher2 livox_ros_driver2 msg_MID360s.launch

    start_sdk
    launch_tab "Foxglove Bridge" foxglove_bridge foxglove_bridge.launch "_drone_id:=$drone_id"
    start_camera
}

launch_tab() {
    local title=$1
    shift
    echo "Starting $title"
    roslaunch --wait --screen --disable-title "$@" &
    children+=("$!")
}

boot_driver() {
    local name=$1 node=$2
    shift 2
    boot_drivers+=("$name")
    if ! grep -Fxq "$node" <<< "$existing_nodes"; then
        launch_tab "$name" "$@"
    fi
}

start_sdk() {
    local IFS=,
    launch_tab "Spikive SDK" spikive_control_sdk spikive_control_sdk.launch \
        "drone_id:=$drone_id" enable_manager:=true enable_flight:=false enable_handheld_photo:=true \
        "manager_config:=$HOME/.config/spikive/launch_config_mid360.yaml" \
        "boot_drivers:=[${boot_drivers[*]}]"
}
start_camera() {
    if [[ ! -c $camera_device ]]; then
        printf 'USB Camera 跳过，未找到 %s。\n' "$camera_device"
    elif ! command -v v4l2-ctl >/dev/null 2>&1; then
        printf 'USB Camera 使用默认曝光，未找到 v4l2-ctl。\n'
    else
        if ! v4l2-ctl -d "$camera_device" \
                --set-ctrl=auto_exposure=3,exposure_dynamic_framerate=0; then
            printf 'USB Camera 自动曝光或固定帧率设置失败，请检查 V4L2 控件。\n'
        fi
    fi
    if [[ -c $camera_device ]] && roslaunch --args /gimbal_image_rotate usb_gimbal_camera usb_camera.launch \
            "video_device:=$camera_device" rotation:=rotate_180 >/dev/null; then
        launch_tab "USB Camera" usb_gimbal_camera usb_camera.launch "video_device:=$camera_device" rotation:=rotate_180
    elif [[ -c $camera_device ]]; then
        printf 'USB Camera 跳过，无法解析 gimbal_image_rotate。\n'
    fi
}

if (( $# > 1 )) || [[ ${1:-mid360} != mid360 ]]; then
    echo "Usage: $0 [mid360]" >&2
    exit 2
fi
exec 9>"$HOME/.config/spikive/startup.lock"
flock -n 9 || { echo "Spikive startup is already running."; exit 0; }

source /opt/ros/noetic/setup.bash
source "$HOME/driver_ws/devel/setup.bash" --extend
source "$HOME/driver_ws/livox_devel/setup.bash" --extend
camera_prefix="$HOME/driver_ws/usb_cam_root/opt/ros/noetic"
export CMAKE_PREFIX_PATH="$camera_prefix:$CMAKE_PREFIX_PATH"
export ROS_PACKAGE_PATH="$camera_prefix/share:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$camera_prefix/lib:$LD_LIBRARY_PATH"
# Follow the v1.8 launcher: use the sourced ROS environment and local hostname.
# The ground station connects to Foxglove on the device's current network address.
export PYTHONUNBUFFERED=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
test -r "$HOME/.config/spikive/launch_config_mid360.yaml"

children=()
boot_drivers=()
existing_nodes=
cleanup() {
    if (( ${#children[@]} )); then
        kill -TERM "${children[@]}" 2>/dev/null || true
        wait "${children[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 0' TERM INT
if rosparam get /run_id >/dev/null 2>&1; then
    existing_nodes=$(rosnode list)
else
    roslaunch --core --disable-title &
    children+=("$!")
fi
start_items
wait -n || true
echo "A monitored ROS launch exited" >&2
exit 1
