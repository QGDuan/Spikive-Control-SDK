#!/bin/bash
set -eo pipefail

case "${1:-mid360}" in
    mid360) config="$HOME/.config/spikive/launch_config_mid360.yaml" ;;
    *) echo "Usage: $0 [mid360]" >&2; exit 2 ;;
esac

source /opt/ros/noetic/setup.bash
source "$HOME/driver_ws/devel/setup.bash" --extend
source "$HOME/driver_ws/livox_devel/setup.bash" --extend
source "$HOME/spikive_peripherals/devel/setup.bash" --extend
source "$HOME/Spikive-v1.8.0-20261202/SDK/devel/setup.bash" --extend
camera_prefix="$HOME/spikive_peripherals/usb_cam_root/opt/ros/noetic"
export CMAKE_PREFIX_PATH="$camera_prefix:$CMAKE_PREFIX_PATH"
export ROS_PACKAGE_PATH="$camera_prefix/share:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$camera_prefix/lib:$LD_LIBRARY_PATH"
export ROS_IP=192.168.86.50 ROS_MASTER_URI=http://127.0.0.1:11311 PYTHONUNBUFFERED=1
test -r "$config"

pids=()
cleanup() {
    trap - EXIT INT TERM
    if (( ${#pids[@]} )); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 0' INT TERM

roslaunch --screen spikive_control_sdk spikive_control_sdk.launch drone_id:=2 enable_manager:=true enable_flight:=false "boot_drivers:=[Lidar_Driver]" "manager_config:=$config" &
sdk_pid=$!
pids+=("$sdk_pid")
for ((attempt=0; attempt<40; attempt++)); do
    kill -0 "$sdk_pid"
    if rosservice uri /drone_2_manage_launch >/dev/null 2>&1; then break; fi
    sleep 0.5
done
if (( attempt == 40 )); then
    echo "Spikive Manager service failed to start" >&2
    exit 1
fi

roslaunch --wait --screen livox_ros_driver2 msg_MID360s.launch &
pids+=("$!")

roslaunch --screen foxglove_bridge foxglove_bridge.launch &
bridge_pid=$!
pids+=("$bridge_pid")

camera_device=${SPIKIVE_CAMERA_DEVICE:-/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0}
if [[ -c "$camera_device" ]]; then
    roslaunch --screen usb_gimbal_camera usb_camera.launch "video_device:=$camera_device" &
    pids+=("$!")
else
    echo "USB camera unavailable: $camera_device" >&2
fi

wait -n || true
echo "A monitored ROS launch exited" >&2
exit 1
