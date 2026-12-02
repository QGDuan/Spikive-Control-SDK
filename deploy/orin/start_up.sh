#!/bin/bash
# GNOME 登录后执行。手动启动 MID360 系统时运行 ~/start_up.sh。
# 在 start_items 中注释或恢复一整条命令即可调整开机项。
# boot_driver 由开机脚本常驻；注释它后，该驱动改由地面站启停。
drone_id=2
camera_device=${SPIKIVE_CAMERA_DEVICE:-/dev/video0}

start_items() {
    boot_driver MavRos /mavros mavros px4.launch
    boot_driver Lidar_Driver /livox_lidar_publisher2 livox_ros_driver2 msg_MID360s.launch

    # 算法由地面站启停。SDK 启动时为每个受管项打开一个实时日志标签。
    start_sdk
    launch_tab "Foxglove Bridge" foxglove_bridge foxglove_bridge.launch "_drone_id:=$drone_id"
    start_camera
}

# ---- 终端和 ROS 启动逻辑 ----
tab() {
    local title=$1
    shift
    gnome-terminal --tab --title="$title" -- bash -c '
        printf "[%s] %s\n" "$0" "$*"
        "$@"
        rc=$?
        printf "\n[%s] 已退出 (code=%s)。按 Enter 关闭标签。\n" "$0" "$rc"
        read -r
        exit "$rc"
    ' "$title" "$@" 9>&- || exit 1
}

launch_tab() {
    local title=$1
    shift
    tab "$title" roslaunch --wait --screen --disable-title "$@"
}

boot_driver() {
    local name=$1 node=$2
    shift 2
    boot_drivers+=("$name")
    if grep -Fxq "$node" <<< "$existing_nodes"; then
        printf '%s 已注册，显示该节点的 ROS 日志。\n' "$node"
        tab "$name" rosconsole echo -l info "^$node$"
    else
        launch_tab "$name" "$@"
    fi
}

start_sdk() {
    local config="$sdk_dir/config/manager/launch_config.yaml"
    local log_dir="$HOME/spikive_logs/drone_$drone_id"
    local IFS=,
    local logs
    logs=$(python3 - "$config" "${boot_drivers[@]}" <<'PY'
import sys
import yaml

with open(sys.argv[1]) as stream:
    for name, entry in yaml.safe_load(stream)["launches"].items():
        if name not in sys.argv[2:]:
            print(f"{name}\t{entry.get('group', 'misc')}")
PY
    ) || exit 1
    local name group
    while IFS=$'\t' read -r name group; do
        [[ -n $name ]] || continue
        mkdir -p "$log_dir/$group" && touch "$log_dir/$group/$name.log" || exit 1
        tab "$name" tail -n 0 -F -- "$log_dir/$group/$name.log"
    done <<< "$logs"
    launch_tab "Spikive SDK" spikive_control_sdk spikive_control_sdk.launch \
        "drone_id:=$drone_id" enable_manager:=true "manager_config:=$config" \
        "boot_drivers:=[${boot_drivers[*]}]"
}

start_camera() {
    if [[ ! -c $camera_device ]]; then
        printf 'USB Camera 跳过，未找到 %s。\n' "$camera_device"
    elif roslaunch --args /gimbal_image_rotate usb_gimbal_camera usb_camera.launch \
            "video_device:=$camera_device" >/dev/null; then
        launch_tab "USB Camera" usb_gimbal_camera usb_camera.launch "video_device:=$camera_device"
    else
        printf 'USB Camera 跳过，无法解析 gimbal_image_rotate。\n'
    fi
}

# 从固定窗口的第一个标签创建其余标签。GNOME 通过父标签定位窗口。
if [[ ${1:-} != --console ]]; then
    if (( $# > 1 )) || [[ ${1:-mid360} != mid360 ]]; then
        printf 'Usage: %s [mid360]\n' "$0" >&2
        exit 2
    fi
    exec gnome-terminal --window --role=spikive --title="Spikive Startup" -- \
        bash "$0" --console
fi

exec 9>"${XDG_RUNTIME_DIR:?}/spikive-startup-$drone_id.lock"
flock -n 9 || { echo "Spikive Startup 已打开。"; exit 0; }

source /opt/ros/noetic/setup.bash &&
    source "$HOME/ego_ws/devel/setup.bash" --extend &&
    source "$HOME/driver_ws/devel/setup.bash" --extend || exit 1
sdk_dir=$(rospack find spikive_control_sdk) || exit 1
export PYTHONUNBUFFERED=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
boot_drivers=()
existing_nodes=
master_running=false
if rosparam get /run_id >/dev/null 2>&1; then
    master_running=true
    existing_nodes=$(rosnode list) || exit 1
fi

start_items
if [[ $master_running == false ]]; then
    roslaunch --core --disable-title
else
    printf '已连接 ROS Master %s。\n' "$ROS_MASTER_URI"
fi
printf '启动项见各标签。按 Enter 关闭此标签。\n'
read -r
