#!/usr/bin/env bash
set -euo pipefail

if (( $# > 2 )); then
  echo "用法: bash record_topics.sh [包名前缀] [输出目录]" >&2
  exit 2
fi
if ! command -v rosbag >/dev/null; then
  echo "找不到 rosbag，请先加载 ROS 1 环境。" >&2
  exit 1
fi

topics=(
  /livox_imu_data
  /livox_points
  /cloud_registered_body
  /Odometry
  /clock
  /control
  /diagnostics
  /drone_2_auto_manager_status
  /drone_2_cloud_registered
  /drone_2_control
  /drone_2_control/hold_status
  /drone_2_control/rc_drive
  /drone_2_ego_planner_node/failed_list
  /drone_2_ego_planner_node/global_list
  /drone_2_ego_planner_node/goal_point
  /drone_2_ego_planner_node/goal_point_array
  /drone_2_ego_planner_node/grid_map/occupancy
  /drone_2_ego_planner_node/grid_map/occupancy_inflate
  /drone_2_ego_planner_node/init_list
  /drone_2_ego_planner_node/optimal_list
  /drone_2_ego_planner_node/optimal_list_array
  /drone_2_image_raw/mouse_click
  /drone_2_localization_cloud_status
  /drone_2_localization_match_status
  /drone_2_odom_visualization/height
  /drone_2_odom_visualization/path
  /drone_2_odom_visualization/pose
  /drone_2_odom_visualization/robot
  /drone_2_odom_visualization/robot_array
  /drone_2_odom_visualization/sensor
  /drone_2_odom_visualization/trajectory
  /drone_2_odom_visualization/velocity
  /drone_2_planning/control_hold
  /drone_2_planning/data_display
  /drone_2_planning/goal_status
  /drone_2_planning/operator_hold
  /drone_2_planning/pos_cmd
  /drone_2_planning/trajectory
  /drone_2_state
  /drone_2_terrain_following/status
  /drone_2_traj_server/heartbeat
  /drone_2_visual_slam/odom
  /drone_state
  /dynablox_detector/dynamic_points
  /foxglove_nodelet_manager/bond
  /goal_with_id
  /mavros/altitude
  /mavros/battery
  /mavros/companion_process/status
  /mavros/local_position/odom
  /mavros/odometry/in
  /mavros/param/param_value
  /mavros/rc/in
  /mavros/state
  /mavros/sys_status
  /new_goals_arrow
  /nvblox_detector/dynamic_points
  /path
  /rc_drive/intent_arrow
  /rc_drive/intent_arrow_array
  /rc_drive/status
  /terrain_surface_map
  /tf
  /tf_static
  /track_drone_point
)

prefix=${1:-unknown}
output_dir=${2:-"$HOME/bags"}
if [[ $prefix == */* ]]; then
  echo "包名前缀不能包含 /，请用第二个参数指定目录。" >&2
  exit 2
fi
mkdir -p -- "$output_dir"
stamp=$(date +%Y%m%d%H%M)
bag_file="$output_dir/$prefix-$stamp.bag"
lock_dir="$output_dir/.$prefix-$stamp.lock"
mkdir -- "$lock_dir" || exit 1
trap 'rmdir -- "$lock_dir"' EXIT
for path in "$bag_file" "$bag_file.active"; do
  if [[ -e $path || -L $path ]]; then
    printf '同名录包已存在：%s，请更换前缀或下一分钟再录。\n' "$path" >&2
    exit 1
  fi
done
printf '录制 %d 个话题到 %s\n按 Ctrl+C 停止并保存。\n' "${#topics[@]}" "$bag_file"
rosbag record -O "$bag_file" "${topics[@]}"
