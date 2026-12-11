#pragma once

#include <ros/ros.h>

#include <string>

namespace spikive_control_sdk
{

// 配置通信、反馈和 SDK 状态订阅；不修改飞控控制参数。
struct Config
{
  int drone_id{1};
  double stream_timeout_s{1.0};
  double feedback_rate{10.0};
  std::string control_topic{"/control"};
  std::string goal_topic{"/goal_with_id"};
  std::string reach_distance_service{"/nav/config/reach_distance"};
  std::string reach_distance_backend{"/drone_1_px4ctrl_node/reach_distance"};
  std::string obstacle_clearance_service{"/nav/config/obstacle_clearance"};
  std::string obstacle_clearance_backend{"/drone_1_ego_planner_node/obstacle_clearance"};
  std::string obstacle_policy_service{"/nav/config/obstacle_policy"};
  std::string obstacle_policy_backend{"/drone_1_ego_planner_node/planning_obstacle_policy"};
  std::string obstacle_source{"/drone_1_planning/obstacle_event"};
  std::string obstacle_topic{"/nav/data/obstacle"};
  std::string goal_status_topic{"/drone_1_planning/goal_status"};
  std::string trajectory_topic{"/drone_1_planning/pos_cmd"};
  std::string planning_speed_service{"/drone_1_ego_planner_node/planning_speed"};
  std::string yaw_override_topic{"/drone_1_control/yaw_override"};
  std::string emergency_service{"/nav/safety/emergency"};
  std::string flight_state_topic{"/nav/status/flight_state"};
  std::string drone_state_topic{"/drone_1_state"};
  std::string mavros_state_topic{"/mavros/state"};
  std::string extended_state_topic{"/mavros/extended_state"};
  std::string odometry_topic{"/mavros/local_position/odom"};
  std::string navigation_odometry_topic{"/drone_1_visual_slam/odom"};
  std::string world_frame{"world"};  // WayPoint 地图、初值和 Planner 目标使用的原生坐标；不做 TF。
  std::string altitude_topic{"/mavros/altitude"};
  std::string takeoff_action{"/nav/flight/takeoff"};
  std::string land_action{"/nav/flight/land"};
  std::string goto_action{"/nav/flight/goto"};
  std::string return_home_action{"/nav/flight/return_home"};

  std::string load_map_service{"/nav/localization/load_map"};
  std::string relocalize_action{"/nav/localization/relocalize"};
  std::string localization_status_topic{"/nav/status/localization"};
  std::string localization_map_topic{"/drone_1_localization_pcl"};
  std::string initial_pose_topic{"/drone_1_initialpose"};
  std::string match_status_topic{"/drone_1_localization_match_status"};
  std::string match_transform_topic{"/drone_1_diff_odom"};
  std::string map_echo_topic{"/map"};
  double map_ack_timeout{5.0};  // 仅 LoadMap Service 的确认等待，不是飞行任务超时。
  double localization_status_rate{10.0};

  static Config forDrone(int drone_id);
  static Config load(const ros::NodeHandle& private_nh);
  void validate() const;
};

}  // namespace spikive_control_sdk
