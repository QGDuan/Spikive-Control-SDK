#include <spikive_control_sdk/control_sdk.h>

#include <controller_msgs/cmd.h>
#include <quadrotor_msgs/GoalSet.h>
#include <traj_utils/YawOverride.h>

#include <cmath>
#include <string>
#include <utility>
#include <stdexcept>

namespace spikive_control_sdk
{

bool validNavigationOdometry(const nav_msgs::Odometry& odom, const std::string& world_frame)
{
  const auto& p = odom.pose.pose.position;
  return !world_frame.empty() && odom.header.frame_id == world_frame && !odom.header.stamp.isZero() &&
         std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

ControlSdk::ControlSdk(ros::NodeHandle& nh, int drone_id)
  : ControlSdk(nh, Config::forDrone(drone_id))
{
}

ControlSdk::ControlSdk(ros::NodeHandle& nh, const Config& config)
  : drone_id_(config.drone_id), world_frame_(config.world_frame)
{
  config.validate();
  control_pub_ = nh.advertise<controller_msgs::cmd>(config.control_topic, 1, false);
  goal_pub_ = nh.advertise<quadrotor_msgs::GoalSet>(config.goal_topic, 1, false);
  reach_distance_client_ = nh.serviceClient<traj_utils::ReachDistance>(config.reach_distance_service);
  obstacle_clearance_client_ = nh.serviceClient<traj_utils::ObstacleClearance>(config.obstacle_clearance_service);
  obstacle_policy_client_ = nh.serviceClient<traj_utils::ObstaclePolicy>(config.obstacle_policy_service);
  speed_client_ = nh.serviceClient<traj_utils::PlanningSpeed>(config.planning_speed_service);
  yaw_pub_ = nh.advertise<traj_utils::YawOverride>(config.yaw_override_topic, 1, false);
  state_sub_ = nh.subscribe(config.drone_state_topic, 10, &ControlSdk::stateCallback, this);
  mavros_sub_ = nh.subscribe(config.mavros_state_topic, 10, &ControlSdk::mavrosCallback, this);
  extended_sub_ = nh.subscribe(config.extended_state_topic, 10, &ControlSdk::extendedCallback, this);
  altitude_sub_ = nh.subscribe(config.altitude_topic, 10, &ControlSdk::altitudeCallback, this);
  odometry_sub_ = nh.subscribe(config.odometry_topic, 10, &ControlSdk::odometryCallback, this);
  navigation_odometry_sub_ = nh.subscribe(config.navigation_odometry_topic, 10,
                                         &ControlSdk::navigationOdometryCallback, this);
  command_observer_ = nh.subscribe<controller_msgs::cmd>(config.control_topic, 10,
    [this](const controller_msgs::cmd::ConstPtr& msg)
    {
      observed_command_ = *msg;
      notifyUpdate();
    });
  goal_observer_ = nh.subscribe<quadrotor_msgs::GoalSet>(config.goal_topic, 10,
    [this](const quadrotor_msgs::GoalSet::ConstPtr& msg)
    {
      if (msg->drone_id != drone_id_ || msg->goal[2] < -0.1) return;
      for (float v : msg->goal) if (!std::isfinite(v)) return;
      observed_goal_ = *msg;
      ++goal_sequence_;
      notifyUpdate();
    });
  trajectory_sub_ = nh.subscribe<quadrotor_msgs::PositionCommand>(config.trajectory_topic, 10,
    [this](const quadrotor_msgs::PositionCommand::ConstPtr& msg)
    {
      have_trajectory_ = std::isfinite(msg->position.x) && std::isfinite(msg->position.y) &&
                         std::isfinite(msg->position.z);
    });
}

void ControlSdk::setStateCallback(StateCallback callback)
{
  state_callback_ = std::move(callback);
}

ros::Time ControlSdk::takeoff()
{
  return sendCommand(1);
}

ros::Time ControlSdk::land()
{
  return sendCommand(2);
}

ros::Time ControlSdk::returnHome()
{
  return sendCommand(3);
}

ros::Time ControlSdk::resume()
{
  return sendCommand(4);
}

ros::Time ControlSdk::hold()
{
  return sendCommand(5);
}

ros::Time ControlSdk::goTo(float x, float y, float z)
{
  quadrotor_msgs::GoalSet goal;
  goal.drone_id = static_cast<std::int16_t>(drone_id_);
  goal.goal = {{x, y, z}};
  // GoalSet 没有 Header；本地记录发送时刻，仅用于过滤请求前的状态。
  const auto stamp = ros::Time::now();
  goal_pub_.publish(goal);
  return stamp;
}

bool ControlSdk::setPlanningSpeed(double speed, traj_utils::PlanningSpeed::Response& response)
{
  if (!std::isfinite(speed) || speed <= 0) throw std::invalid_argument("Planning speed must be finite and positive");
  traj_utils::PlanningSpeed service;
  service.request.set_speed = true;
  service.request.max_speed = speed;
  const bool transported = speed_client_.call(service);
  response = service.response;
  return transported;
}

bool ControlSdk::queryPlanningSpeed(traj_utils::PlanningSpeed::Response& response)
{
  traj_utils::PlanningSpeed service;
  service.request.set_speed = false;
  const bool transported = speed_client_.call(service);
  response = service.response;
  return transported;
}

bool ControlSdk::queryReachDistance(traj_utils::ReachDistance::Response& response)
{
  traj_utils::ReachDistance::Request request;
  request.set_distance = false;
  return reach_distance_client_.call(request, response);
}

bool ControlSdk::setReachDistance(double value, traj_utils::ReachDistance::Response& response)
{
  traj_utils::ReachDistance::Request request;
  request.set_distance = true;
  request.reach_dist = value;
  return reach_distance_client_.call(request, response);
}

bool ControlSdk::queryObstacleClearance(traj_utils::ObstacleClearance::Response& response)
{
  traj_utils::ObstacleClearance::Request request;
  request.set_distance = false;
  return obstacle_clearance_client_.call(request, response);
}

bool ControlSdk::setObstacleClearance(double value, traj_utils::ObstacleClearance::Response& response)
{
  traj_utils::ObstacleClearance::Request request;
  request.set_distance = true;
  request.clearance = value;
  return obstacle_clearance_client_.call(request, response);
}

bool ControlSdk::queryObstaclePolicy(traj_utils::ObstaclePolicy::Response& response)
{
  traj_utils::ObstaclePolicy::Request request;
  request.set_policy = false;
  return obstacle_policy_client_.call(request, response);
}

bool ControlSdk::setObstaclePolicy(const std::string& value, traj_utils::ObstaclePolicy::Response& response)
{
  traj_utils::ObstaclePolicy::Request request;
  request.set_policy = true;
  request.policy = value;
  return obstacle_policy_client_.call(request, response);
}

void ControlSdk::setYawOverride(bool enabled, double yaw)
{
  if (enabled && !std::isfinite(yaw)) throw std::invalid_argument("Yaw override must be finite when enabled");
  traj_utils::YawOverride msg;
  msg.enabled = enabled;
  msg.yaw = enabled ? yaw : 0.0;
  yaw_pub_.publish(msg);
}

ros::Time ControlSdk::sendCommand(std::uint8_t value)
{
  controller_msgs::cmd command;
  command.header.stamp = ros::Time::now();
  command.cmd = value;
  control_pub_.publish(command);
  return command.header.stamp;
}

void ControlSdk::setUpdateCallback(UpdateCallback callback)
{
  update_callback_ = std::move(callback);
}

void ControlSdk::notifyUpdate()
{
  if (update_callback_)
  {
    update_callback_();
  }
}

void ControlSdk::stateCallback(const controller_msgs::DroneState::ConstPtr& msg)
{
  drone_state_ = *msg;
  have_drone_state_ = true;
  if (state_callback_)
  {
    state_callback_(drone_state_);
  }
  notifyUpdate();
}

void ControlSdk::mavrosCallback(const mavros_msgs::State::ConstPtr& msg)
{
  mavros_state_ = *msg;
  notifyUpdate();
}

void ControlSdk::extendedCallback(const mavros_msgs::ExtendedState::ConstPtr& msg)
{
  extended_state_ = *msg;
  have_extended_state_ = true;
  notifyUpdate();
}

void ControlSdk::altitudeCallback(const mavros_msgs::Altitude::ConstPtr& msg)
{
  // MAVLink ALTITUDE.bottom_clearance 为机体下方净空；负值表示没有测量。
  ground_clearance_ = std::isfinite(msg->bottom_clearance) && msg->bottom_clearance >= 0.0f
                       ? msg->bottom_clearance : std::numeric_limits<float>::quiet_NaN();
}

void ControlSdk::odometryCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  odometry_ = *msg;
  have_odometry_ = std::isfinite(msg->pose.pose.position.z);
  have_position_ = have_odometry_ && std::isfinite(msg->pose.pose.position.x) &&
                   std::isfinite(msg->pose.pose.position.y);
  if (have_odometry_)
  {
    altitude_z_ = msg->pose.pose.position.z;
  }
  notifyUpdate();
}

void ControlSdk::navigationOdometryCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  if (!have_navigation_odometry_ || msg->header.stamp > navigation_odometry_.header.stamp)
    navigation_progress_ = ros::SteadyTime::now();
  navigation_odometry_ = *msg;
  have_navigation_odometry_ = validNavigationOdometry(*msg, world_frame_);
  notifyUpdate();
}

}  // namespace spikive_control_sdk
