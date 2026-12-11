#include <spikive_control_sdk/config.h>
#include <spikive_control_sdk/control_sdk.h>
#include <spikive_control_sdk/action_support.h>
#include <spikive_control_sdk/EmergencyCmd.h>
#include <spikive_control_sdk/FlightState.h>
#include <spikive_control_sdk/gotoAction.h>
#include <spikive_control_sdk/landAction.h>
#include <spikive_control_sdk/return_homeAction.h>
#include <spikive_control_sdk/takeoffAction.h>

#include <actionlib/server/action_server.h>
#include <traj_utils/GoalStatus.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <memory>
#include <thread>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <stdexcept>
#include <set>
#include <string>

namespace spikive_control_sdk
{
namespace
{
enum class Task { NONE, TAKEOFF, LAND, GOTO, RETURN_HOME };
enum TakeoffPhase : std::uint8_t { PRECHECK = 1, CLIMBING = 2, DONE = 3 };
enum LandPhase : std::uint8_t { DESCENDING = 1, TOUCHDOWN = 2, DISARMED = 3 };
enum GotoState : std::uint8_t { NAVIGATING = 1, GOTO_DONE = 3 };
enum ReturnPhase : std::uint8_t { RETURNING = 1, RETURN_DONE = 2 };
// 工作线程只访问独立结果对象和 ServiceClient；Action/SDK 状态留在 ROS 回调线程。
struct SpeedCall
{
  traj_utils::PlanningSpeed service;
  bool transported{false};
  std::atomic<bool> done{false};
};
}  // namespace

// Action 适配器：检查请求 → 转发一次命令 → 监视状态并回传结果。
// 互斥覆盖本节点四个飞行 Action，不接管外部控制或目标点发布者。
class FlightControlNode
{
  using TakeoffServer = actionlib::ActionServer<takeoffAction>;
  using LandServer = actionlib::ActionServer<landAction>;
  using GotoServer = actionlib::ActionServer<gotoAction>;
  using ReturnServer = actionlib::ActionServer<return_homeAction>;
  using TakeoffGoal = TakeoffServer::GoalHandle;
  using LandGoal = LandServer::GoalHandle;
  using GotoGoal = GotoServer::GoalHandle;
  using ReturnGoal = ReturnServer::GoalHandle;

public:
  FlightControlNode(ros::NodeHandle& nh, const Config& config)
    : config_(config), sdk_(nh, config),
      takeoff_server_(nh, config.takeoff_action,
                      [this](TakeoffGoal goal) { onTakeoff(goal); },
                      [this](TakeoffGoal goal) { cancelTakeoff(goal); }, false),
      land_server_(nh, config.land_action,
                   [this](LandGoal goal) { onLand(goal); },
                   [this](LandGoal goal) { cancelLand(goal); }, false),
      goto_server_(nh, config.goto_action,
                   [this](GotoGoal goal) { onGoto(goal); },
                   [this](GotoGoal goal) { cancelGoto(goal); }, false),
      return_server_(nh, config.return_home_action,
                     [this](ReturnGoal goal) { onReturn(goal); },
                     [this](ReturnGoal goal) { cancelReturn(goal); }, false)
  {
    const auto takeoff_name = nh.resolveName(config.takeoff_action);
    const auto land_name = nh.resolveName(config.land_action);
    const auto goto_name = nh.resolveName(config.goto_action);
    const auto return_name = nh.resolveName(config.return_home_action);
    if (std::set<std::string>{takeoff_name, land_name, goto_name, return_name,
                              nh.resolveName(config.relocalize_action)}.size() != 5)
    {
      throw std::invalid_argument("Flight actions resolve to the same ROS name");
    }
    goal_status_sub_ = nh.subscribe(config.goal_status_topic, 10, &FlightControlNode::onGoalStatus, this);
    sdk_.setUpdateCallback([this]() { onStateUpdate(); });
    feedback_timer_ = nh.createWallTimer(ros::WallDuration(1.0 / config.feedback_rate),
                                        &FlightControlNode::onTimer, this);
    // 沿用 WayPoint 的顺序：Continue 后等待 0.2 s，再发送真实目标。
    // 使用单次定时器避免阻塞状态/取消回调；这不是任务超时。
    goto_dispatch_timer_ = nh.createWallTimer(ros::WallDuration(0.2),
                                             &FlightControlNode::dispatchGoto, this, true, false);
    emergency_service_ = nh.advertiseService(config.emergency_service, &FlightControlNode::onEmergency, this);
    flight_state_pub_ = nh.advertise<FlightState>(config.flight_state_topic, 10);
    flight_state_timer_ = nh.createWallTimer(ros::WallDuration(0.5), &FlightControlNode::publishFlightState, this);
    deadline_timer_ = nh.createWallTimer(ros::WallDuration(0.05),
      [this](const ros::WallTimerEvent&) { expireTask(); });
    takeoff_server_.start();
    land_server_.start();
    goto_server_.start();
    return_server_.start();
    ROS_INFO("Flight actions ready for drone %d: %s, %s, %s, %s; V1.4 deadlines enabled",
             config.drone_id, config.takeoff_action.c_str(), config.land_action.c_str(),
             config.goto_action.c_str(), config.return_home_action.c_str());
  }

private:
  bool ready() const
  {
    const auto landed = sdk_.extendedState().landed_state;
    return sdk_.hasDroneState() && sdk_.connected() && sdk_.hasControlSubscriber() &&
           sdk_.hasExtendedState() &&
           landed >= mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND &&
           landed <= mavros_msgs::ExtendedState::LANDED_STATE_LANDING &&
           ros::Time::isValid();
  }

  // 上锁状态独立报告；降落结果不等待上锁，也不发出上锁指令。
  bool disarmedAfter(const ros::Time& stamp) const
  {
    const auto& state = sdk_.mavrosState();
    return state.connected && state.header.stamp > stamp && !state.armed;
  }

  void rejectTakeoff(TakeoffGoal goal, ErrorCode code, const std::string& message)
  {
    goal.setRejected(makeResult<takeoffResult>(false, code, message), message);
    ROS_WARN_STREAM("Takeoff rejected: " << message);
  }

  void rejectLand(LandGoal goal, ErrorCode code, const std::string& message)
  {
    goal.setRejected(makeResult<landResult>(false, code, message), message);
    ROS_WARN_STREAM("Land rejected: " << message);
  }

  void rejectGoto(GotoGoal goal, ErrorCode code, const std::string& message)
  {
    auto result = makeResult<gotoResult>(false, code, message);
    goal.setRejected(result, message);
    ROS_WARN_STREAM("Goto rejected: " << message);
  }

  void rejectReturn(ReturnGoal goal, ErrorCode code, const std::string& message)
  {
    goal.setRejected(makeResult<return_homeResult>(false, code, message), message);
    ROS_WARN_STREAM("Return rejected: " << message);
  }

  void onTakeoff(TakeoffGoal goal)
  {
    const auto request = goal.getGoal();
    if (!std::isfinite(request->target_altitude) || request->target_altitude < 0 || !TaskDeadline::valid(request->timeout))
    {
      rejectTakeoff(goal, ERR_PARAM_INVALID, "Height/timeout must be finite and nonnegative");
      return;
    }
    if (request->target_altitude != 0)
    {
      rejectTakeoff(goal, ERR_NOT_SUPPORTED, "Backend has no per-request altitude input; use target_altitude=0 for native configured height");
      return;
    }
    if (active_task_ != Task::NONE)
    {
      rejectTakeoff(goal, ERR_BUSY, "A flight action is already active");
      return;
    }
    if (!ready())
    {
      rejectTakeoff(goal, ERR_PRECHECK_FAILED,
                    "Require controller state, connected MAVROS, known extended state, a control subscriber and valid ROS time");
      return;
    }
    // px4ctrl 在 TAKEOFF/LANDING 时也可能报告 landed=true，需由 MAVROS 确认在地面。
    if (sdk_.droneState().tookoff || !sdk_.droneState().landed ||
        sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND)
    {
      rejectTakeoff(goal, ERR_ALREADY_FLYING, "Controller or MAVROS reports that the aircraft is airborne or transitioning");
      return;
    }
    if (!sdk_.hasOdometry())
    {
      rejectTakeoff(goal, ERR_POSE_INVALID, "Require MAVROS odometry with a finite altitude");
      return;
    }

    takeoff_goal_ = goal;
    origin_z_ = sdk_.altitudeZ();
    takeoff_feedback_ = takeoffFeedback();
    takeoff_feedback_.phase = PRECHECK;
    takeoff_goal_.setAccepted("Tracking native px4ctrl takeoff at backend configured height");
    command_stamp_ = sdk_.takeoff();
    deadline_.start(request->timeout);
    active_task_ = Task::TAKEOFF;
    publishFeedback();
    ROS_INFO("Published cmd=1; waiting for a newer DroneState.tookoff=true");
  }

  void onLand(LandGoal goal)
  {
    const auto request = goal.getGoal();
    if (!TaskDeadline::valid(request->timeout))
    {
      rejectLand(goal, ERR_PARAM_INVALID, "timeout must be finite and nonnegative");
      return;
    }
    if (active_task_ != Task::NONE)
    {
      rejectLand(goal, ERR_BUSY, "A flight action is already active");
      return;
    }
    if (!ready())
    {
      rejectLand(goal, ERR_PRECHECK_FAILED,
                 "Require controller state, connected MAVROS, known extended state, a control subscriber and valid ROS time");
      return;
    }
    if (sdk_.extendedState().landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND)
    {
      rejectLand(goal, ERR_NOT_TAKEOFF, "MAVROS reports that the aircraft is already on the ground");
      return;
    }

    land_goal_ = goal;
    land_feedback_ = landFeedback();
    land_feedback_.phase = DESCENDING;
    land_goal_.setAccepted("Tracking native px4ctrl landing");
    command_stamp_ = sdk_.land();
    deadline_.start(request->timeout);
    active_task_ = Task::LAND;
    publishFeedback();
    ROS_INFO("Published cmd=2; waiting for newer DroneState.landed and MAVROS ON_GROUND");
  }

  void onReturn(ReturnGoal goal)
  {
    const auto request = goal.getGoal();
    if (!std::isfinite(request->speed) || !TaskDeadline::valid(request->timeout))
    {
      rejectReturn(goal, ERR_PARAM_INVALID, "speed and timeout must be finite; timeout must be nonnegative");
      return;
    }
    if (request->speed > 0 && !sdk_.hasPlanningSpeedService())
    {
      rejectReturn(goal, ERR_NOT_SUPPORTED, "PlanningSpeed service unavailable; require the current Planner or use speed<=0");
      return;
    }
    if (active_task_ != Task::NONE || speed_call_)
    {
      rejectReturn(goal, ERR_BUSY, "A flight action or PlanningSpeed request is still active");
      return;
    }
    if (!ready() || !sdk_.hasGoalSubscriber())
    {
      rejectReturn(goal, ERR_PRECHECK_FAILED,
                   "Require controller state, connected MAVROS, known extended state, control and goal subscribers, valid ROS time");
      return;
    }
    if (sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
    {
      rejectReturn(goal, ERR_NOT_TAKEOFF, "Return requires MAVROS IN_AIR; takeoff/landing transitions are not ready");
      return;
    }
    if (sdk_.droneState().returned)
    {
      rejectReturn(goal, ERR_PRECHECK_FAILED,
                   "Controller already reports returned; cannot confirm a new return from the existing completion flag");
      return;
    }

    return_goal_ = goal;
    return_pending_stamp_ = ros::Time();
    return_feedback_ = return_homeFeedback();
    return_feedback_.phase = RETURNING;
    return_feedback_.distance_to_home = std::numeric_limits<float>::quiet_NaN();
    return_goal_sequence_ = sdk_.goalSequence();
    return_goal_.setAccepted("Tracking native return; home remains backend-defined");
    deadline_.start(request->timeout);
    active_task_ = Task::RETURN_HOME;
    command_stamp_ = ros::Time::now();
    prepareMovement(request->speed);
    publishFeedback();
  }

  void onGoto(GotoGoal goal)
  {
    const auto request = goal.getGoal();
    if (active_task_ != Task::NONE || speed_call_)
    {
      rejectGoto(goal, ERR_BUSY, "A flight action or PlanningSpeed request is still active");
      return;
    }
    for (float value : {request->position[0], request->position[1], request->position[2],
                        request->speed, request->yaw, request->timeout})
    {
      if (!std::isfinite(value))
      {
        rejectGoto(goal, ERR_PARAM_INVALID, "Goto fields must be finite");
        return;
      }
    }
    if (!TaskDeadline::valid(request->timeout))
    {
      rejectGoto(goal, ERR_PARAM_INVALID, "timeout must be nonnegative");
      return;
    }
    if ((request->speed > 0 && !sdk_.hasPlanningSpeedService()) || !sdk_.hasYawBackend())
    {
      rejectGoto(goal, ERR_NOT_SUPPORTED, "Require a YawOverride subscriber for enable/disable and PlanningSpeed service for positive speed");
      return;
    }
    if (!ready() || !sdk_.hasGoalSubscriber())
    {
      rejectGoto(goal, ERR_PRECHECK_FAILED,
                 "Require controller state, connected MAVROS, known extended state, control and goal subscribers, valid ROS time");
      return;
    }
    if (sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
    {
      rejectGoto(goal, ERR_NOT_TAKEOFF, "Goto requires MAVROS IN_AIR; takeoff/landing transitions are not ready");
      return;
    }
    if (!sdk_.hasFreshNavigationOdometry(config_.stream_timeout_s))
    {
      rejectGoto(goal, ERR_POSE_INVALID, "Require stamped navigation odometry with finite xyz on " +
                 config_.navigation_odometry_topic + " in frame " + config_.world_frame);
      return;
    }
    // 按项目约定直接使用原生局部 xyz；目标与里程计的原点、坐标轴须由现有系统保持一致。
    const std::array<float, 3> target{{request->position[0], request->position[1], request->position[2]}};
    if (target[2] < -0.1)  // 与 Planner 的原有比较保持一致。
    {
      rejectGoto(goal, ERR_NOT_SUPPORTED, "Existing planner ignores goals with native z below -0.1 m");
      return;
    }
    goto_goal_ = goal;
    goto_target_ = target;
    goto_sent_ = false;
    yaw_enabled_ = request->yaw_enable;
    requested_yaw_ = request->yaw;
    goto_feedback_ = gotoFeedback();
    goto_feedback_.state = NAVIGATING;
    goto_feedback_.reason = "PREPARING_GOAL";
    goto_goal_.setAccepted("Tracking native planner goto");
    deadline_.start(request->timeout);
    active_task_ = Task::GOTO;
    command_stamp_ = ros::Time::now();
    prepareMovement(request->speed);
    publishFeedback();
  }

  void prepareMovement(double speed)
  {
    preparing_movement_ = true;
    if (speed <= 0)
    {
      startMovement();
      return;
    }
    speed_call_ = std::make_shared<SpeedCall>();
    speed_call_->service.request.set_speed = true;
    speed_call_->service.request.max_speed = speed;
    const auto call = speed_call_;
    auto client = sdk_.planningSpeedClient();
    try
    {
      // ROS1 同步服务没有逐调用超时。独立且至多一个在途请求，避免阻塞取消/紧急服务。
      // 不捕获节点；晚到结果只由主线程检查，取消后的服务可能仍改变后端上限。
      std::thread([call, client]() mutable
      {
        try { call->transported = client.call(call->service); }
        catch (const std::exception& error) { ROS_ERROR_STREAM("PlanningSpeed call failed: " << error.what()); }
        call->done.store(true);
      }).detach();
    }
    catch (const std::exception& error)
    {
      speed_call_.reset();
      abortActive(ERR_INTERNAL, std::string("Cannot start PlanningSpeed request: ") + error.what());
    }
  }

  void pollPlanningSpeed()
  {
    if (!speed_call_ || !speed_call_->done.load()) return;
    const auto call = speed_call_;
    speed_call_.reset();
    if (!preparing_movement_ || active_task_ == Task::NONE || expireTask()) return;
    const auto& response = call->service.response;
    if (!call->transported || !response.success ||
        !std::isfinite(response.max_speed) || response.max_speed <= 0 ||
        !std::isfinite(response.max_acceleration) || response.max_acceleration <= 0 ||
        !std::isfinite(response.max_jerk) || response.max_jerk <= 0)
    {
      abortActive(ERR_PRECHECK_FAILED, "PlanningSpeed failed: " +
        (call->transported ? response.message : std::string("service transport failed")));
      return;
    }
    ROS_INFO("Planner limits: speed=%g acceleration=%g jerk=%g clamped=%s; %s",
             response.max_speed, response.max_acceleration, response.max_jerk,
             response.clamped ? "true" : "false", response.message.c_str());
    startMovement();
  }

  void startMovement()
  {
    if (expireTask()) return;
    if (!ready() || !sdk_.hasGoalSubscriber() ||
        sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR ||
        (active_task_ == Task::GOTO && (!sdk_.hasFreshNavigationOdometry(config_.stream_timeout_s) || !sdk_.hasYawBackend())) ||
        (active_task_ == Task::RETURN_HOME && sdk_.droneState().returned))
    {
      abortActive(ERR_PRECHECK_FAILED, "Flight conditions changed during planning speed preparation");
      return;
    }
    preparing_movement_ = false;
    if (active_task_ == Task::RETURN_HOME)
    {
      return_goal_sequence_ = sdk_.goalSequence();
      command_stamp_ = sdk_.returnHome();
      ROS_INFO("Published cmd=3; waiting for post-command returned=false then returned=true");
      return;
    }
    // 侧飞需要先发送完整偏航设置；false 显式清除之前持续生效的覆盖。
    // 不同 topic 无端到端 ACK，发布顺序不证明实际航向已达到。
    sdk_.setYawOverride(yaw_enabled_, requested_yaw_);
    command_stamp_ = sdk_.resume();
    goto_dispatch_timer_.stop();
    goto_dispatch_timer_.setPeriod(ros::WallDuration(0.2));
    goto_dispatch_timer_.start();
  }

  void dispatchGoto(const ros::WallTimerEvent&)
  {
    if (expireTask() || active_task_ != Task::GOTO || goto_sent_)
    {
      return;
    }
    if (!ready() || !sdk_.hasGoalSubscriber() || !sdk_.hasFreshNavigationOdometry(config_.stream_timeout_s) || !sdk_.hasYawBackend() ||
        sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
    {
      goto_goal_.setAborted(makeResult<gotoResult>(false, ERR_PRECHECK_FAILED,
                                          "Goto conditions changed before goal dispatch; Continue was already forwarded"));
      active_task_ = Task::NONE;
      return;
    }
    command_stamp_ = sdk_.goTo(goto_target_[0], goto_target_[1], goto_target_[2]);
    goto_sent_ = true;
    last_reached_stamp_ = command_stamp_;
    last_goal_status_stamp_ = command_stamp_;
    saw_reached_reset_ = false;
    planner_reason_.clear();
    goto_feedback_.reason = "WAITING_FOR_REACHED_RESET";
  }

  void onStateUpdate()
  {
    if (expireTask()) return;
    const auto& command = sdk_.observedCommand();
    const unsigned expected = active_task_ == Task::TAKEOFF ? 1 : active_task_ == Task::LAND ? 2 :
                              active_task_ == Task::RETURN_HOME ? 3 : active_task_ == Task::GOTO ? 4 : 0;
    if (expected && command.header.stamp > command_stamp_ && command.cmd != expected)
    {
      abortActive(ERR_CANCELLED, "Tracking ended after an external control command");
      return;
    }
    if (preparing_movement_) return;
    if (active_task_ == Task::TAKEOFF)
    {
      updateTakeoff();
    }
    else if (active_task_ == Task::LAND)
    {
      updateLand();
    }
    else if (active_task_ == Task::GOTO)
    {
      updateGoto();
    }
    else if (active_task_ == Task::RETURN_HOME)
    {
      updateReturn();
    }
  }

  void updateTakeoff()
  {
    const auto& state = sdk_.droneState();
    if (!sdk_.connected() || state.header.stamp <= command_stamp_)
    {
      return;
    }
    if (state.tookoff)
    {
      takeoff_feedback_.phase = DONE;
      publishFeedback();
      takeoff_goal_.setSucceeded(makeResult<takeoffResult>(true, OK, "Controller reports takeoff complete"));
      active_task_ = Task::NONE;
      ROS_INFO("Takeoff succeeded from DroneState.tookoff");
      return;
    }
    // MAVROS 补充控制器丢失的 TAKEOFF 过渡态；完成仍只使用 tookoff。
    const auto& extended = sdk_.extendedState();
    const bool climbing = !state.landed ||
      (extended.header.stamp > command_stamp_ &&
       (extended.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_TAKEOFF ||
        extended.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR));
    takeoff_feedback_.phase = climbing ? CLIMBING : PRECHECK;
  }

  void updateLand()
  {
    const auto& state = sdk_.droneState();
    const auto& extended = sdk_.extendedState();
    if (!sdk_.connected() || !sdk_.hasExtendedState() || extended.header.stamp <= command_stamp_)
    {
      return;
    }
    // 原控制器把 LANDING/UNKNOWN 也映射为 landed=true，必须补查真实 ON_GROUND。
    if (state.header.stamp > command_stamp_ && state.landed &&
        extended.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND)
    {
      auto result = makeResult<landResult>(true, OK, "Controller and MAVROS confirm touchdown");
      land_feedback_.phase = disarmedAfter(command_stamp_) ? DISARMED : TOUCHDOWN;
      publishFeedback();
      land_goal_.setSucceeded(result);
      active_task_ = Task::NONE;
      ROS_INFO("Land succeeded from confirmed touchdown; disarmed=%s", land_feedback_.phase == DISARMED ? "true" : "false");
    }
    else if (extended.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR ||
             extended.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_LANDING)
    {
      // LANDING 只说明正在降落，不能据此生成触地检测或着地完成状态。
      land_feedback_.phase = DESCENDING;
    }
  }

  void updateReturn()
  {
    const auto& state = sdk_.droneState();
    if (state.header.stamp <= command_stamp_)
    {
      return;
    }
    // px4ctrl 可能保留 is_returned；新时间戳的 true 也可能沿用旧完成状态。
    // 先观察命令之后的 false，再接受时间更晚的 true；这仍不是命令 ACK。
    if (!state.returned)
    {
      return_pending_stamp_ = std::max(return_pending_stamp_, state.header.stamp);
      return_feedback_.phase = RETURNING;
      return;
    }
    const auto& extended = sdk_.extendedState();
    if (sdk_.goalSequence() <= return_goal_sequence_ || return_pending_stamp_.isZero() || state.header.stamp <= return_pending_stamp_ ||
        !sdk_.connected() || state.landed || extended.header.stamp <= command_stamp_ ||
        extended.landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
    {
      return;
    }
    return_feedback_.phase = RETURN_DONE;
    refreshReturnFeedback();
    publishFeedback();
    return_goal_.setSucceeded(makeResult<return_homeResult>(true, OK,
      "Controller reports return complete; no landing command was sent"));
    active_task_ = Task::NONE;
    ROS_INFO("Return succeeded from DroneState.returned; landing remains a separate action");
  }

  void refreshGotoFeedback()
  {
    const auto unknown = std::numeric_limits<float>::quiet_NaN();
    goto_feedback_.distance_total = unknown;
    goto_feedback_.distance_horizontal = unknown;
    const auto& odom = sdk_.navigationOdometry();
    if (sdk_.hasFreshNavigationOdometry(config_.stream_timeout_s))
    {
      const double dx = goto_target_[0] - odom.pose.pose.position.x;
      const double dy = goto_target_[1] - odom.pose.pose.position.y;
      const double dz = goto_target_[2] - odom.pose.pose.position.z;
      goto_feedback_.distance_horizontal = static_cast<float>(std::hypot(dx, dy));
      goto_feedback_.distance_total = static_cast<float>(std::hypot(std::hypot(dx, dy), dz));
    }
    // fusion_repub 只填 pose，其默认零 twist 不能作为速度证据；模长仍取 MAVROS。
    const auto& v = sdk_.odometry().twist.twist.linear;
    goto_feedback_.current_speed = sdk_.hasOdometry() &&
      std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)
      ? static_cast<float>(std::hypot(std::hypot(v.x, v.y), v.z)) : unknown;
  }

  void updateGotoReason()
  {
    // A clear occupancy check does not explain a pending arrival or reset.
    if (!planner_reason_.empty() && planner_reason_ != "GOAL_NOT_MARKED_OCCUPIED")
      goto_feedback_.reason = planner_reason_;
    else
      goto_feedback_.reason = saw_reached_reset_ ? "WAITING_FOR_REACHED" : "WAITING_FOR_REACHED_RESET";
  }

  void updateGoto()
  {
    if (!goto_sent_)
    {
      return;
    }
    const auto& state = sdk_.droneState();
    if (state.header.stamp <= last_reached_stamp_) return;
    last_reached_stamp_ = state.header.stamp;
    if (!sdk_.connected() || state.landed ||
        sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
    {
      saw_reached_reset_ = false;
      goto_feedback_.reason = "WAITING_FOR_AIRBORNE_CONTROLLER";
      return;
    }
    if (!state.reached) saw_reached_reset_ = true;
    if (!state.reached || !saw_reached_reset_)
    {
      updateGotoReason();
      return;
    }
    goto_feedback_.state = GOTO_DONE;
    goto_feedback_.reason = "REACHED";
    publishFeedback();
    goto_goal_.setSucceeded(makeResult<gotoResult>(true, OK, "Controller reports goal reached"));
    active_task_ = Task::NONE;
  }

  void onGoalStatus(const traj_utils::GoalStatus::ConstPtr& status)
  {
    if (active_task_ != Task::GOTO || !goto_sent_ || expireTask() ||
        status->header.stamp <= last_goal_status_stamp_ ||
        status->header.frame_id != config_.world_frame || status->reason == "NO_ACTIVE_GOAL") return;
    const std::array<double, 3> point{{status->goal.x, status->goal.y, status->goal.z}};
    for (std::size_t axis = 0; axis < point.size(); ++axis)
      if (!std::isfinite(point[axis]) || std::abs(point[axis] - goto_target_[axis]) > 1e-4) return;

    last_goal_status_stamp_ = status->header.stamp;
    planner_reason_ = status->reason;
    if (status->goal_unexecutable)
    {
      abortActive(ERR_PRECHECK_FAILED, "Planner reports goal unexecutable: " + planner_reason_);
      return;
    }
    updateGotoReason();
    publishFeedback();
  }

  void cancelTakeoff(TakeoffGoal goal)
  {
    if (active_task_ == Task::TAKEOFF && goal == takeoff_goal_)
    {
      const std::string message = "Takeoff tracking cancelled; aircraft control is unchanged";
      takeoff_goal_.setCanceled(makeResult<takeoffResult>(false, ERR_CANCELLED, message), message);
      preparing_movement_ = false;
      active_task_ = Task::NONE;
      ROS_INFO_STREAM(message);
    }
  }

  void cancelLand(LandGoal goal)
  {
    if (active_task_ == Task::LAND && goal == land_goal_)
    {
      const std::string message = "Land tracking cancelled; aircraft control is unchanged";
      land_goal_.setCanceled(makeResult<landResult>(false, ERR_CANCELLED, message), message);
      preparing_movement_ = false;
      active_task_ = Task::NONE;
      ROS_INFO_STREAM(message);
    }
  }

  void cancelGoto(GotoGoal goal)
  {
    if (active_task_ == Task::GOTO && goal == goto_goal_)
    {
      goto_dispatch_timer_.stop();
      const std::string message = "Goto tracking cancelled; previously forwarded aircraft commands are unchanged";
      goto_goal_.setCanceled(makeResult<gotoResult>(false, ERR_CANCELLED, message), message);
      preparing_movement_ = false;
      active_task_ = Task::NONE;
      ROS_INFO_STREAM(message);
    }
  }

  void cancelReturn(ReturnGoal goal)
  {
    if (active_task_ == Task::RETURN_HOME && goal == return_goal_)
    {
      const std::string message = "Return tracking cancelled; aircraft control is unchanged";
      return_goal_.setCanceled(makeResult<return_homeResult>(false, ERR_CANCELLED, message), message);
      preparing_movement_ = false;
      active_task_ = Task::NONE;
      ROS_INFO_STREAM(message);
    }
  }

  void publishFeedback()
  {
    if (active_task_ == Task::TAKEOFF)
    {
      takeoff_feedback_.current_altitude = sdk_.hasOdometry()
        ? static_cast<float>(sdk_.altitudeZ() - origin_z_)
        : std::numeric_limits<float>::quiet_NaN();
      takeoff_goal_.publishFeedback(takeoff_feedback_);
    }
    else if (active_task_ == Task::LAND)
    {
      // 高度不可用时保留 NaN，不能把本地坐标 z 当成离地测距，也不能伪造为 0。
      land_feedback_.height = sdk_.groundClearance();
      land_goal_.publishFeedback(land_feedback_);
    }
    else if (active_task_ == Task::GOTO)
    {
      refreshGotoFeedback();
      goto_goal_.publishFeedback(goto_feedback_);
    }
    else if (active_task_ == Task::RETURN_HOME)
    {
      refreshReturnFeedback();
      return_goal_.publishFeedback(return_feedback_);
    }
  }

  void onTimer(const ros::WallTimerEvent&)
  {
    expireTask();
    pollPlanningSpeed();
    publishFeedback();
  }

  void refreshReturnFeedback()
  {
    return_feedback_.distance_to_home = std::numeric_limits<float>::quiet_NaN();
    // 只使用本次返航之后观察到的目标；没有请求 ID，不能当严格目标 ACK。
    if (sdk_.goalSequence() <= return_goal_sequence_ || !sdk_.hasNavigationOdometry()) return;
    const auto& p = sdk_.navigationOdometry().pose.pose.position;
    const auto& home = sdk_.observedGoal().goal;
    return_feedback_.distance_to_home = std::hypot(std::hypot(home[0] - p.x, home[1] - p.y), home[2] - p.z);
  }

  void abortActive(ErrorCode code, const std::string& reason)
  {
    preparing_movement_ = false;
    goto_dispatch_timer_.stop();
    switch (active_task_)
    {
      case Task::TAKEOFF: takeoff_goal_.setAborted(makeResult<takeoffResult>(false, code, reason)); break;
      case Task::LAND: land_goal_.setAborted(makeResult<landResult>(false, code, reason)); break;
      case Task::GOTO: goto_goal_.setAborted(makeResult<gotoResult>(false, code, reason)); break;
      case Task::RETURN_HOME: return_goal_.setAborted(makeResult<return_homeResult>(false, code, reason)); break;
      case Task::NONE: break;
    }
    active_task_ = Task::NONE;
  }

  bool expireTask()
  {
    if (active_task_ == Task::NONE || !deadline_.expired()) return false;
    abortActive(ERR_TIMEOUT, "Tracking deadline exceeded; forwarded aircraft commands remain unchanged");
    return true;
  }

  bool onEmergency(EmergencyCmd::Request& req, EmergencyCmd::Response& res)
  {
    if (req.cmd < 1 || req.cmd > 3)
      res = makeResult<EmergencyCmd::Response>(false, ERR_PARAM_INVALID, "cmd must be 1, 2 or 3");
    else if (!ready() || !sdk_.hasNavigationOdometry() ||
             sdk_.extendedState().landed_state != mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
      res = makeResult<EmergencyCmd::Response>(false, ERR_PRECHECK_FAILED, "Require connected airborne backend and valid navigation pose");
    else if (!sdk_.hasTrajectory() || sdk_.goalSequence() == 0 || (req.cmd == 3 && !sdk_.hasGoalSubscriber()))
      res = makeResult<EmergencyCmd::Response>(false, ERR_NOT_SUPPORTED, "Native position hold/resume requires an observed goal and planner trajectory");
    else
    {
      abortActive(ERR_CANCELLED, "Tracking superseded by explicit emergency service command");
      if (req.cmd == 3) sdk_.resume(); else sdk_.hold();
      res = makeResult<EmergencyCmd::Response>(true, OK,
        req.cmd == 3 ? "cmd=4 forwarded; Continue at current position, not previous route" :
                       "cmd=5 forwarded; native position hold, no motor stop; no execution ACK");
    }
    return true;
  }

  void publishFlightState(const ros::WallTimerEvent&)
  {
    if (!sdk_.hasDroneState() || !sdk_.connected() || !sdk_.hasExtendedState() ||
        sdk_.droneState().header.stamp.isZero() || sdk_.extendedState().header.stamp.isZero()) return;
    const auto& state = sdk_.droneState();
    const auto landed = sdk_.extendedState().landed_state;
    const auto command = sdk_.observedCommand().cmd;
    FlightState out;
    out.header.stamp = std::min(state.header.stamp, sdk_.extendedState().header.stamp);
    // 原枚举没有 UNKNOWN。无充分依据时停止发布，不伪造 IDLE/AVOIDING。
    if (active_task_ == Task::TAKEOFF && takeoff_feedback_.phase == PRECHECK) out.state = 1;
    else if (landed == mavros_msgs::ExtendedState::LANDED_STATE_TAKEOFF) out.state = 2;
    else if (landed == mavros_msgs::ExtendedState::LANDED_STATE_LANDING) out.state = 7;
    else if (landed == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND)
      out.state = was_airborne_ || command == 2 ? 8 : 0;
    else if (landed == mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR)
    {
      was_airborne_ = true;
      if (command == 2 || active_task_ == Task::LAND) out.state = 7;
      else if (active_task_ == Task::GOTO) out.state = 4;
      else if (active_task_ == Task::RETURN_HOME) out.state = 6;
      else if (active_task_ == Task::TAKEOFF) out.state = 2;
      else if (state.returned || state.reached || state.tookoff) out.state = 3;
      else if (command == 5 && sdk_.hasTrajectory() && sdk_.goalSequence()) out.state = 3;
      else if (command == 3 || active_task_ == Task::RETURN_HOME) out.state = 6;
      else if (active_task_ == Task::TAKEOFF || command == 1) out.state = 2;
      else if (sdk_.goalSequence() && sdk_.hasTrajectory()) out.state = 4;
      else return;
    }
    else return;
    flight_state_pub_.publish(out);
  }

  TaskDeadline deadline_;
  ros::ServiceServer emergency_service_;
  ros::Publisher flight_state_pub_;
  ros::WallTimer flight_state_timer_, deadline_timer_;
  std::uint64_t return_goal_sequence_{0};
  std::shared_ptr<SpeedCall> speed_call_;
  bool preparing_movement_{false};
  bool yaw_enabled_{false};
  double requested_yaw_{0.0};
  bool was_airborne_{false};
  Config config_;
  ControlSdk sdk_;
  TakeoffServer takeoff_server_;
  LandServer land_server_;
  GotoServer goto_server_;
  ReturnServer return_server_;
  ros::WallTimer feedback_timer_;
  ros::WallTimer goto_dispatch_timer_;
  TakeoffGoal takeoff_goal_;
  LandGoal land_goal_;
  GotoGoal goto_goal_;
  ReturnGoal return_goal_;
  takeoffFeedback takeoff_feedback_;
  landFeedback land_feedback_;
  gotoFeedback goto_feedback_;
  return_homeFeedback return_feedback_;
  ros::Time return_pending_stamp_;
  std::array<float, 3> goto_target_{};
  ros::Subscriber goal_status_sub_;
  bool goto_sent_{false};
  bool saw_reached_reset_{false};
  ros::Time last_reached_stamp_, last_goal_status_stamp_;
  std::string planner_reason_;
  ros::Time command_stamp_;
  double origin_z_{0.0};
  Task active_task_{Task::NONE};
};
}  // namespace spikive_control_sdk

int main(int argc, char** argv)
{
  ros::init(argc, argv, "spikive_flight_node");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  try
  {
    const auto config = spikive_control_sdk::Config::load(private_nh);
    spikive_control_sdk::FlightControlNode node(nh, config);
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM("Cannot start flight SDK: " << error.what());
    return 1;
  }
  return 0;
}
