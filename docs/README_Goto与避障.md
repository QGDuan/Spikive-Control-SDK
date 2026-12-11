# Goto 与运行时避障接口

本版使用 Planner 提交 [7f5f538](https://github.com/lxcnet4221/Spikive-Planner/commit/7f5f538054bba8bd89e59954ffeeec16ac315b6b) 的 traj_utils 消息和服务。在同一 Catkin 工作区重编 SDK 和使用 gotoAction 的原生客户端，重新 source 后启动。gotoFeedback 新增 string reason，相应的 ROS1 消息 MD5 已变化。

## Goto

准入检查包括空中状态及有效的同源导航里程计。SDK 先设置可选速度与偏航覆盖，再发 Continue，等待 0.2 秒后发布 GoalSet。从实际发布 GoalSet 的时刻起，SDK 依次接受同一飞机的两条 DroneState：先 reached=false，后 reached=true。两条时间戳均须晚于发布时刻且严格递增。控制器负责判断到点，普通模式使用 XYZ 距离，地形模式 1/2 使用 XY 距离。

| Feedback | 含义 |
|---|---|
| state=1，PREPARING_GOAL | 已接受请求，正在准备下发 |
| WAITING_FOR_REACHED_RESET | 等待下发后的第一条 reached=false |
| WAITING_FOR_REACHED | 已观察到 false，等待更新的 true |
| Planner 原始原因 | 例如 WAITING_FOR_ODOMETRY、WAITING_FOR_RESUME_ACK、MAP_STALE |
| state=3，REACHED | 已收到控制器到达回报 |

距离取自导航里程计，速度取自 MAVROS。导航位置无效或时间戳停止推进超过 status/stream_timeout_s（默认 1 秒）时，距离反馈为 NaN。取消只结束跟踪；timeout 按请求执行，0 表示持续等待。

SDK 按 topics/goal_status 订阅诊断，默认 /drone_<id>_planning/goal_status。匹配条件为目标下发后的时间戳、配置的 world frame，以及三个坐标轴各自误差不超过 0.0001 m。goal_unexecutable=true 会立即结束本次跟踪，Result.error_code=12，message 带后端 reason。默认的未标记占据状态继续显示 reached 等待原因。诊断未发布时，控制器仍可独立报告到达。

DroneState 和 GoalStatus 都没有请求编号。连续下发相同目标，或新目标已在控制器阈值内，可能始终观察不到 false，此时维持等待，直到超时或取消。同坐标的多个请求无法严格区分；Planner 改写有效目标坐标后，对应诊断也可能无法匹配。

## 配置服务和障碍事件

主 launch 默认启动 spikive_obstacle_node；独立启动使用 obstacle.launch。control_sdk.yaml 的 obstacle 段配置 SDK 服务名、后端服务名和事件输入输出。后端地址默认按 drone_id 生成。每个服务提供查询和设置，响应包含后端实际生效值和业务结果。后端不可连通时 ROS 调用失败。

~~~bash
rosservice call /nav/config/reach_distance '{set_distance: false, reach_dist: 0}'
rosservice call /nav/config/obstacle_clearance '{set_distance: false, clearance: 0}'
rosservice call /nav/config/obstacle_policy "{set_policy: false, policy: ''}"
rostopic echo /nav/data/obstacle
~~~

以下为隔离环境设置示例。到点阈值立即作用于当前目标；调整净距会触发后端膨胀地图重建和轨迹复查；stop 表示遇障制动或保持，avoid 表示选择绕行策略。具体执行状态见事件。

~~~bash
rosservice call /nav/config/reach_distance '{set_distance: true, reach_dist: 0.4}'
rosservice call /nav/config/obstacle_clearance '{set_distance: true, clearance: 0.5}'
rosservice call /nav/config/obstacle_policy "{set_policy: true, policy: 'stop'}"
rosservice call /nav/config/obstacle_policy "{set_policy: true, policy: 'avoid'}"
~~~

/nav/data/obstacle 原样转发 traj_utils/ObstacleEvent，动作有 AVOID、BRAKE、HOLD、CLEARED。消息包含源 Header、event_id、地图与里程计时刻、阻塞点及十个扇区。扇区点位采用仅随 yaw 旋转的 FLU 坐标系；事件按源发布，晚订阅从下一条事件开始接收。

C++ ControlSdk 提供 queryReachDistance/setReachDistance、queryObstacleClearance/setObstacleClearance、queryObstaclePolicy/setObstaclePolicy。方法返回 ROS 传输结果，response.success 和 message 表示后端处理结果。
