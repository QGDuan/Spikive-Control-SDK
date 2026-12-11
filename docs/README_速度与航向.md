# SDK → Planner 运行时调速与偏航覆盖

当前 SDK 使用 `traj_utils/PlanningSpeed` 和 `traj_utils/YawOverride`，编译工作区需要提供含这两个定义的新版 `traj_utils`。Goto Feedback 新增 reason。

## 字段映射

| SDK 请求 | 后端接口 | 行为 |
| --- | --- | --- |
| Goto / Return 的 speed>0 | `/drone_{id}_ego_planner_node/planning_speed`，`traj_utils/PlanningSpeed` | 设置持续生效的规划速度上限，单位 m/s，检查服务响应后继续派发移动命令 |
| speed<=0 | 沿用当前规划上限 | 直接进入移动准备 |
| Goto 的 yaw_enable=true | `/drone_{id}_control/yaw_override`，`traj_utils/YawOverride` | 移动前发布 `{enabled: true, yaw: 请求值}`，在飞行过程中保持指定绝对航向，用于侧飞 |
| Goto 的 yaw_enable=false | 同一偏航话题 | 移动前显式发布 `{enabled: false, yaw: 0}`，交还给 Planner 的新鲜轨迹航向 |
| Return | FlightManager 的 cmd=3 | 仅设置可选速度，沿用后端当前航向策略 |

Yaw 为 Planner 本地 ENU 绝对弧度，0 朝 +X，π/2 朝 +Y。SDK 原样转发角度，后端执行归一化和角速度控制。导航目标与里程计使用现有 world，坐标对齐由原系统负责。

## 执行顺序

```mermaid
flowchart TD
  A[校验请求和飞行条件] --> B{speed 大于 0}
  B -->|是| C[异步调用 PlanningSpeed]
  C --> D{传输和业务成功且返回上限有效}
  D -->|否| E[Action 失败 error12]
  D -->|是| F[再次检查飞行条件]
  B -->|否| F
  F --> G{任务类型}
  G -->|Goto| H[发布 YawOverride 启用或关闭]
  H --> I[Continue cmd4]
  I --> J[等待 0.2 秒后发送 GoalSet]
  J --> K[控制器在下发后依次报告 reached=false 和 true]
  K --> L[Goto 位置到达成功]
  G -->|Return| M[cmd3 与原有返航跟踪]
```

偏航发布先于 Continue 和最终目标。跨话题发布只有本地调用顺序，后端缺少偏航接收和执行 ACK。0.2 秒沿用既有 Continue/目标协议。Goto 成功表示控制器报告位置到达，实际航向需单独观察。

## 速度服务

请求字段为 `bool set_speed` 和 `float64 max_speed`。查询用 `set_speed=false`。设置时后端将有限值限幅到 [0.2, 5.0] m/s，并按相对启动速度的比例调整最大加速度和 jerk。新上限从下一轮规划起使用，重启 Planner 后读取启动配置。

响应包含 `success`、`clamped`、`message`、`max_speed`、`max_acceleration`、`max_jerk`。SDK 保留后端实际返回值，并在 Action 日志记录生效上限和限幅说明。服务传输失败、业务失败或返回非有限/非正上限，Action 以 error_code=12 结束。

飞行回调使用独立工作线程调用服务，普通 ROS 状态和 Action 回调保持单线程。timeout 从接受任务起计时，包含服务等待，0 表示不限时。等待期间可以处理取消、超时及 Emergency。

ROS1 已提交的服务调用可能在 Action 结束后继续执行，后端速度上限也可能随晚到请求改变。SDK 会丢弃已结束任务的响应。每个飞行节点最多保留一个在途速度请求，在它返回前，后续 Goto/Return 返回忙 error_code=21。Takeoff/Land 按现有飞行任务槽准入。

## C++ 调用

`ControlSdk` 提供以下方法，速度方法为同步调用，调用方需要自行安排执行线程。

```cpp
traj_utils::PlanningSpeed::Response response;
const bool transported = sdk.queryPlanningSpeed(response);
// transported 为传输结果，response.success 为 Planner 业务结果。
sdk.setPlanningSpeed(1.5, response);
sdk.setYawOverride(true, 1.5707963);
sdk.setYawOverride(false, 0.0);
```

`setPlanningSpeed` 要求有限正值，其他值抛出 `std::invalid_argument`。`setYawOverride` 启用时要求有限角度，关闭时发送 yaw=0。

## 状态与边界

- 正 speed 需要速度服务，所有 Goto 均需要 YawOverride 订阅者，缺接口返回 error_code=20。参数非法返回 19。
- Goto 使用下发后的 reached=false→true。反馈 state=1 表示跟踪，state=3 表示到达。参见 [Goto 与避障接口](README_Goto与避障.md)。
- 偏航覆盖持续生效，下一次 Goto 的 yaw_enable=false 会显式关闭。Goto 成功、取消和超时后，已发送的覆盖与规划速度继续由后端保留。
- 取消和超时结束 Action 跟踪，并撤销尚未触发的延时 GoalSet。已发送的控制命令由原后端继续处理。
- Return 目标归 FlightManager，成功后按现有业务流程安排后续操作。Return 继承当前偏航策略。
- 控制器受自动档、RC、OFFBOARD、解锁和反馈有效性等条件约束。实际侧飞和朝向效果需要通过里程计或实机验收。

## 配置与命令行

配置采用 `services/planning_speed` 和 `topics/yaw_override`，空字符串按 drone_id 生成默认名称。详见 [control_sdk.yaml](../config/control_sdk.yaml)。

```bash
roslaunch spikive_control_sdk spikive_control_sdk.launch drone_id:=2
rosservice call /drone_2_ego_planner_node/planning_speed '{set_speed: false, max_speed: 0}'
```

飞机已起飞且目标确认可达后，按实际 world 目标填写请求。以下 Goto 设置速度上限 1 m/s，并在移动前设置朝向 +Y。

```bash
rostopic pub -1 /nav/flight/goto/goal spikive_control_sdk/gotoActionGoal '{goal: {position: [1, 0, 1], speed: 1, yaw: 1.5707963, yaw_enable: true, timeout: 60}}'
```

分别在其他终端监控 Action、覆盖命令和实际姿态。

```bash
rostopic echo /nav/flight/goto/feedback
rostopic echo /nav/flight/goto/result
rostopic echo /drone_2_control/yaw_override
rostopic echo /mavros/local_position/odom/pose/pose/orientation
```

返航设置规划上限 0.8 m/s。

```bash
rostopic pub -1 /nav/flight/return_home/goal spikive_control_sdk/return_homeActionGoal '{goal: {speed: 0.8, timeout: 60}}'
```

## 本地验证

`sdk_integration.test` 使用真实 `traj_utils` 消息定义与隔离假后端，覆盖速度响应、限幅、失败、延迟、取消、超时、Emergency，以及移动前偏航启用/关闭和位置到达。

独立脚本使用真实 px4ctrl 和模拟 MAVROS/里程计，检查到点前偏航控制、位置独立完成、关闭后恢复新鲜 Planner 航向及取消后覆盖保留。在包含新版 drone_control 的本地工作区执行。脚本自建 11341 端口 master，进程退出时回收。

```bash
python3 "$(rospack find spikive_control_sdk)/test/sdk_px4ctrl_yaw_test.py"
```

实际飞行与实际航向达到的验证留待机载验收。
