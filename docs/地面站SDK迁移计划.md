# 地面站 SDK 迁移计划

2026-11-30 修订。本文承接此前评审的两阶段迁移计划。阶段一已完成本地实现，待实机手动验收。阶段二待实施。十项业务的目标时序、返回语义及周期边界见[接口业务设计](地面站SDK接口业务设计.md)。

## 目标与约束

以 SDK 和前端解耦为第一准则。第三方可以独立使用 SDK 发起相同请求、判断进度并取得结果。沿用已有公开端点；遇到现有 SDK 无法完整覆盖的业务，先确认是否开发新接口。新设计应注明实现语言及原因。

## 阶段一　清理旧协议，完善运维与录包幂等

- Manager 保留 `/drone_{id}_manage_launch` 和 `/drone_{id}_auto_manager_status`。删除旧命令主题、专用队列、回显、Command.msg 和 AutoManager.command，以及前端 ACK 依赖。用干净 Catkin 工作区编译，说明 ROS1 消息 MD5 变化和原生订阅者重编要求。
- Python 改动集中在服务准入与重复请求反馈。All 和单项分别核对进程归属、依赖和停止联锁。相同请求返回对应阶段，相反操作返回冲突。
- 清理官方地面站遗留的 bag_record_start、bag_record_stop、bag_record_status 配置与解析。C++ Record 统一承接启停；区分启动、录制、关闭、合并、成功及保存失败，重复请求沿用同一会话。保留 goal_id 回执和会话恢复。
- 验收服务握手、依赖拒绝、解锁保护、外部节点保护、旧订阅消失、录包重连恢复。通过后单独提交本阶段。

### 阶段一实机手动验收

使用同版 SDK、Bridge 和 Web。在 ROS 终端 source 新工作区，将示例编号 2 换成目标飞机。先核对 `rossrv show spikive_control_sdk/ManageLaunch` 有响应字段 `state`，`rosmsg show spikive_control_sdk/RecordResult` 有 `state` 和 `target`。

1. 连接卡片，核对 Drone ID 与状态灯。后台空闲时并发启动两次，一次返回 `starting`，首次调用最终返回 `ready`；完成后再启动返回 `ready`。关闭时按相同方式验证 `stopping/stopped`。在实际停机前确认飞机已上锁。

   ```bash
   S=/drone_2_manage_launch
   rosservice call "$S" "All" 1 &
   rosservice call "$S" "All" 1
   wait
   rosservice call "$S" "All" 1

   rosservice call "$S" "All" 2 &
   rosservice call "$S" "All" 2
   wait
   rosservice call "$S" "All" 2
   ```

2. 整组已停时，单独启动有依赖的项，例如 `rosservice call "$S" Planner 1`。核对 `unready_dependencies`，再从 Web 启动整组。单独关闭 Planner 后核对其依赖仍在运行。
3. 在一个终端监听 `rostopic echo /nav/map/record/result`。另一个终端运行以下命令，每次生成独立 Goal ID，同一轮使用同一文件名。第一次开始返回 `recording`；重复开始返回同一 `target`，录制期间刷新地面站仍应显示 Recording。将开始请求中的文件名改为其他值会收到 `conflict`。

   ```bash
   BAG=phase1_$(date +%Y%m%d_%H%M%S)
   record_start() {
     rostopic pub -1 /nav/map/record/goal spikive_control_sdk/RecordActionGoal \
       "{goal_id: {id: 'start-$(date +%s%N)'}, goal: {cmd: 1, bag_name: '$BAG', topics: ['/mavros/state']}}"
   }
   record_stop() {
     rostopic pub -1 /nav/map/record/goal spikive_control_sdk/RecordActionGoal \
       "{goal_id: {id: 'stop-$(date +%s%N)'}, goal: {cmd: 2}}"
   }
   record_start
   record_start
   # 在地面站刷新并确认 Recording 后继续
   record_stop
   record_stop
   ```

4. 停止期间的重复请求可返回 `closing` 或 `merging`。保存后的重复请求应返回 `saved` 和同一绝对路径。在 SDK 主机上对该路径执行 `rosbag info`，核对只有一个最终 bag。再用地面站操作一次录制、保存和后端停止，检查反馈和卡片状态。

## 阶段二　飞行业务和里程计使用 SDK

- 起飞、降落、返航分别接入已有 C++ Action。默认 timeout=0，起飞 target_altitude=0，返航 speed=0。扩展 SDK 准入逻辑，使相同任务、其他任务冲突、本轮已完成和原本已在目标状态可区分；保留现有飞行状态的完成判据。
- Continue 通过 EmergencyCmd 的 RESUME 调用，成功提示为已转发。Spikive Publish Pose 通过 Goto 提交一次 world 坐标目标，speed=0、yaw_enable=false、timeout=0。反馈按飞机、连接与 Goal ID 匹配，断线时提示结果未知。
- 建图打点的位置来源与卡片经纬高读数改用 /nav/data/odom。按 Bridge 会话关联飞机，切换或重连时清除旧样本。保留现有航点写入入口。
- 保留组合 Stop 与项目重定位 Loc / Est-Loc 的执行逻辑，并回归测试。前者缺航线终止结果，后者缺项目到 PCD 路径的映射。
- 在仿真 ROS 和模拟 Bridge 上验证任务反馈、拒绝、失联、交叉 Goal 回执、坐标转换失败，以及两架飞机的同名里程计隔离。更新 SDK 使用文档和前端功能映射后提交本阶段。

## 两阶段共同的幂等验收

直接从一个 SDK 客户端连续或并发发送请求，绕过地面站防重复点击。对业务设计第 1 至 7 项，分别覆盖首次、执行中重复、完成后重复、开启新周期四种情形。Action 使用不同 Goal ID，分别检查每次返回的状态和底层命令、进程、文件创建或保存的次数。

额外覆盖录包参数冲突、合并失败后的重复结束、超时后底层任务仍活跃、降落后再次起飞、离开返航位置后的新返航。通过标准是同一周期单次副作用、各次反馈符合实际状态，新周期可合法执行。
