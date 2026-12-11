# Spikive-Control-SDK

ROS1 Noetic SDK，负责已有命令转发、状态监视和数据整理。当前版本 **1.8.0**，包含 Goto/Return 规划速度服务与 Goto 移动前 yaw 覆盖，支持指定航向侧飞。Goto Feedback 增加 reason，原生 Action 客户端需同步重编译，提供一阶段接口、二阶段 1～4 项，并保留 Land。接口依据见 [V1.4 规范](docs/specs/ROS接口规范V1.4.pdf) 和 [阶段附件](docs/specs/接口优先级V1.1_20261102.pdf)。

| 节点 | 功能 | 对应后端 |
| --- | --- | --- |
| `node_manager.py` | 整套与单项启停、依赖就绪检查、进程回收和状态上报 | 机型 YAML 中配置的启动项 |
| `spikive_flight_node` | Takeoff / Goto / Return / Land、Emergency、FlightState | Planner、FlightManager、px4ctrl、MAVROS 状态 |
| `spikive_obstacle_node` | 到点阈值、障碍净距、避障策略与障碍事件 | px4ctrl 与 Planner |
| `spikive_localization_node` | LoadMap、Relocalize、定位状态 | SLAM global_match |
| `spikive_map_record_node` | 独立 rosbag 录制；命令行指定 topics，停止后保存 | SDK 管理的 ROS 原生 Recorder |
| `spikive_post_process_node` | 读取已关闭 bag 的 registered cloud，全量拼接导出 PCD | SDK 原生 rosbag + PCL |
| `spikive_data_mapping_node` | Odometry / PointCloud 原样映射、可视化点云抽稀 | SLAM fusion_repub |
| `spikive_status_node` | 2 Hz 组件健康状态、latched 版本状态 | MAVROS、MID360、SLAM、Manager、部署清单 |

```bash
roslaunch spikive_control_sdk spikive_control_sdk.launch drone_id:=2
```

`drone_id` 默认 1，须与现有后端一致。各节点也可分别用 `flight.launch`、`localization.launch`、`map_record.launch`、`post_process.launch`、`data_mapping.launch`、`status.launch`、`obstacle.launch` 启动；总 launch 支持 `enable_<模块>:=false`。Manager 默认关闭。原机载入口切换到 SDK Manager 时，使用 `enable_manager:=true` 并移除原 `astro_manager` 启动命令。

当前 Goto 到点规则、客户端升级和避障服务调用见 [Goto 与避障接口](docs/README_Goto与避障.md)。

### 健康与版本状态

`/nav/status/health`（`HealthStatus`）以 2 Hz 发布。字段 `flight_controller`、`mid360_cloud`、`slam_odometry`、`rc_input` 共用 UNKNOWN=0、OK=1、WARN=2、ERROR=3、DISABLED=4。

| 字段 | 默认判定 |
| --- | --- |
| flight_controller | MAVROS 连接状态超时 3 s 或显式断连为 ERROR。检查 SYS_STATUS 同时存在且启用的主陀螺仪、加速度计、磁力计、气压计健康位，失败为 ERROR。仅 SYS_STATUS 过期为 WARN。 |
| mid360_cloud | `/livox/lidar` 的 CustomMsg 断流 1 s 为 ERROR，持续 2 s 低于 7 Hz 或每帧少于 10000 点为 WARN。 |
| slam_odometry | 复用 `topics/navigation_odometry` 和 `frames/world`。断流 1 s、位姿无效或时间戳 1 s 无进展为 ERROR，持续低频为 WARN。Manager 成功停止 LIO 后为 DISABLED，有效外部里程计重新推进时恢复监控。独立运行可在 YAML 设置 `status/slam_expected`。 |
| rc_input | 飞控掉线或状态过期时 UNKNOWN。存在有效 PWM 通道时 OK，超时 1 s、空通道或所有通道无效时 ERROR。 |

超时和频率使用单调时钟，首帧等待期间为 UNKNOWN。配置见 `config/control_sdk.yaml` 的 `status` 段。

`/nav/status/version`（`VersionStatus`）启动即发布，采用 latched，只在字段变化时更新。SDK 版本来自构建时 package.xml，PX4 版本来自 MAVROS 的 vehicle_info_get 有效位和软件版本。飞控断连后恢复 unknown，重连重新查询。Planner 和 SLAM 版本通过 `status/planner_manifest`、`status/slam_manifest` 指定构建产物清单。

清单为一行 `<完整 Git 提交号> <产物 SHA256> <产物绝对路径>`，在确认源归档与构建产物的关联后随部署生成。SDK 启动时核验指定产物的 SHA256，清单缺失、格式无效或哈希不匹配时上报 unknown。切换部署产物后同步更新清单并重启状态节点。

```bash
rostopic echo /nav/status/health
rostopic echo -n1 /nav/status/version
```

### Manager 启停接口

Orin 使用 MID360。GNOME 登录后自动执行 `/home/colman/start_up.sh`，手动运行同一脚本即可。开机项集中在 `start_items()`，每项占一行。默认启动 MAVROS 和 Livox 的 `msg_MID360s.launch`，两项在地面站停止算法后继续运行。注释对应的 `boot_driver` 行可将该驱动交给地面站启停。

独立启动 Manager 可执行 `roslaunch spikive_control_sdk manager.launch drone_id:=2`。MID360 启动项和依赖见 [launch_config.yaml](config/manager/launch_config.yaml)。使用开机脚本时，各项输出在同一个终端窗口的独立标签中显示。算法标签跟随日志，启停操作在地面站进行。

地面站和第三方客户端通过同步服务 `/drone_{id}_manage_launch` 调用 `All` 或配置中的单项名称。START=1，STOP=2。运行状态由 `/drone_{id}_auto_manager_status` 发布。首次调用等待操作结束，重复请求按下表处理。

| 响应 state | 客户端行为 |
| --- | --- |
| `starting` / `stopping` | 同一项的同向操作执行中，success=true。继续观察状态，首次请求仍将收到最终结果 |
| `ready` / `stopped` | 目标已达成，success=true。地面站收到 stopped 后清理运行界面 |
| `conflict` | 另一项或相反方向正在执行，success=false |
| `rejected` / `failed` / `unknown` | 查看 message 和 unready_dependencies。分别表示准入拒绝、执行失败、准入时无法读取 ROS 节点注册表 |

**ROS1 升级**　删除了 `Command.msg` 和 `AutoManager.command`，并扩展了 `ManageLaunch` 响应和 `Record` 结果。AutoManager、ManageLaunch、RecordResult 及包含该结果的 Action 类型的 MD5 已改变。用同一版源码在干净 Catkin 工作区重编 SDK 和引用这些类型的原生客户端，重新 source 工作区并重启节点、Bridge 与地面站。录包 Goal 的字段和主题保持兼容。

```bash
# operation=1 启动 Planner，operation=2 只关闭 Planner
rosservice call /drone_2_manage_launch "{launch_name: 'All', operation: 1}"
rosservice call /drone_2_manage_launch "{launch_name: 'All', operation: 2}"
rosservice call /drone_2_manage_launch "{launch_name: 'Planner', operation: 1}"
rosservice call /drone_2_manage_launch "{launch_name: 'Planner', operation: 2}"
```

- `launch_name` 取当前 YAML 中的启动项名，区分大小写。启动前检查全部直接依赖；依赖未就绪时返回 `success=false` 和 `unready_dependencies`。启动成功表示目标节点已注册并经过配置的就绪延时。
- 关闭只清理目标进程组，返回前检查目标节点退出。上游和下游继续运行。对本 Manager 已启动的就绪项重复启动或对已停止项重复关闭，可返回成功。其他进程持有同名节点时返回失败及原因。
- 单项与整套操作串行。新鲜的 `/mavros/state` 为 armed 时拒绝操作。状态缺失或超过 3 秒时，实际关闭进程仍需等待新鲜状态。若目标已经没有受管进程组和注册节点，重复停止可直接确认 stopped。
- 部分运行时 `mode=partial`、`is_active=false`。整套启动可补齐缺项，整套停止会按逆序回收 Manager 持有的启动项。

- [v1.6 同事交接入口](docs/交接说明_V1.6.md)
- [v1.6 开发记录](docs/开发记录_V1.6.md)
- [地面站前后端交互合同](docs/地面站交互_V1.6.md)
- [录包与 PCD 导出快速教程](docs/ROS录包与PCD导出快速教程.md)
- [独立录包：话题列表与命令行测试](docs/README_录包.md)
- [点云后处理与 PCD 导出](docs/README_点云后处理.md)
- [v1.5 历史安装包说明](docs/README_V1.5_安装.md)
- [最简命令与 rostopic 监控](docs/README_命令行测试.md)
- [V1.4 范围、接口差异与验证](docs/README_V1.4_实现与验证.md)
- [中文开发逻辑与模块对应](docs/开发逻辑.md)
- [定位流程与坐标定义](docs/README_定位与点云加载.md)
- [数据映射与可视化点云配置](docs/README_数据映射.md)
- [新版 Planner 运行时调速与偏航覆盖](docs/README_速度与航向.md)
- [开发 Skill](skills/spikive-control-sdk/SKILL.md)；[V1.2 历史评审](docs/ROS接口规范V1.2_第3章评审.md)

`target_altitude=0` 使用原生起飞高度，正的非零高度返回 20。Goto/Return 的正 `speed` 通过 `traj_utils/PlanningSpeed` 设置持续生效的规划上限，`speed<=0` 沿用当前上限。Goto 在移动前通过 `traj_utils/YawOverride` 设置或显式关闭偏航覆盖，成功依据为下发后控制器 reached 的 false→true，实际航向完成情况尚未确认。接口缺失返回 20。`timeout>0` 生效，0 不限时，服务等待包含在时限内。取消或超时会结束跟踪，后端保留已收到的速度和 yaw 设置。

编译需要提供新版 `traj_utils` 的 `PlanningSpeed.srv` 与 `YawOverride.msg`。速度服务配置为 `services/planning_speed`，偏航话题为 `topics/yaw_override`，默认按 drone_id 生成。

**坐标与数据**：初值/Goto 使用原生 world，导航里程计保持 world/body；既有匹配结果 map→world 保留。数据映射保留 Header（含 seq）、协方差、twist、点字段及源采样时间；不补算、不换轴。上报随源消息触发，负载过高时仍受 ROS 队列约束。

`data_mapping` 已整合原 `visual_pointcloud_node` 逻辑，额外发布 `/nav/data/visual_pointcloud`，默认均匀保留 10% 的完整点记录。比例和开关见 `config/control_sdk.yaml` 的 `visual_pointcloud`；原 `/nav/data/pointcloud` 仍保留完整点云。

**升级**：V1.4 修改四个飞行 Action 的字段和阶段编号，旧客户端必须重新编译。C++ 定位库独立为 `spikive_localization_sdk`；原单节点拆为上表五节点，私有参数路径随节点名改变。LoadMap/Relocalize 字段保持不变。二阶段后处理中的 `post_process` 已作为独立节点提供，三阶段配置仍不在本轮范围。

1.5.0 正式包含 1.4.1 接入的速度/yaw 功能，与 1.4.0/1.4.1 的消息定义一致；重编译 SDK 节点并部署带 max_vel/yaw_override 接口的新后端即可。SDK 不替换 Planner 源码，也不接管 MAVROS setpoint。

1.6.0 按新要求将 Record 改为 SDK 自行管理 `rosbag::Recorder`，不再调用 SLAM 录包后端。`Record.action` 新增 `string[] topics`，开始命令可以显式覆盖录制话题，留空时使用 YAML 配置的默认清单。停止只操作本 SDK 的当前录制。**Record 消息 MD5 已变化，SDK 和录包客户端必须一起重新编译、重新 source 工作区。旧 v1.5 安装包不支持此字段。** 四个飞行 Action 和定位消息未变，使用见 [录包说明](docs/README_录包.md)。

1.7.0 增加 YAML 默认录包话题和保存目录、可选分段与合并进度，以及独立的 PCD 导出 Action。
