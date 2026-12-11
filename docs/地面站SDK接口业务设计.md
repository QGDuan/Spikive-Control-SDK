# 地面站与 SDK 接口业务设计

2026-11-30 评审稿，描述本轮迁移的目标行为。官方地面站与第三方客户端使用相同的公开接口。客户端负责选机、交互、坐标转换和反馈展示，机载 SDK 负责准入、执行和结果确认。实施顺序见[迁移计划](地面站SDK迁移计划.md)。

## 重复调用与反馈

下列第 1 至 7 项由 SDK 保证业务幂等，即使重复请求使用不同的 ROS Action Goal ID，同一业务周期内也只下发一次底层动作。检查活动任务与登记新任务必须原子完成。重复请求应及时返回当前状态，原任务继续执行。SDK 应提供可供程序区分的执行中、已完成、冲突、失败和结果未知语义；阶段一使用字符串 `state`。ManageLaunch 的完成状态为 `ready/stopped`，执行中为 `starting/stopping`。Record 的保存完成状态为 `saved`，`target` 返回机载文件的绝对路径。详细字段见 [Manager 服务说明](../README.md) 和 [录包接口](README_录包.md)。

客户端按飞机、Bridge 会话和 Goal ID 匹配反馈。客户端超时、取消跟踪或断线后，底层动作可能仍在执行。重连后应先查询状态；SDK 缺少可信证据时返回结果未知。拒绝或失败应携带原因。

后端启停沿用 Python 运维模块，以减少对已有进程监管逻辑的改动。录包、飞行与数据映射沿用 C++ SDK 实现。

## 1. 启动后端

`/drone_{id}_manage_launch`，`All / START=1`。首次请求等待整组就绪，卡片通过 `AutoManager` 持续读取进度。部分运行时先核对各组就绪状态与进程归属，发现外部进程返回组名和原因。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Manager
    participant B as 受管节点组
    C->>S: 请求启动 All
    S->>S: 核对联锁，原子登记启动中
    S->>B: 按依赖顺序逐组拉起，等待就绪
    C->>S: 再次启动 All
    S-->>C: 后端正在启动中
    B-->>S: 所有配置组已就绪
    S-->>C: 首次调用返回后端已就绪
    C->>S: 再次启动 All
    S-->>C: 后端已就绪
```

## 2. 停止后端

同一服务，`All / STOP=2`。启动和停止方向冲突时报告当前操作。单项启停按指定 launch 判断重复请求，依赖未就绪时拒绝单项启动，单项停止只关闭自身。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Manager
    participant B as 受管节点组
    C->>S: 请求停止 All
    S->>S: 核对停止联锁，登记停止中
    S->>B: 逆序停止受管进程
    C->>S: 再次停止 All
    S-->>C: 后端正在停止中
    B-->>S: 返回进程退出与节点注册状态
    alt 确认全部停止
    S-->>C: 首次请求完成
    C->>S: 再次停止 All
    S-->>C: 后端已停止
    else 退出失败或仍有外部节点
    S-->>C: 返回具体节点和原因
    end
```

## 3. 开始录包

`/nav/map/record` Action，`cmd=1`。相同录制参数对应当前会话；目标文件或 topics 有冲突时返回参数冲突。录制进程和目标文件各创建一次。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Record
    participant B as 录包进程与文件
    C->>S: 开始录包
    S->>S: 校验参数，登记会话
    S->>B: 创建进程并打开文件
    C->>S: 启动期间再次请求开始
    S-->>C: 录包正在启动中
    B-->>S: 文件已打开，开始录制
    S-->>C: 首次请求成功，告知输出目标
    C->>S: 录制期间再次请求开始
    S-->>C: 正在录制，沿用同一会话
```

## 4. 结束录包并保存

同一 Action，`cmd=2`。从未录制时返回当前未录制；结束后允许开始新会话。`goal_id` 关联单次反馈与结果，`session_feedback` 恢复会话显示，`output_directory` 提供默认目录。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Record
    participant B as 录包进程与文件
    C->>S: 结束并保存
    S->>B: 停止采集并关闭文件
    C->>S: 再次请求结束
    S-->>C: 正在关闭
    opt 需要合并分片
    S->>B: 合并一次
    C->>S: 合并期间再次结束
    S-->>C: 正在合并，返回进度
    end
    B-->>S: 保存结果
    S-->>C: 返回保存文件或失败原因
    C->>S: 同一会话再次结束
    S-->>C: 返回同一文件或本次保存失败原因
```

## 5. 起飞

`/nav/flight/takeoff` Action，`target_altitude=0` 沿用机载高度。仅能确认在空中时，返回“飞机已在空中”。确认降落后，允许新一轮起飞。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Takeoff
    participant B as 机载控制器
    C->>S: 请求起飞
    S->>S: 预检通过，登记本轮任务
    S->>B: 下发一次起飞命令
    C->>S: 使用新 Goal ID 再次请求起飞
    S-->>C: 正在起飞中，返回预检或爬升阶段
    B-->>S: 命令后的新状态报告 tookoff=true
    S-->>C: 本轮起飞完成
    C->>S: 仍在空中时再次请求起飞
    S-->>C: 已经完成起飞
```

## 6. 降落

`/nav/flight/land` Action。原本就在地面时返回“已在地面”。本轮着地需要控制器与 MAVROS 在命令发出后共同确认，有上锁确认时另报已上锁。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Land
    participant B as 控制器与 MAVROS
    C->>S: 请求降落
    alt 已确认在地面
    S-->>C: 飞机已在地面
    else 允许降落
    S->>B: 登记本轮任务，下发一次降落命令
    C->>S: 下降期间再次请求降落
    S-->>C: 正在降落中
    B-->>S: 新状态确认 landed 和 ON_GROUND
    S-->>C: 降落完成，报告触地或已上锁
    C->>S: 再次请求降落
    S-->>C: 已经完成降落
    end
```

## 7. 返航

`/nav/flight/return_home` Action，`speed=0` 沿用机载速度。完成结果属于本轮返航；执行新目标并离开返航位置后，下一次返航可成为新任务。降落是独立操作。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK ReturnHome
    participant B as 机载控制器与规划器
    C->>S: 请求返航
    S->>S: 预检并记录目标序号
    S->>B: 下发一次返航命令
    C->>S: 途中再次请求返航
    S-->>C: 正在返航中，返回阶段和距离
    B-->>S: 观察到新目标，本轮先出现 returned=false
    B-->>S: 随后 returned=true，仍在空中
    S-->>C: 返航完成
    C->>S: 本轮结果有效时再次请求返航
    S-->>C: 已经完成返航
```

## 8. Continue

`/nav/safety/emergency` Service，`cmd=3`。该响应确认 SDK 已转发继续命令。航线继续执行需要独立的任务状态。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK EmergencyCmd
    participant B as 控制器与规划器
    C->>S: 请求 Continue
    S->>S: 检查连接、空中状态、位姿、目标和轨迹
    alt 条件满足且目标接收端可用
    S->>B: 转发继续命令
    S-->>C: 继续命令已转发
    else 条件不满足
    S-->>C: 返回拒绝原因
    end
```

## 9. 3D 点选飞行目标

`/nav/flight/goto` Action。客户端锁定飞机并把点选位置转换到 `world`，按 Goal 跟踪。`speed=0` 沿用速度，`yaw_enable=false` 只控制目标位置。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK Goto
    participant B as 规划器与控制器
    C->>C: 将目标变换到 world
    alt 变换失败
    C->>C: 显示原因，结束本次点选
    else 取得有效坐标
    C->>S: 提交 XYZ 目标
    alt SDK 接受
    S->>B: 下发目标
    B-->>S: 导航里程计与到达状态
    S-->>C: 反馈剩余距离与当前速度
    S->>S: 观察下发后的 reached 由 false 转为 true
    S-->>C: 目标稳定到达
    else 准入失败
    S-->>C: 返回拒绝原因
    end
    end
```

## 10. 里程计、卡片位置与打点取位

`/nav/data/odom` 在各飞机连接中同名。卡片用当前飞机的位置按既有地理基准近似换算经纬高。建图打点读取同一位置，写入仍走现有 WayPoint 入口。

```mermaid
sequenceDiagram
    participant C as 客户端
    participant S as SDK 数据映射
    participant B as 机载 SLAM
    participant W as WayPoint 模块
    C->>S: 通过选定飞机的 Bridge 订阅里程计
    loop 当前会话的每个样本
    B-->>S: 位姿、坐标系与采样时间
    S-->>C: 转发里程计样本
    C->>C: 更新当前飞机位置和卡片读数
    end
    opt 用户记录航点
    C->>W: 使用当前飞机的位置写入航点
    end
    opt 切换飞机或重连
    C->>C: 清除旧样本，等待当前会话首帧
    end
```

## 已确认暂缓的业务入口

- **飞行面板的组合 Stop** 保留飞行保持和停止 WayPoint 航线的现有双请求。SDK 的保持服务只能确认命令转发，尚不能确认航线执行器退出。
- **项目重定位 Loc / Est-Loc** 保留按选中项目发送初值的流程。SDK 的 LoadMap 需要机载 PCD 路径，当前项目数据只提供项目与点云摘要。等项目到地图的对应接口确定后整体迁移。
