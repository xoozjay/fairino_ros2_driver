# 重写真机驱动

- Status: draft（D5、D13 待维护者确认）

本次重写针对真机驱动的实现，也就是以 fr_robot_driver/src/fr_robot_hardware_interface.cpp 为主的驱动内容。

为什么需要重写？
AI Slop, bad architecture with short-sight decision by me.

现状的具体问题（2026-12-01 走读）：一个类承担硬件接口、ROS 节点、夹爪 action、两个服务、状态话题、清理与链路监视线程
（约 70 个成员、15 个原子量、3 把锁）；夹爪激活走执行器线程、夹爪运动走独立线程，同一件事两条路；
实时线程上新建并 join 清理线程；夹爪抢占会清掉新目标（审计 A1）。这些都不是固件逼出来的。

## Goal

- 一个驱动支持 JTC 标准轨迹插补 + 高频伺服（逐点转发）；结构上为 passthrough 样条留位置（本次不实现，D8）
- 线程、状态与“什么状态下允许发什么指令”简单到维护者能完整审阅；每条规则只在一处实现
- 故障原则不变：故障即停发、如实上报、绝不自动复位，恢复由操作者发起

## Done when

- `./scripts/check.sh` 通过；每个 PR 经维护者审阅后合入 `wip/driver-rewrite`
- 真机（mock 与真机同一组检查）：一条轨迹到达终点；运动中取消轨迹不触发停机；机器人故障停发并经 `reset_error` 恢复；
  急停后报链路中断、控制箱断电重启后 configure → activate 恢复；夹爪激活、开、合、夹住
- 旧插件、`GripperSender`、旧客户端库中被替换的代码删除；README 与 `docs/architecture.md` 改为描述新实现

## 前提

首先要说明机械臂的控制箱大致特性，这些特性是设计的起点。docs/sdk_quirks.md 也是 AI Slop，固件问题与排查问题导致的问题混在一起，说不清。

连接架构：主机 - 控制箱 - 机械臂
其中主机与控制箱通过以太网连接，控制箱与机械臂通过 EtherCAN 通信。

控制箱端口：
TCP
20004：二进制字节流CNDE，全量状态帧，约千B量级
20005：新版状态帧，可以通过配置自选状态输出
20003：XML-RPC 控制接口，绝大多数命令入口
8080：/f/b 文本帧，立即执行的指令
20007/UDP：新版ServoJ通道之一

官方驱动需要严格与机械臂固件匹配，其实是状态帧的内容追加与部分 XML-RPC 命令的参数修改。不过通过观察不同版本的实现不难发现对于我们需要的命令与状态是没有怎么变化的，以真实情况为准。

法奥机器人固件纯为了满足甲方需求，固件 bug 也不改就知道加功能

控制箱内部以 1ms 左右为RT周期，与主机相连时仅有晶振漂移<100ppm
控制箱内部以 6ms 更新状态帧，以 8-100ms 周期发送状态帧，默认 8ms。
控制箱内部以 1ms 插补所有的机械臂运动。另有一个 255 长度的运动等待执行命令队列。由于固件实现问题，每1000次左右会丢一拍（1ms / 1.001s），导致按时间发送会积压。

工业机械臂夹爪与机械臂互斥。运动中夹爪指令等待、夹爪运动时运动阻塞。

急停一般是掉电，网络请求全部无回应。

### 补充：驱动要用到的控制箱行为

写驱动的人只读本节，不读 `docs/sdk_quirks.md`。以下均为真机（软件 3.8.4.2，FR5）或官方 SDK 3.8.4 源码所见。

连接

- 20004、8080 同一时刻只服务一个客户端；第二个客户端连得上，但收不到数据或回执
- 20003 是 HTTP/1.1 长连接上的 XML-RPC；一个连接同一时刻只有一个请求在途
- 官方 SDK 3.8.4 在 `RPC()` 时连上 20004 与 8080 并一直持有，直到 `CloseRPC()`

状态帧

- 帧头 `0x5A5A`，带帧计数（会回绕，只判“变没变”）、数据长度与校验和；错位时按帧头重新同步
- 3.7.6 到 3.9.8 只在校验和之前追加字段，已有字段偏移不变；帧长 888 B（3.7.6）到 2075 B（3.9.8）。按帧头里的数据长度收整帧，
  按固定偏移取下面的字段，后面多出的字节忽略
- 字段偏移（字节）：帧头 0、帧计数 2、数据长度 3、`robot_state` 6、`main_code` 7、`sub_code` 11、`jt_cur_pos` 16、
  `flange_cur_pos` 112、`actual_qd` 160、`EmergencyStop` 549、`gripper_motiondone` 554、`mc_queue_len` 555、`collisionState` 559、
  `safety_stop0_state` 564、`safety_stop1_state` 565、`gripper_fault` 567、`gripper_active` 569、`gripper_position` 571、
  `rbtEnableState` 771；校验和在帧尾
- 推送周期由 `SetRobotRealtimeStateSamplePeriod` 设置，最小 8 ms；configure 时设置并读回
- 驱动用到的字段：关节位置（deg）与速度（deg/s）、法兰位姿（mm、deg）、`main_code`/`sub_code`、`EmergencyStop`、
  `collisionState`、`safety_stop0_state`/`safety_stop1_state`、`rbtEnableState`（1 = 使能）、`robot_state`（4 = 拖动示教）、
  运动队列长度 `mc_queue_len`、夹爪 `gripper_active`（位图，夹爪 N 为第 N−1 位）、`gripper_position`（%）、
  `gripper_motiondone`、`gripper_fault`

伺服（`ServoJ`）

- 关节角单位是度；`cmdT` 只取整毫秒；每条是一段 `cmdT` 长的直线段，控制箱不做平滑，点位序列本身必须平滑
- `ServoJ` 不受全局速度、加速度设置约束；关节速度超过固件上限时控制箱报故障，之后拒绝所有 `ServoJ`，直到复位
- 停发不等于停止：队列里的段会走完（最多 255 段，8 ms 时约 2 s）。立即停止用 8080 `STOP`，约 100 ms 停稳、队列清空
- 机械臂静止时应停发，而不是持续发原地不动的点；停发后续发新点即可，不需要先发原地点
- `ServoMoveStart`/`ServoMoveEnd` 按 API 约定成对调用，但调用了 `ServoMoveEnd` 不代表机械臂已停
- 一次 `ServoJ` 往返平均约 3.8 ms、最大约 7.7 ms
- 队列满（255）时 `ServoJ` 调用阻塞到有空位，不拒绝
- 传输出错的 `ServoJ` 可能已经送达，不能重发

故障

- 机器人故障：`main_code ≠ 0`、碰撞、安全停止、未使能、拖动示教；控制箱自己停下，之后的运动指令返回错误
- 急停：控制箱直接断电，网络上消失。松开后控制箱自行上电，报 `main_code=1 sub_code=149`、未使能，`ResetAllError`
  无效，只能断电重启控制箱
- `ResetAllError` 不会掉使能
- 驱动从不复位、不使能、不下使能，也不写负载与工具（只读，记日志）

夹爪（大寰 PGI-140，经控制箱 `ActGripper`/`MoveGripper`）

- 激活 `ActGripper(index, 1)`：夹爪会张到满行程；激活状态属于控制箱，每次控制箱上电一次；约 0.7 s 后状态帧报激活
- 未激活时状态帧的开度报 0 %，与实际位置无关
- `MoveGripper(index, 开度%, 速度%, 力%, max_time_ms, block, …)`：只能用 `block = 1`（它不阻塞调用，约 40 ms 返回）；
  `block = 0` 会让夹爪失去激活并报故障。PGI-140 忽略速度参数
- 与伺服互斥：`ServoJ` 流进行中，`MoveGripper` 既不执行也不回复，直到流停下、队列排空；夹爪运动期间，`ServoJ`
  照收不执行，夹爪完成后才开始消费。调用超时放弃的 `MoveGripper` 仍会在流停下后执行
- 夹爪运动中再发 `MoveGripper`：调用挂起直到当前运动走完，新目标随后执行；运动无法中途打断
- 状态反馈稀疏：运动开始后约 0.8 s 内帧报 0 %、未完成，之后约每 0.2–0.4 s 更新一次
- `gripper_motiondone` 是一次运动内锁存的两个标志位：1 到达目标，2 途中受阻（夹住物体），3 先受阻后到达（运动中失去物体）。
  新运动开始后帧里会短暂再现上一次的标志位
- 完成判定：发出后帧报过 0；之后标志位非 0，且标志位与开度至少 300 ms 未变；目标不为 0 % 时开度也不为 0 %。
  发出后 1.5 s 未见运动开始、或 30 s 未完成，按失败处理
- 标志位只在本次运动的 `max_time` 内变化；之后物体被取走，帧仍可能报 2：驱动不报告“是否仍夹着”

## 决定（2026-12-01，维护者）

| # | 问题 | 决定 |
|---|---|---|
| D1 | 对上层的 ROS 接口 | 保持现有名称与类型，完整写在本文“ROS 接口”一节；写驱动的人不看旧代码 |
| D2 | XML-RPC | 直接用 xmlrpc-c + libcurl |
| D3 | 状态帧的多个读者 | 每个读者一份三缓，存裁剪后的状态 |
| D4 | 夹爪 | 第一版一起完成 |
| D5 | 8080 的连接时机 | **待定**：维护者倾向需要时才连；官方 SDK 是 `RPC()` 时连上并一直持有 |
| D6 | 链路断开 | `ERROR` → Unconfigured；急停后即便松开按钮也需断电重启控制箱 |
| D7 | 夹爪运动期间收到变化的点位 | 不应发生（JTC 此时已因 `speed_scaling = 0` 暂停）：按保护停止处理，不做保持 |
| D8 | 样条 | 将来按 UR passthrough 的方式做；本次不做，状态机为它留位置 |
| D9 | 跟随监控 | 不做 |
| D10 | 新旧插件 | 在本分支直接替换 |
| D11 | 版本与端口 | 以 3.8.4 为准，只用 20004 / 20003 / 8080；状态帧按前缀取字段，各版本通用；版本白名单只管指令 |
| D12 | `docs/sdk_quirks.md` | 保持现状（含调试记录，仍有用）；写驱动的人不读 |
| D13 | `write()` 是否做单周期步长检查 | **待定**，见“实时线程” |

## 设计

由此我们需要实现一个统一的驱动，分别用于 JTC 的标准轨迹插补+高频伺服运动；passthrough 样条运动。
下面主要说明伺服部分，不过大部分实际是通用的。

我们尽量拆分文件。

### 分层

然后是接口解析库，对接口的封装放这里，不要耦合。

| 层 | 内容 | 不含 |
|---|---|---|
| 接口解析库 `fr_client_library` | 状态帧解析；XML-RPC 方法封装；8080 文本帧与收发；型号字符串到 `fr_description` 机型的映射；协议级假控制器（测试用） | 线程、队列、状态机、任何“何时发什么”的规则；不依赖 ROS |
| 驱动 `fr_robot_driver` | 三个网络线程、三缓、环形队列、指令状态机、硬件插件、ROS 接口 | 协议细节（帧偏移、XML-RPC 报文） |

#### 接口解析库对驱动的约定

- 状态：`StateStream`——连接 20004；阻塞地取下一帧（带超时），返回裁剪后的状态结构（只含上文“驱动用到的字段”）；关闭
- 状态帧的原始布局与裁剪后的状态结构分开定义，由一个解析函数把前者映射到后者。以后需要新的状态时，只改裁剪结构与
  解析函数；这是状态帧与驱动之间唯一的耦合
- 指令：`RobotApi`——一条 20003 长连接上的同步调用，每个方法一个函数：`GetSoftwareVersion`、`Get/SetRobotRealtimeStateSamplePeriod`、
  `GetTargetPayload`、`GetTargetPayloadCog`、`GetTCPOffset`、`ServoMoveStart`、`ServoJ(q_deg, cmdT)`、`ServoMoveEnd`、
  `ResetAllError`、`ActGripper`、`MoveGripper`（固定 `block = 1`）。调用超时可设
- 每次调用的结果区分三类：成功；控制箱返回错误码（附码）；传输失败。传输失败再分“确定没发出”（连接失败）与“可能已送达”
  （发送后超时或断开）——驱动据此决定能否当作没发生
- 即时指令：`InstantChannel`——连接 8080；发 `STOP` 并等回执（带超时）；关闭。帧格式按官方 SDK 3.8.4 逐字节复现
- 版本：`GetSoftwareVersion` 返回的软件版本对白名单（3.8.3、3.8.4）；不在表里时可由参数放行。型号字符串映射到机型名
- 库不持有线程；所有调用可能阻塞，由调用方放在合适的线程里

### 线程

我们在网络IO上需要三个线程，分别负责状态帧解析、普通指令发送、即时指令临时发送。

| 线程 | 做什么 | 会阻塞吗 | 连接 |
|---|---|---|---|
| 实时线程（controller_manager） | `read()`：取本线程那份三缓的最新快照、更新接口；`write()`：故障判定、把点位放进环形队列 | 不会 | 无 |
| 执行器线程（controller_manager 的多线程执行器） | 生命周期回调；服务与 action 回调；`~/status` 定时器。网络请求一律作为请求交给普通指令线程，带超时等结果 | 只在非实时回调里等 | 无 |
| 状态帧线程 | 收 20004、解析、写各读者的三缓；超时写入“链路断开” | 只在 socket 上等 | 20004 |
| 普通指令线程 | 指令状态机：伺服、夹爪、复位与查询，全部 XML-RPC 从这里发 | 每次调用等应答 | 20003，一条长连接 |
| 即时指令线程 | `STOP` | 等回执 | 8080（D5） |

规则：

- 实时线程不建线程、不 join、不等锁、不做网络、不分配内存；`on_deactivate`/`on_error` 也一样（它们由 ros2_control
  在实时线程上同步调用）：只置标志并唤醒普通指令线程（信号量），由后者停发、结束伺服会话
- 三个网络线程在 `on_init` 创建、析构时结束，生命周期内不新建线程
- 执行器线程不直接碰 socket；要发的指令以请求形式交给普通指令线程
- 20003 只有一条连接、一个线程：互斥由状态机保证，不靠多连接隔离
- ros2_control 保证生命周期回调与 `read()`/`write()` 不并发（组件锁；`read()`/`write()` 抢不到锁就跳过本周期）

```mermaid
flowchart LR
    rt["实时线程<br/>read / write"]
    ex["执行器线程<br/>生命周期、服务、action"]
    st["状态帧线程"]
    cmd["普通指令线程<br/>状态机"]
    ins["即时指令线程"]
    box["控制箱"]
    tb[("三缓 ×3")]
    ring[("点位环形队列")]
    req[("请求队列")]
    box -->|20004| st --> tb
    tb --> rt
    tb --> cmd
    tb --> ex
    rt --> ring --> cmd
    ex --> req --> cmd
    cmd -->|20003| box
    rt -.->|停用时| cmd
    cmd --> ins
    ins -->|8080| box
```

### 状态帧线程

状态帧使用三缓。请注意机械臂急停或掉电问题，超时就认为进入了急停状态并更新（强制写入）状态。

- 线程把每帧解析成裁剪后的状态结构，写入各读者的三缓；读者拿到的就是这个结构，不再接触原始字节
- 读者三个：实时线程、普通指令线程（队列长度、夹爪标志、故障位）、执行器线程（`~/status`、服务的前置检查）；每个读者一份三缓（D3）
- 接收用带超时的读：超过 N 个状态周期（参数，默认 3）没有完整帧，线程自己向三缓写一份“链路断开”的快照（带断开时刻），
  不等下一帧；读者只看快照，不各自判超时
- 链路断开后，状态帧线程每 2 s 重连 20004，只读，让 `~/status` 显示控制箱回来后的自报状态（硬件仍是 Unconfigured）

### 普通指令线程（状态机）

普通指令使用环形队列。XMLRPC接口支持长连接，一有就发送，不要休眠。

普通指令可以用状态机实现，一般地：
- JTC 伺服控制
    - 忠实转发已经插好值的点位
    - 点位不变时停止发送（固件实现中有运动指令时很多其他指令也会阻塞或丢弃），这个可以作为参数
    - 补偿固件驱动丢拍，当队列堆积 >0 时尝试减少 cmdT 1ms 消除，包含 200ms 冷却期。
- 样条运动
- 夹爪运动
    - 注意夹爪需要先使能

输入：实时线程的点位（单生产者单消费者环形队列，信号量唤醒）；执行器线程的请求（加锁队列，每个请求带结果回传）；
本线程那份三缓。

| 状态 | 进入 | 做什么 | 离开 |
|---|---|---|---|
| Idle | 启动；伺服会话结束 | 受理复位、查询、夹爪激活 | 硬件激活 → Streaming |
| Streaming | 硬件激活（`ServoMoveStart`） | 队列有点就发 `ServoJ`；状态帧队列长度 > 0 时本段 cmdT − 1 ms，之后 200 ms 内不再缩短 | 点位与上一条相同且回读已到位（各关节 ≤ 0.01°）→ Paused；停用或故障 → Halted |
| Paused | 同上（参数可关） | 不发 `ServoJ` | 新点位 → Streaming；夹爪请求且状态帧队列为 0 → Gripper |
| Gripper | 夹爪运动或激活请求 | 发 `MoveGripper` / `ActGripper`，按状态帧判定完成（上文“夹爪”） | 完成、失败或超时 → Paused；故障 → Halted |
| Spline | 将来（D8） | — | — |
| Halted | 停用、故障、链路断开 | 清空环形队列，回绝待处理请求，不发运动指令；无故障的主动停用先请求 `STOP`，再 `ServoMoveEnd` | 硬件重新激活 → Streaming；cleanup → Idle |

- 夹爪与运动的互斥就是这张表：Gripper 只能从 Paused 进入；Streaming 时到来的夹爪请求排队，等进入 Paused
- 夹爪激活也可在硬件 Inactive（Idle）时受理，此时没有伺服会话
- 复位（`ResetAllError`）只在 Idle 与 Halted 受理（硬件非 active）
- 20003 传输失败：“确定没发出”的请求按失败回传，不影响状态；“可能已送达”的 `ServoJ` 进 Halted 并报通信故障；
  “可能已送达”的 `MoveGripper` 仍按状态帧判定完成（它可能会执行）
- `MoveGripper` 可能长时间挂起（运动中再发）：挂起期间只有 8080 `STOP` 能停机，所以停止不经过本线程

### 即时指令线程

即时指令特殊情况启用。

- 用途：无故障的主动停用时清空固件队列
- 发后等回执；超时判通信故障并断开，避免积压的指令延后执行
- 连接时机见 D5

### 实时线程

- `read()`：取最新快照。链路断开 → `fault_class = 3`，返回 `ERROR`；否则按故障字段分级，更新关节、`fault_class`、
  `speed_scaling`（夹爪忙时 0，否则 1）、夹爪开度。有故障时通知普通指令线程停发，`read()` 本身返回 OK
  （`read()` 返回 `DEACTIVATE` 会被 ros2_control 当作 `ERROR`）
- `write()`：有故障返回 `DEACTIVATE`；夹爪忙且点位变化 → 保护停止（D7）；点位非有限值 → 保护停止；否则入环形队列；
  队列满 → 通信故障，返回 `ERROR`
- 接口句柄在 configure 时缓存，`read()`/`write()` 不做字符串拼接与按名查找
- 命令单位在插件边界统一换算（ROS 弧度，控制箱度）
- 控制周期快于 cmdT 时按整数倍抽取：`update_rate × cmd_t_ms / 1000` 必须是 ≥ 1 的整数，否则 `on_init` 失败

D13 待定：单周期步长检查（任一关节一步超过 URDF 速度限位 × cmdT 即保护停止）

- JTC 不检查自己输出的速度
- controller_manager 的 `enforce_command_limits: true`（ros2_control 4.48.1 `JointSaturationLimiter`）把位置命令钳到
  “上一条命令 ± 速度限位 × 周期”，有加速度限位时还按实际速度限加速度：超限的命令被削成全速运动，不会停
- 控制箱检查，但结果是故障，要操作者复位
- 选项：① `write()` 保留检查，超限即保护停止（钳位之后永不触发，只在关掉 `enforce_command_limits` 时起作用）
  ② 去掉，依赖 `enforce_command_limits`（launch 固定打开）与控制箱 ③ 去掉钳位，只靠 `write()` 的检查（超限即停，不削成全速）

### JTC 配置

由于发送指令到状态帧回报到达有无法消除的延迟（网络+控制箱20ms，机械臂自身控制惯性80-110ms不等），JTC 需要配置 open_loop_control，以防中断轨迹的回跳。

- 待确认：jazzy 的 JTC 在 `open_loop_control` 下取消/中止时的保持点是否取上一条命令；开环下 `constraints`
  的路径与目标容差如何计算。需要 JTC 源码（当前 `references/` 没有）

### 故障与恢复

| 情况 | 检测 | 驱动做什么 | 恢复 |
|---|---|---|---|
| 机器人故障 | 状态帧（上文“故障”） | 停发；`write()` 返回 `DEACTIVATE` → Inactive | 操作者排除原因 → `reset_error` → 激活硬件 → 激活控制器 |
| 保护停止（驱动自己拒绝的点位） | `write()` | 同上；控制箱未见到该指令 | 操作者重新激活 |
| 链路断开（含急停） | 三缓里的“链路断开”快照 | 停发；`read()` 返回 `ERROR` → Unconfigured；关闭 20003、8080 | 控制箱在线后操作者 configure → activate |

故障等级（`fault_class`）：0 正常，1 机器人故障或保护停止，2 状态帧报急停，3 通信故障。优先级 3 > 2 > 1。

### ROS 接口（D1）

单台机械臂；`<ns>` 是 launch 的 `namespace`，`<p>` 是 `tf_prefix`。多机靠命名空间与 `tf_prefix` 隔离。

launch `fr_control.launch.py` 参数不变：`model`（默认 `fairino5_v6`）、`tf_prefix`、`namespace`、`use_mock_hardware`（默认 true）、
`initial_positions_file`、`use_world_tf`、`world_origin_xyz`、`world_origin_quat`、`launch_rviz`、`ip`、`cmd_t_ms`（默认 8；
controller_manager 以 1000 / `cmd_t_ms` Hz 运行）、`rt_priority`（0 关；>0 时普通指令线程用 `SCHED_FIFO`，没有权限则告警照常运行）、
`allow_unverified_version`、`allow_unknown_model`、`fk_check`、`fk_position_tolerance_mm`（默认 10）、`fk_angle_tolerance_deg`（默认 1）、
`activate_hardware`（默认 true）、`mock_gpio_commands`、`gripper`（`none` / `pgi140`）、`gripper_index`（默认 1）。
`<hardware>` 参数可随实现调整（xacro 在本包内）。

启动顺序（真机）：硬件先停在 Inactive，launch 显式激活，成功后再启动 JTC；激活失败只是一条错误日志，进程与服务仍在线。
mock 直接全部启动。

ros2_control 接口（mock 与真机同名）：

| 接口 | 真机 | mock |
|---|---|---|
| 6 个关节 `<p><joint>`：命令 `position`；状态 `position`、`velocity` | 插件 | 回环 |
| `<p>fr_status/fault_class`（状态） | 0 / 1 / 2 / 3 | 恒 0；`mock_gpio_commands` 时可写 |
| `<p>speed_scaling/speed_scaling_factor`（状态） | 1.0；夹爪忙时 0.0 | 恒 1.0；同上 |
| `<p>left_finger_joint`（`gripper:=pgi140`）：状态 `position`（m，单侧行程 0–0.04）、`velocity`（恒 0） | 插件 | 另有命令 `position`、`max_effort` |

插件节点 `<ns>/<p>fr_robot_hw`（挂在 controller_manager 的执行器上，硬件任何生命周期状态下都在）：

- `~/reset_error`（`std_srvs/Trigger`）：未 configure、通信故障、急停、硬件 Active 时拒绝；否则发 `ResetAllError`
- `~/gripper/activate`（`std_srvs/Trigger`，有夹爪时）：已激活、机器人故障、保护停止、机械臂在动（任一关节 > 0.5°/s
  或伺服流未停）、未 configure、无新鲜状态帧时拒绝；夹爪故障不拒绝（激活就是清除夹爪故障的办法）。否则激活并等状态帧报
  激活且无故障，最多 3 s；期间机械臂保持不动
- `<ns>/gripper_controller/gripper_cmd`（`control_msgs/action/ParallelGripperCommand`，有夹爪时；mock 由
  `parallel_gripper_action_controller` 提供同名 action）：
  - 拒绝：position 不是恰好一个有限值；硬件非 Active；夹爪未激活或报故障
  - 开度 m → %：÷ 0.04 × 100，限在 0–100；力：effort N ÷ 1.4 = %，限在 1–100，未给有效正数时 20 %；速度忽略，协议固定发 50 %
  - 一次一个目标：新目标被接受时旧目标立即 ABORTED；旧目标已发出的运动走完后才发新目标
  - 等待：机械臂在动时目标等它停下，不限时
  - 取消：未发出的永不执行；已发出的立即 CANCELED，运动照样走完
  - 结果：标志位 1 → SUCCEEDED（`reached_goal`）；2 → SUCCEEDED 且 `stalled = true`；3 或其他 → ABORTED；
    1.5 s 未开始、30 s 未完成 → ABORTED；硬件停用、机器人故障、夹爪不可用或夹爪被重新激活时，等待中或运动中的目标 ABORTED。
    结果的 `state.position` 为结束时的开度
- `~/status`（`diagnostic_msgs/DiagnosticStatus`，QoS `transient_local` 深度 1）：状态变化时立即发，否则 1 Hz；
  `read()`/`write()` 不发布
  - `level`：OK；WARN（未连接，或控制箱可达但硬件 Unconfigured）；ERROR（任一故障）
  - `message`：一句话，如 `robot fault: main_code=1 sub_code=149, ...`；链路断开只说“链路中断”，可能原因含控制箱掉电
  - `values`：`fault_class`、`main_code`、`sub_code`、`enabled`、`estop`、`safety_stop0`、`safety_stop1`、`servo_queue_len`
    （无状态帧时为 `unknown`）；`hardware_state`（unconfigured / inactive / active / finalized）；`link`（up / down）；
    `last_frame_age_ms`；`servo_stream`（off / streaming / paused）；`arm_commands`；`since`（当前状态开始时刻，UTC）；
    `previous`（上一个故障及其起止时刻）；有夹爪时另有 `gripper_active`、`gripper_fault`、`gripper_motion_done`、
    `gripper_busy`、`gripper_position`（%）、`gripper_position_source`（frame / held_during_motion /
    inferred_open_after_activation / unknown_not_active）、`gripper_command_failures`

夹爪开度的上报：帧报“0 %、未完成”时，以及目标不为 0 % 而发出后帧还没报过非 0 开度时，沿用上一个已知开度；
未激活时与激活后尚无读数时报全开（外轮廓最大，碰撞检查偏保守）。

configure 时的检查：控制箱型号必须对应 launch 的 `model`（`allow_unknown_model` 放行未知型号）；软件版本在白名单内
（`allow_unverified_version` 放行）；法兰核对——状态帧的法兰位姿与按 URDF（KDL）算出的同一关节角的正运动学比较，位置 ≤
`fk_position_tolerance_mm`、姿态 ≤ `fk_angle_tolerance_deg`（`fk_check` 可关）；activate 时法兰核对再做一次。

## 子代理与上下文

| 子代理 | 可读 | 不读 |
|---|---|---|
| 接口解析库 | 本文；现有 `fr_client_library`；`docs/sdk_quirks.md`；`docs/plans/20261013-kiss-refactor.md`（xmlrpc-c / libcurl 的已知坑）；工作区 `references/`（官方 SDK、文档） | 旧插件 |
| 驱动 | 本文；新 `fr_client_library` 的头文件；`fr_robot_driver` 的 `urdf/`、`launch/`、`config/`；`fr_description`；工作区 `references/ros2_control` | 旧插件代码与测试（第 2 步已删）；`docs/sdk_quirks.md`、`docs/fault_handling.md`、`docs/architecture.md`、`TODO.md`、旧计划、各 README |

驱动需要而本文没有的事实，回到本文补，由维护者审阅，不让写驱动的子代理自己去旧资料里找。

## Approach

每步一个或几个 PR，大小控制在维护者一次读完（几百行以内），合入前由维护者审阅。测试的预期值从需求推出，不从运行结果反推。

1. 维护者确认 D5、D13，本稿转为 approved
2. 删除旧插件（`fr_robot_driver` 的 `src/`、`include/`、`test/` 与 `fr_robot_driver.xml`），mock 管线照常可用
3. 接口解析库子代理：按“接口解析库对驱动的约定”重写，xmlrpc-c + libcurl；协议级假控制器；单元测试。新依赖写进
   `package.xml`，需重建开发镜像
4. 驱动子代理：线程、三缓、状态机、插件、ROS 接口；对假控制器的测试
5. 真机：伺服轨迹、取消、故障与复位、急停（维护者在急停旁）、夹爪
6. 删除旧库中被替换的代码；README、`docs/architecture.md` 改写

## 不在范围

- passthrough 样条（D8）；跟随监控（D9）；20005 / 20007（D11）
- Gazebo 仿真；多机单元的新功能（命名空间与 `tf_prefix` 隔离照旧支持）
- MoveIt 配置除 JTC 参数外的改动

## 官方驱动参考

工作区 `references/fr_documentation/source/SDKManual/`（tag `3.8.4`）

运动状态
```cpp
 int TestPause(void)
 {
     ROBOT_STATE_PKG pkg = {};
     FRRobot robot;
     robot.LoggerInit();
     robot.SetLoggerLevel(1);
     int rtn = robot.RPC("192.168.58.2");
     if (rtn != 0)
     {
         return -1;
     }
     robot.SetReConnectParam(true, 30000, 500);
     JointPos j1(-11.904, -99.669, 117.473, -108.616, -91.726, 74.256);
     JointPos j5(-95.228, -54.621, 73.691, -112.245, -91.280, 74.268);
     DescPose desc_pos1(-419.524, -13.000, 351.569, -178.118, 0.314, 3.833);
     DescPose desc_pos5(-33.421, 732.572, 275.103, -177.907, 2.709, -79.482);
     DescPose offset_pos(0, 0, 0, 0, 0, 0);
     ExaxisPos epos(0, 0, 0, 0);
     int tool = 0;
     int user = 0;
     float vel = 100.0;
     float acc = 100.0;
     float ovl = 100.0;
     float blendT = -1.0;
     uint8_t flag = 0;
     robot.SetSpeed(20);
     rtn = robot.MoveJ(&j1, &desc_pos1, tool, user, vel, acc, ovl, &epos, blendT, flag, &offset_pos);
     rtn = robot.MoveJ(&j5, &desc_pos5, tool, user, vel, acc, ovl, &epos, 1, flag, &offset_pos);
     robot.Sleep(1000);
     robot.PauseMotion();
     robot.Sleep(1000);
     robot.ResumeMotion();
     robot.Sleep(1000);
     robot.StopMotion();
     robot.Sleep(1000);
     robot.CloseRPC();
     return 0;
 }
 ```

样条运动
```cpp
int TestNewSpline(void)
{
  ROBOT_STATE_PKG pkg = {};
  FRRobot robot;
  robot.LoggerInit();
  robot.SetLoggerLevel(1);
  int rtn = robot.RPC("192.168.58.2");
  if (rtn != 0)
  {
    return -1;
  }
  robot.SetReConnectParam(true, 30000, 500);
  JointPos j1(-11.904, -99.669, 117.473, -108.616, -91.726, 74.256);
  JointPos j2(-45.615, -106.172, 124.296, -107.151, -91.282, 74.255);
  JointPos j3(-61.954, -84.409, 108.153, -116.316, -91.283, 74.260);
  JointPos j4(-89.575, -80.276, 102.713, -116.302, -91.284, 74.267);
  JointPos j5(-95.228, -54.621, 73.691, -112.245, -91.280, 74.268);
  DescPose desc_pos1(-419.524, -13.000, 351.569, -178.118, 0.314, 3.833);
  DescPose desc_pos2(-321.222, 185.189, 335.520, -179.030, -1.284, -29.869);
  DescPose desc_pos3(-327.622, 402.230, 320.402, -178.067, 2.127, -46.207);
  DescPose desc_pos4(-104.066, 544.321, 327.023, -177.715, 3.371, -73.818);
  DescPose desc_pos5(-33.421, 732.572, 275.103, -177.907, 2.709, -79.482);
  DescPose offset_pos(0, 0, 0, 0, 0, 0);
  ExaxisPos epos(0, 0, 0, 0);
  int tool = 0;
  int user = 0;
  float vel = 100.0;
  float acc = 100.0;
  float ovl = 100.0;
  float blendT = -1.0;
  uint8_t flag = 0;
  robot.SetSpeed(20);
  int err1 = robot.MoveJ(&j1, &desc_pos1, tool, user, vel, acc, ovl, &epos, blendT, flag, &offset_pos);
  printf("movej errcode:%d\n", err1);
  robot.NewSplineStart(1, 2000);
  robot.NewSplinePoint(&j1, &desc_pos1, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&j2, &desc_pos2, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&j3, &desc_pos3, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&j4, &desc_pos4, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&j5, &desc_pos5, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplineEnd();
  err1 = robot.MoveJ(&j1, tool, user, vel, acc, ovl, &epos, blendT, flag, &offset_pos);
  printf("movej errcode:%d\n", err1);
  robot.NewSplineStart(1, 2000);
  robot.NewSplinePoint(&desc_pos1, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&desc_pos2, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&desc_pos3, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&desc_pos4, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplinePoint(&desc_pos5, tool, user, vel, acc, ovl, -1, 0);
  robot.NewSplineEnd();
  robot.CloseRPC();
  return 0;
}
```
