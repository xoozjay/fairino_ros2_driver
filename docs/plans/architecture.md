# 重写真机驱动

- Status: done（现状以 [../architecture.md](../architecture.md) 为准，本文只留设计的取舍）

本次重写针对真机驱动的实现，也就是以 fr_robot_driver/src/fr_robot_hardware_interface.cpp 为主的驱动内容。

为什么需要重写？
AI Slop, bad architecture with short-sight decision by me.

现状的具体问题（2026-12-01 走读）：一个类承担硬件接口、ROS 节点、夹爪 action、两个服务、状态话题、清理与链路监视线程
（约 70 个成员、15 个原子量、3 把锁）；夹爪激活走执行器线程、夹爪运动走独立线程，同一件事两条路；
实时线程上新建并 join 清理线程；夹爪抢占会清掉新目标（审计 A1）。这些都不是固件逼出来的。

## Goal

- 一个驱动支持 JTC 标准轨迹插补 + 高频伺服（逐点转发）与夹爪，第一版一起完成；结构上为 passthrough 样条留位置
  （将来按 UR passthrough 的方式做，本次不实现）
- 线程、状态与“什么状态下允许发什么指令”简单到维护者能完整审阅；每条规则只在一处实现
- 故障原则不变：故障即停发、如实上报、绝不自动复位，恢复由操作者发起

## Done when

- `./scripts/check.sh` 通过；每个 PR 经维护者审阅后合入 `wip/driver-rewrite`
- 真机（mock 与真机同一组检查）：一条轨迹到达终点；新轨迹抢占旧轨迹时不回跳；机器人故障停发并经重新激活（激活时复位）恢复；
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

写驱动的人只读本节，不读 `docs/sdk_quirks.md`。以下为真机（软件 3.8.4.2，FR5）或官方 SDK 3.8.4 源码所见。

连接

- 主机与控制箱网线直连：丢包、乱序由 TCP 处理，应用层不考虑。应用层看到的连接问题只有：控制箱掉线（掉电、断线），
  此时状态帧停止；20003 服务端按约定关闭连接；调用被控制箱压住不回（见“伺服”“夹爪”）
- 20004、8080 同一时刻只服务一个客户端；第二个客户端连得上，但收不到数据或回执
- 20003 是 HTTP/1.1 上的 XML-RPC，支持 keep-alive：每条连接最多 30 个请求，空闲 15 s 由服务端关闭；一个连接同一时刻只有一个请求在途
- 官方 SDK 3.8.4 在 `RPC()` 时连上 20004 与 8080 并一直持有，直到 `CloseRPC()`

状态帧

- 帧头 `0x5A5A`，带帧计数（会回绕，只判“变没变”）、数据长度与校验和；错位时按帧头重新同步
- 3.7.6 到 3.9.8 只在校验和之前追加字段，已有字段偏移不变；帧长 888 B（3.7.6）到 2075 B（3.9.8）。按帧头里的数据长度收整帧，
  按固定偏移取下面的字段，后面多出的字节忽略
- 字段偏移（字节）：帧头 0、帧计数 2、数据长度 3、`robot_state` 6、`main_code` 7、`sub_code` 11、`jt_cur_pos` 16、
  `flange_cur_pos` 112、`actual_qd` 160、`tool` 432、`EmergencyStop` 549、`gripper_motiondone` 554、`mc_queue_len` 555、
  `collisionState` 559、`safety_stop0_state` 564、`safety_stop1_state` 565、`gripper_fault` 567、`gripper_active` 569、
  `gripper_position` 571、`rbtEnableState` 771；校验和在帧尾
- 推送周期默认 8 ms，可配 8–100 ms；本驱动不修改（不调用 `SetRobotRealtimeStateSamplePeriod`），configure 时用
  `GetRobotRealtimeStateSamplePeriod` 读一次
- 驱动用到的字段：关节位置（deg）与速度（deg/s）、法兰位姿（前三个 mm，后三个 deg：绕固定轴 X、Y、Z，R = Rz·Ry·Rx）、
  `main_code`/`sub_code`、`EmergencyStop`、`collisionState`、`safety_stop0_state`/`safety_stop1_state`、`rbtEnableState`（1 = 使能）、
  `robot_state`（4 = 拖动示教）、运动队列长度 `mc_queue_len`、工具号 `tool`、夹爪 `gripper_active`（位图，夹爪 N 为第 N−1 位）、
  `gripper_position`（%）、`gripper_motiondone`、`gripper_fault`

伺服（`ServoJ`）

- 关节角单位是度；`cmdT` 只取整毫秒；每条是一段 `cmdT` 长的直线段，控制箱不做平滑，点位序列本身必须平滑
- `ServoJ` 不受全局速度、加速度设置约束；关节速度超过固件上限时控制箱报故障，之后拒绝所有 `ServoJ`，直到复位
- 停发不等于停止：队列里的段会走完（最多 255 段，8 ms 时约 2 s）。立即停止用 8080 `STOP`：减速停下，队列清空（真机 2 s 内归零）
- 机械臂静止时应停发，而不是持续发原地不动的点；停发后续发新点即可，不需要先发原地点
- `ServoMoveStart`/`ServoMoveEnd` 按 API 约定成对调用，但调用了 `ServoMoveEnd` 不代表机械臂已停
- 一次 `ServoJ` 往返平均约 3.8 ms、最大约 7.7 ms
- 队列满（255）时 `ServoJ` 调用阻塞到有空位，不拒绝
- 发出的 `ServoJ` 不能重发（可能已经执行）
- 机器人故障期间，`ServoJ` 返回控制箱错误码（例如 14）；这是故障的结果，故障本身以状态帧为准

故障

- 机器人故障：`main_code ≠ 0`、碰撞、安全停止、未使能、拖动示教；控制箱自己停下，之后的运动指令返回错误
- 急停：控制箱直接断电，网络上消失。松开后控制箱自行上电，报 `main_code=1 sub_code=149`、未使能，`ResetAllError`
  无效，只能断电重启控制箱
- `ResetAllError` 不会掉使能
- 驱动从不复位、不使能、不下使能，也不写负载与工具（只读，记日志）

夹爪（大寰 PGI-140，经控制箱 `ActGripper`/`MoveGripper`）

- 激活 `ActGripper(index, 1)`：夹爪会张到满行程；激活状态属于控制箱，每次控制箱上电一次；约 0.7–0.9 s 后状态帧报激活
- 未激活时状态帧的开度报 0 %，与实际位置无关
- `MoveGripper(index, 开度%, 速度%, 力%, max_time_ms, block, …)`：只能用 `block = 1`（它不阻塞调用，约 40 ms 返回）；
  `block = 0` 会让夹爪失去激活并报故障。PGI-140 忽略速度参数
- 与伺服互斥：`ServoJ` 流进行中，`MoveGripper` 既不执行也不回复，直到流停下、队列排空；夹爪运动期间，`ServoJ`
  照收不执行，夹爪完成后才开始消费
- 夹爪运动中再发 `MoveGripper`：调用挂起直到当前运动走完，新目标随后执行；运动无法中途打断
- 状态反馈稀疏：运动开始后约 0.8 s 内帧报 0 %、未完成，之后约每 0.2–0.4 s 更新一次
- `gripper_motiondone` 是一次运动内锁存的两个标志位：1 到达目标，2 途中受阻（夹住物体），3 先受阻后到达（运动中失去物体）。
  新运动开始后帧里会短暂再现上一次的标志位
- 完成判定：发出后帧报过 0；之后标志位非 0，且标志位与开度至少 300 ms 未变；目标不为 0 % 时开度也不为 0 %
- 标志位只在本次运动的 `max_time` 内变化；之后物体被取走，帧仍可能报 2：驱动不报告“是否仍夹着”

## 设计

由此我们需要实现一个统一的驱动，分别用于 JTC 的标准轨迹插补+高频伺服运动；passthrough 样条运动。
下面主要说明伺服部分，不过大部分实际是通用的。

我们尽量拆分文件。

### 术语

- 伺服会话：`ServoMoveStart` 到 `ServoMoveEnd` 之间
- 新鲜状态帧：当前快照不是“链路断开”
- 夹爪不可用：未激活、夹爪故障或机器人故障
- 夹爪忙：普通指令线程处于“夹爪待发”或“夹爪”状态（见状态机）
- 上一条点位：最近一次交给普通指令线程的 6 个关节角；激活时设为实际位置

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
- 指令：`RobotApi`——20003 上的同步调用，每个方法一个函数：`GetSoftwareVersion`、`GetRobotRealtimeStateSamplePeriod`、
  `GetTargetPayload`、`GetTargetPayloadCog`、`GetTCPOffset`、`ServoMoveStart`、`ServoJ(q_deg, cmdT)`、`ServoMoveEnd`、
  `ResetAllError`、`ActGripper`、`MoveGripper`（固定 `block = 1`）。每次调用的超时由调用方给
- 连接管理在库内：遵守 `Connection: close`；同一连接满 30 个请求前、或空闲超过 13 s 后，在下一次请求之前换一条新连接；
  不做任何隐式重发
- 调用结果：成功（附返回值）；控制箱错误码（附码）；无应答（超时或断开）。无应答只会因为控制箱已不在，驱动不单独处理（见“故障与恢复”）
- 即时指令：`InstantChannel`——连接 8080；发 `STOP` 并等回执（带超时）；关闭。帧格式按官方 SDK 3.8.4 逐字节复现
- XML-RPC 用 xmlrpc-c + libcurl
- 以 3.8.4 为准，只用 20004、20003、8080。版本：`GetSoftwareVersion` 返回的软件版本对白名单（3.8.3、3.8.4），不在表里时可由参数放行；
  白名单只管指令，状态帧按前缀取字段，各版本通用。型号字符串映射到机型名
- 库不持有线程；所有调用可能阻塞，由调用方放在合适的线程里

### 线程

我们在网络IO上需要三个线程，分别负责状态帧解析、普通指令发送、即时指令临时发送。

| 线程 | 做什么 | 会阻塞吗 | 连接 |
|---|---|---|---|
| 实时线程（controller_manager） | `read()`：取本线程那份三缓的快照、更新接口；`write()`：把点位放进环形队列 | 不会 | 无 |
| 执行器线程（controller_manager 的多线程执行器，可能多个线程） | 生命周期回调；服务与 action 回调；`~/status` 定时器。网络请求作为请求交给普通指令线程，带超时等结果 | 只在非实时回调里等 | 无 |
| 状态帧线程 | 收 20004、解析、写各读者的三缓；超时写入“链路断开”；每帧唤醒普通指令线程 | 只在 socket 上等 | 20004 |
| 普通指令线程 | 指令状态机：伺服、夹爪、复位与查询，全部 XML-RPC 从这里发 | 每次调用等应答 | 20003 |
| 即时指令线程 | 停用或保护停止时立即发 `STOP`，不等普通指令线程；再应其要求补发一次 | 等回执 | 8080 |

规则：

- 实时线程不建线程、不 join、不等锁、不做网络、不分配内存。`on_deactivate`/`on_error` 可能在实时线程上同步调用
  （`write()`/`read()` 返回 `DEACTIVATE`/`ERROR` 时），也可能在执行器线程上（经服务停用）；两种情况都只置标志并唤醒
  普通指令线程，网络部分由后者完成
- 三个网络线程在 `on_init` 创建、析构时结束，生命周期内不新建线程
- 执行器线程不直接碰 socket；要发的指令以请求形式交给普通指令线程
- 20003 只有一个线程使用：互斥由状态机保证，不靠多连接隔离
- 普通指令线程等待一个信号量，由 `write()`（新点位）、请求入队、状态帧线程（每帧）释放
- ros2_control 保证生命周期回调与 `read()`/`write()` 不并发：每个硬件组件有一把锁（`HardwareComponent::component_mutex_`），
  生命周期转换全程持有，`read()`/`write()` 抢不到就跳过本周期（`references/ros2_control/hardware_interface/src/resource_manager.cpp`
  2440、2541 行）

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
    slot[("夹爪目标槽")]
    box -->|20004| st --> tb
    tb --> rt
    tb --> cmd
    tb --> ex
    rt --> ring --> cmd
    ex --> req --> cmd
    ex <--> slot <--> cmd
    cmd -->|20003| box
    cmd --> ins
    ins -->|8080| box
```

### 状态帧线程

状态帧使用三缓。请注意机械臂急停或掉电问题，超时就认为进入了急停状态并更新（强制写入）状态。

- 线程把每帧解析成裁剪后的状态结构，写入各读者的三缓；读者拿到的就是这个结构，不再接触原始字节
- 读者三个：实时线程、普通指令线程、执行器线程（`~/status`、服务的前置检查）；每个读者一份三缓。执行器线程的
  回调可能并发，读执行器那份三缓时加锁
- 超过链路断开超时没有完整帧即判链路断开：configure 之前为 100 ms，configure 时按读到的推送周期设为 max(3 × 推送周期, 100 ms)
- 判链路断开时：向各三缓写一份“链路断开”快照（带断开时刻），并把原子的“链路断开计数”加一；读者只看快照，不各自判超时
- 从 `on_init` 起连接 20004，直到析构；断开时每 2 s 重连（只读）。configure、cleanup 不动 20004。这样硬件处于任何生命周期状态
  （包括操作者发起的 configure 失败），`~/status` 都能显示控制箱自报的状态。启动时的 configure 失败则快速失败：
  controller_manager 按默认的 `shutdown_on_initial_state_failure` 直接退出，原因看 launch 日志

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

输入：实时线程的点位（单生产者单消费者环形队列）；执行器线程的请求（加锁队列，每个请求带截止时刻与结果回传）；
夹爪目标槽（见“夹爪目标”）；本线程那份三缓。

伺服与夹爪互斥：Paused 是开着伺服会话的 Idle；伺服与夹爪之间没有直接转移，都经 Idle；夹爪一旦开始，到状态帧报完成为止不离开。

```mermaid
stateDiagram-v2
    [*] --> Offline
    Offline --> 无会话: configure（连 20003、8080）
    无会话 --> Offline: cleanup
    无会话 --> Paused: activate（ServoMoveStart）
    Paused --> Streaming: 新点位
    Streaming --> Paused: 100 ms 内没有新点
    Paused --> 夹爪待发: 夹爪目标或激活，队列为 0
    夹爪待发 --> Paused: 确认前点位变化（目标继续等）
    夹爪待发 --> 夹爪: 确认一周期点位不变
    无会话 --> 夹爪: 夹爪激活
    夹爪 --> Paused: 结束（从 Paused 进入）
    夹爪 --> 无会话: 结束（从无会话进入）
    Streaming --> Stopping: 停用、故障或保护停止
    Paused --> Stopping: 停用、故障或保护停止
    Stopping --> 无会话: 收尾完成
    note right of Paused
        Idle = 无会话 或 Paused：
        控制箱运动队列为空，本线程不发运动指令
    end note
    note left of Offline
        链路断开：任一状态 → Offline，
        不做网络调用，关闭 20003、8080
    end note
```

| 状态 | 做什么 | 受理的请求 |
|---|---|---|
| Offline | 无连接 | configure |
| 无会话（Idle） | 不发运动指令 | 查询、夹爪激活、activate（含复位）、cleanup |
| Paused（Idle） | 有伺服会话，不发 `ServoJ` | 查询、夹爪目标与激活；停用 |
| Streaming | 点位一到就发 `ServoJ`；状态帧 `mc_queue_len > 0` 时本段 cmdT − 1 ms（不小于 1 ms），之后 200 ms 内不再缩短 | 停用；其他请求等回到 Idle |
| 夹爪待发 | 不发指令，等 `write()` 确认（见下） | 无（请求等） |
| 夹爪 | 发一次 `MoveGripper` 或 `ActGripper`，按状态帧判定结束 | 无（请求等；停用与故障记下，结束后处理） |
| Stopping | 依次：清空点位队列与未开始的请求（`STOP` 之前必须清空，否则之后的点会让机械臂重新动起来）；从 Streaming 进入且无故障时，请即时指令线程发 `STOP` 并等回执；`ServoMoveEnd` | 无 |

- 夹爪待发：置“夹爪忙”，`read()` 由此输出 `speed_scaling = 0`。确认 = 某个周期内 `read()` 已输出 0，且同周期 `write()`
  的点位与上一条相同（`write()` 回写确认计数）。确认前点位变化：撤销“夹爪忙”，回到 Paused 按普通规则处理
- 夹爪结束的条件：状态帧判定完成；或调用返回控制箱错误码（没有执行）；或超时（`MoveGripper` 30 s、`ActGripper` 3 s）。
  夹爪期间收到停用、故障或保护停止：记下，结束回到 Paused 后进 Stopping
- 点位：`write()` 只在点位与上一条不同时入队。本线程在任何状态下都取走队列里的点；Idle 中来了点即转 Streaming，夹爪状态中来的点丢弃
  （那是夹爪期间点位变化的情形，由 `write()` 按保护停止处理）。点位只在变化时入队，夹爪期间不积压。队列只会在本线程跟不上
  `write()` 时满：cmdT 比 `ServoJ` 往返短，或线程得不到 CPU
- 停发参数关闭时：`write()` 每个发送周期都入队，Streaming 中照发；100 ms 内点位都与上一条相同，照常进 Paused 并继续发 `ServoJ`；
  Paused 仍是夹爪的唯一入口，夹爪状态中来的点丢弃
- 调用返回控制箱错误码：打日志（方法名与码；同一方法连续返回同一码只打一次），不升级处理，故障以状态帧为准；无应答：不改变状态
- 执行器请求的截止时刻已过且尚未开始：不执行；已经开始的照常完成，结果丢弃
- 样条将来作为 Idle 的另一个出口，与夹爪同样不与 Streaming 直接相连

### 夹爪目标

- action 的目标不走请求队列，放在一个加锁的单槽位里：执行器线程写入、抢占、取消；普通指令线程在 Paused 中取走并标记
  “已发出”；结束结果由普通指令线程写回槽位
- 执行器线程的 20 ms 定时器读槽位，结束 action（SUCCEEDED / ABORTED / CANCELED）
- 抢占与取消只作用于槽位里未发出的目标；已发出的运动走完（控制箱无法打断）

### 即时指令线程

即时指令特殊情况启用。

- 用途：清空固件运动队列。双重保险（2026-12-28 维护者决定）：停用或保护停止时立即发，与在途的 `ServoJ` 并行；
  在途的 `ServoJ` 返回后，Stopping 中再发一次
- 发后等回执，超时只记日志
- 同官方 SDK（`RPC()` 时连上，`CloseRPC()` 才关）：configure 时连上并一直持有，cleanup 或链路断开时关闭

### 激活

`on_activate`（执行器线程）：

1. 拒绝（返回 FAILURE）：无新鲜状态帧；状态帧报急停（fault_class 2）；普通指令线程 3 s 内未回到“无会话”（夹爪运动或收尾未完成）
2. 请求普通指令线程发 `ResetAllError`（复位由激活顺带；激活只由操作者发起，所以复位也只由操作者发起），等状态帧的故障位清零，最多 1 s；仍有故障（含未使能）则返回 FAILURE，日志写明故障
3. 法兰核对；失败返回 FAILURE
4. 把 6 个关节的命令接口与“上一条点位”设为该帧的 `jt_cur_pos`（换算成 rad）；清除保护停止
5. 请求普通指令线程 `ServoMoveStart`，等结果；失败返回 FAILURE
6. 成功后普通指令线程进入 Paused

### 实时线程

- `read()`：取最新快照。“链路断开”快照，或链路断开计数与 configure 时记下的不同 → `fault_class = 3`，返回 `ERROR`；
  否则按故障字段分级，更新关节、`fault_class`、`speed_scaling`（夹爪忙时 0，否则 1）、夹爪开度。有故障时通知普通指令线程停发，
  `read()` 本身返回 OK（`read()` 返回 `DEACTIVATE` 会被 ros2_control 当作 `ERROR`）
- `write()`：有故障或保护停止 → 返回 `DEACTIVATE`；夹爪忙（已确认之后）且点位与上一条不同 → 保护停止，不做保持
  （JTC 此时已因 `speed_scaling = 0` 暂停，点位不应变化）；否则点位变化时入环形队列；队列满 → 保护停止（普通指令线程跟不上，比悄悄丢点安全）。不检查点位数值（步长等）：
  数值正确由上游保证，驱动再查一遍是重复检查；数值不对就让控制箱报故障
- 接口句柄在 configure 时缓存，`read()`/`write()` 不做字符串拼接与按名查找
- 命令单位在插件边界统一换算（ROS 弧度，控制箱度）
- 控制周期快于 cmdT 时按整数倍抽取：`update_rate_hz × cmd_t_ms / 1000` 必须是 ≥ 1 的整数，否则 `on_init` 失败。
  `update_rate_hz` 是 `<hardware>` 参数，由 xacro 传入
- 上游限位：真机 launch 打开了 controller_manager 的 `enforce_command_limits`（`fr_control.launch.py` 102 行）

### 生命周期

- `on_configure`（执行器线程）按序：连 20003 → `GetSoftwareVersion`（版本白名单、型号）→ `GetRobotRealtimeStateSamplePeriod`（设链路断开超时）→ 等状态帧线程有新鲜帧（最多 2 s）
  → 法兰核对 → 读负载、重心、TCP 与工具号记日志 → 连 8080。任一步失败：关闭已建立的连接，返回 FAILURE。
  成功后记下链路断开计数，普通指令线程进入“无会话”
- `on_deactivate`：置停用标志，唤醒普通指令线程（Streaming/Paused → Stopping；夹爪中则等结束）；返回 SUCCESS
- `on_error`：只置标志；必须返回 SUCCESS（否则进入 FINALIZED）
- `on_cleanup` / `on_shutdown`：普通指令线程回到 Offline，关闭 20003、8080
- 析构：先把节点移出执行器，再关闭各 socket 让阻塞中的调用返回，最后 join 三个线程
- `~/status` 的 `hardware_state` 由插件自己用原子量记录

### JTC 配置

由于发送指令到状态帧回报到达有无法消除的延迟（网络+控制箱20ms，机械臂自身控制惯性80-110ms不等），JTC 需要配置 open_loop_control，以防中断轨迹的回跳。

jazzy 的 JTC（4.43.1）中 `open_loop_control` 已弃用，改用 `interpolate_from_desired_state: true`（参数说明：
`joint_trajectory_controller_parameters.yaml`）。它的效果与边界：

- 收到新轨迹时，以上一条命令为插值起点：新目标抢占旧目标不回跳
- 取消、超出路径或目标容差时，JTC 保持的是状态接口读到的反馈位置（`set_hold_position()` 取 `state_current_`，与该参数无关；
  `decelerate_on_cancel` 同样从反馈位置起步）。命令因此一步跳回约“速度 × 跟随滞后（约 130 ms）”。驱动照常转发（不检查点位数值）：
  真机 launch 打开了 `enforce_command_limits`，这一步被钳成按 URDF 速度限位的反向运动；没有钳位时控制箱报故障
- 接受这一行为：慢速时跳回量小；运动中不要取消轨迹，要停下就停用 JTC：它把命令留在最后一个点，不回跳。只经服务停用硬件不会停用 JTC（ros2_control 4.48.1）
- `constraints` 保持现有取值：路径容差按跟随滞后放宽，只有真正跟不上时才中止

### 故障与恢复

| 情况 | 检测 | 驱动做什么 | 恢复 |
|---|---|---|---|
| 机器人故障（fault_class 1） | 状态帧（上文“故障”） | 停发；`write()` 返回 `DEACTIVATE` → Inactive | 操作者排除原因 → 激活硬件（激活时复位）→ 激活 JTC |
| 状态帧报急停（fault_class 2） | `EmergencyStop ≠ 0` | 同机器人故障；激活拒绝 | 控制箱断电重启后 configure → activate |
| 保护停止（fault_class 1） | `write()`：夹爪期间点位变化；点位队列满 | 同机器人故障；控制箱未见到该指令 | 操作者重新激活 |
| 链路断开（fault_class 3，含急停掉电） | 状态帧线程 | 停发；`read()` 返回 `ERROR` → Unconfigured；关闭 20003、8080 | 控制箱在线后操作者 configure → activate |

故障等级优先级 3 > 2 > 1。

通信故障只由状态帧超时判定：主机与控制箱直连，TCP 层的错误由 TCP 处理；20003、8080 的调用失败只会因为控制箱已不在，
而那时状态帧一定也停了，所以不单独作为故障。急停掉电后即便松开按钮，也需断电重启控制箱。

- 硬件 Inactive 时 ros2_control 仍调用 `read()`、状态接口仍可用（`hardware_component.cpp` 380、420 行）：`joint_state_broadcaster`
  照常发布关节与 `fault_class`
- `write()` 返回 `DEACTIVATE` 时，controller_manager 停用占用该硬件命令接口的控制器，即 JTC（参数
  `defaults.deactivate_controllers_on_hardware_self_deactivate`，jazzy 默认 true，`controller_manager.cpp` 3636 行）；旧轨迹不会继续
- `ERROR` 或 cleanup（Unconfigured）后不再调用 `read()`。cleanup 之后 `joint_state_broadcaster` 仍按原频率发布冻结的关节值与
  `fault_class`；`read()` 出错时 controller_manager 连它一起停用（2026-12-03 真机），恢复时须重新激活。
  两种情况都以 `~/status` 为准

### 参数与常量

| 名称 | 值 | 说明 |
|---|---|---|
| 链路断开超时 | max(3 × 推送周期, 100 ms) | configure 之前 100 ms |
| 20004 重连间隔 | 2 s | 链路断开后 |
| configure 等首帧 | 2000 ms | |
| `ServoJ` 调用超时 | 100 ms | |
| 其他 XML-RPC 调用超时 | 1000 ms | |
| `STOP` 回执超时 | 1000 ms | |
| 点位环形队列容量 | 256 | 满即保护停止 |
| 停发死区 | 100 ms | Streaming 中这么久没有新点即进 Paused；与 cmdT、推送周期无关 |
| 机械臂静止阈值 | 0.5°/s | 夹爪激活的前置条件 |
| cmdT 缩短冷却 | 200 ms | |
| `MoveGripper` 的 `max_time` | 30000 ms | 也是夹爪运动的超时 |
| 夹爪完成判定的稳定时间 | 300 ms | |
| `ActGripper` 等激活 | 3 s | |
| 激活时等故障清除 | 1 s | `ResetAllError` 之后 |
| 夹爪目标定时器 | 20 ms | |
| `~/status` 检查周期 | 100 ms | 变化即发，否则 1 Hz |

### ROS 接口

名称与类型保持现状，上层（MoveIt 配置、调用方）不用改；唯一的变化是复位改由激活顺带，因此去掉 `~/reset_error` 服务与
launch 参数 `activate_hardware`（开机不再自动激活）。

单台机械臂；`<ns>` 是 launch 的 `namespace`，`<p>` 是 `tf_prefix`。多机靠命名空间与 `tf_prefix` 隔离。

launch `fr_control.launch.py` 参数：`model`（默认 `fairino5_v6`）、`tf_prefix`、`namespace`、`use_mock_hardware`（默认 true）、
`initial_positions_file`、`use_world_tf`、`world_origin_xyz`、`world_origin_quat`、`launch_rviz`、`ip`、`cmd_t_ms`（默认 8；
controller_manager 以 1000 / `cmd_t_ms` Hz 运行）、`rt_priority`（0 关；>0 时普通指令线程与即时指令线程用 `SCHED_FIFO`，没有权限则告警照常运行）、
`allow_unverified_version`、`allow_unknown_model`、`fk_check`、`fk_position_tolerance_mm`（默认 10）、`fk_angle_tolerance_deg`（默认 1）、
`mock_gpio_commands`、`gripper`（`none` / `pgi140`）、`gripper_index`（默认 1）。
`<hardware>` 参数可随实现调整（xacro 在本包内）。

启动顺序（真机）：硬件停在 Inactive，JTC 以未激活状态加载。操作者激活硬件（激活时复位），再激活 JTC。激活失败只是一条错误日志，
进程与服务仍在线。mock 直接全部启动。

ros2_control 接口（mock 与真机同名）：

| 接口 | 真机 | mock |
|---|---|---|
| 6 个关节 `<p><joint>`：命令 `position`；状态 `position`、`velocity` | 插件 | 回环 |
| `<p>fr_status/fault_class`（状态） | 0 / 1 / 2 / 3 | 恒 0；`mock_gpio_commands` 时可写 |
| `<p>speed_scaling/speed_scaling_factor`（状态） | 1.0；夹爪忙时 0.0 | 恒 1.0；同上 |
| `<p>left_finger_joint`（`gripper:=pgi140`）：状态 `position`（m，单侧行程 0–0.04）、`velocity`（恒 0） | 插件 | 另有命令 `position`、`max_effort` |

插件节点 `<ns>/<p>fr_robot_hw`（挂在 controller_manager 的执行器上，硬件任何生命周期状态下都在）。
`~/gripper/activate`、夹爪 action、`~/status` 定时器各在一个独立的 MutuallyExclusive 回调组：

- `~/gripper/activate`（`std_srvs/Trigger`，有夹爪时）：已激活、夹爪忙、机器人故障、保护停止、机械臂在动（任一关节 > 0.5°/s
  或普通指令线程不在 Idle）、未 configure、无新鲜状态帧时拒绝；夹爪故障不拒绝（激活就是清除夹爪故障的办法）。否则激活并等
  状态帧报激活且无故障，最多 3 s；期间机械臂保持不动
- `<ns>/gripper_controller/gripper_cmd`（`control_msgs/action/ParallelGripperCommand`，有夹爪时；mock 由
  `parallel_gripper_action_controller` 提供同名 action）：
  - 拒绝：position 不是恰好一个有限值；硬件非 Active；夹爪不可用
  - 开度 m → %：÷ 0.04 × 100，四舍五入，限在 0–100；力：effort N ÷ 1.4 = %，四舍五入，限在 1–100，未给有效正数时 20 %；
    速度忽略，协议固定发 50 %
  - 一次一个目标：新目标被接受时旧目标立即 ABORTED；旧目标已发出的运动走完后才发新目标
  - 等待：机械臂在动时目标等它停下，不限时
  - 取消：未发出的永不执行；已发出的立即 CANCELED，运动照样走完
  - 结果：标志位 1 → SUCCEEDED（`reached_goal`）；2 → SUCCEEDED 且 `stalled = true`；3 或其他 → ABORTED；
    控制箱错误码或 30 s 未完成 → ABORTED；硬件停用、机器人故障、夹爪不可用或夹爪被重新激活时，未发出的目标 ABORTED，
    已发出的在运动结束时 ABORTED。结果的 `state.position` 为结束时的开度
- `~/status`（`diagnostic_msgs/DiagnosticStatus`，QoS `transient_local` 深度 1）：`read()`/`write()` 不发布
  - `name` 为硬件组件名，`hardware_id` 为控制箱 IP
  - `level`：OK；WARN（未连接，或控制箱可达但硬件 Unconfigured）；ERROR（任一故障）
  - `message`：一句话，如 `robot fault: main_code=1 sub_code=149, ...`；链路断开只说“链路中断”，可能原因含控制箱掉电
  - `values`：`fault_class`、`main_code`、`sub_code`、`enabled`、`estop`、`safety_stop0`、`safety_stop1`、`hardware_state`
    （unconfigured / inactive / active / finalized）、`link`（up / down）、`servo_stream`（硬件非 Active 为 off；Streaming 为
    streaming；Idle 与夹爪状态为 paused）、`arm_commands`（夹爪忙为 `paused (gripper busy)`，否则 `accepted`）；有夹爪时另有
    `gripper_active`、`gripper_fault`、`gripper_motion_done`、`gripper_position_source`（frame / held_during_motion /
    inferred_open_after_activation / unknown_not_active）、`gripper_busy`、`gripper_command_failures`；然后是
    `servo_queue_len`、有夹爪时 `gripper_position`（%）、`last_frame_age_ms`、`since`（当前状态开始时刻，UTC）、`previous`
    （上一个故障及其起止时刻）
  - 来自状态帧的值在没有新鲜状态帧时为 `unknown`；`last_frame_age_ms` 从未收到帧时为 `none`；`previous` 初值为 `none`
  - 发布：每 100 ms 检查一次，`level`、`message` 或 `servo_queue_len` 之前那些键的值变化时立即发，否则 1 Hz

夹爪开度的上报：帧报“0 %、未完成”时，以及目标不为 0 % 而发出后帧还没报过非 0 开度时，沿用上一个已知开度；
未激活时与激活后尚无读数时报全开（外轮廓最大，碰撞检查偏保守）。

configure 与 activate 时的检查：控制箱型号必须对应 launch 的 `model`（`allow_unknown_model` 放行未知型号）；软件版本在白名单内
（`allow_unverified_version` 放行）；法兰核对（`fk_check` 可关）——从 `HardwareInfo::original_xml` 用 KDL 建 `<p>base_link` →
`<p>flange` 的链，算状态帧关节角的正运动学，与状态帧法兰位姿比较：位置差取欧氏距离，≤ `fk_position_tolerance_mm`；
姿态差取 R_fkᵀ·R_frame 的转角，≤ `fk_angle_tolerance_deg`。activate 时再做一次。

## 子代理与上下文

| 子代理 | 可读 | 不读 |
|---|---|---|
| 接口解析库 | 本文；现有 `fr_client_library`；`docs/sdk_quirks.md`；`docs/plans/20261013-kiss-refactor.md`（xmlrpc-c / libcurl 的已知坑）；工作区 `references/`（官方 SDK、文档） | 旧插件 |
| 驱动 | 本文；新 `fr_client_library` 的头文件；`fr_robot_driver` 的 `urdf/`、`launch/`、`config/`；`fr_description`；工作区 `references/ros2_control` | 旧插件代码与测试（第 2 步已删）；`docs/sdk_quirks.md`、`docs/fault_handling.md`、`docs/architecture.md`、`TODO.md`、旧计划、各 README |

驱动需要而本文没有的事实，回到本文补，由维护者审阅，不让写驱动的子代理自己去旧资料里找。

## Approach

每步一个或几个 PR，大小控制在维护者一次读完（几百行以内），合入前由维护者审阅。测试的预期值从需求推出，不从运行结果反推。

1. ~~维护者审定本稿~~（2026-12-01）
2. 在本分支直接替换：删除旧插件（`fr_robot_driver` 的 `src/`、`include/`、`test/` 与 `fr_robot_driver.xml`），mock 管线照常可用
3. 接口解析库子代理：按“接口解析库对驱动的约定”重写，xmlrpc-c + libcurl；协议级假控制器；单元测试。旧库的代码与测试
   全部删除，测试按本文重写，不沿用旧测试。新依赖写进 `package.xml`，需重建开发镜像
4. ~~确认 JTC 行为~~（2026-12-02，见“JTC 配置”）；`config/controllers.yaml` 的 JTC 加 `interpolate_from_desired_state: true`，
   并入第 5 步
5. 驱动子代理：线程、三缓、状态机、插件、ROS 接口；对假控制器的测试。新依赖 `kdl_parser`，需重建开发镜像
6. 真机：伺服轨迹、取消、故障与激活时复位、急停、夹爪。控制箱地址取 `$FR_ROBOT_IP`；访问经 `flock /tmp/fr_robot_<ip>.lock`；
   运动前确认有人在急停旁与允许的运动范围；夹爪指令与激活（含复位）只由操作者发起
7. README、`docs/architecture.md`、`docs/fault_handling.md`、`AGENTS.md` 的文档地图改写

## 不在范围

- passthrough 样条；跟随监控（不做）；20005 / 20007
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
