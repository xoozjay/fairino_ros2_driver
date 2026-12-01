# 重写真机驱动

- Status: draft

本次重写针对真机驱动的实现，也就是以 fr_robot_driver/src/fr_robot_hardware_interface.cpp 为主的驱动内容。

为什么需要重写？
AI Slop, bad architecture with short-sight decision by me.

现状的具体问题（2026-12-01 走读）：一个类承担硬件接口、ROS 节点、夹爪 action、两个服务、状态话题、清理与链路监视线程
（约 70 个成员、15 个原子量、3 把锁）；夹爪激活走执行器线程、夹爪运动走独立线程，同一件事两条路；
实时线程上新建并 join 清理线程；夹爪抢占会清掉新目标（审计 A1）。这些都不是固件逼出来的。

## Goal

- 一个驱动支持两种运动：JTC 标准轨迹插补 + 高频伺服（逐点转发）；passthrough 样条（整条轨迹交给控制箱）
- 线程、状态与“什么状态下允许发什么指令”简单到维护者能完整审阅；每条规则只在一处实现
- 故障原则不变：故障即停发、如实上报、绝不自动复位，恢复由操作者发起

## Done when

- `./scripts/check.sh` 通过；新插件经维护者逐个 PR 审阅后合入
- 真机（mock 与真机同一组检查）：一条轨迹到达终点；运动中取消不触发保护停止；机器人故障停发并经 `reset_error` 恢复；
  急停后报链路中断、控制箱重启后 configure → activate 恢复；夹爪开、合、夹住；（若在范围内）一条样条轨迹执行到终点
- 旧插件、`GripperSender` 与只为旧插件存在的代码和文档删除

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

控制箱内部以 1ms 左右为RT周期，与主机相连时仅有晶振漂移<100ppm
控制箱内部以 6ms 更新状态帧，以 8-100ms 周期发送状态帧，默认 8ms。
控制箱内部以 1ms 插补所有的机械臂运动。另有一个 255 长度的运动等待执行命令队列。由于固件实现问题，每1000次左右会丢一拍（1ms / 1.001s），导致按时间发送会积压。

工业机械臂夹爪与机械臂互斥。运动中夹爪指令等待、夹爪运动时运动阻塞。

急停一般是掉电，网络请求全部无回应。

20004、8080 同一时刻只服务一个客户端（现驱动实测）。

## 设计

由此我们需要实现一个统一的驱动，分别用于 JTC 的标准轨迹插补+高频伺服运动；passthrough 样条运动。
下面主要说明伺服部分，不过大部分实际是通用的。

我们尽量拆分文件。

### 分层

然后是接口解析库，对接口的封装放这里，不要耦合。

| 层 | 内容 | 依赖 |
|---|---|---|
| 接口解析库（`fr_client_library`） | 状态帧解析、XML-RPC 编解码与长连接、8080 文本帧；三个网络线程 | C++17、POSIX；不依赖 ROS |
| 驱动（`fr_robot_driver`） | 硬件插件（生命周期、`read()`/`write()`）；ROS 接口（服务、action、`~/status`）单独成文件 | ros2_control、rclcpp |

现库中已在真机上跑通、可直接沿用的：`frame_parser`、`robot_state_384`、`tcp_socket`、`http_connection`、`xmlrpc_codec`、
`instant_command` 的帧格式。是否沿用见 D2。

### 线程

我们在网络IO上需要三个线程，分别负责状态帧解析、普通指令发送、即时指令临时发送。

| 线程 | 做什么 | 会阻塞吗 | 连接 |
|---|---|---|---|
| 实时线程（controller_manager） | `read()`：从三缓取最新帧、更新接口；`write()`：故障判定、步长检查、把点位放进环形队列 | 不会 | 无 |
| 执行器线程（controller_manager） | 生命周期回调；服务与 action 回调；`~/status` 定时器。网络请求一律交给普通指令线程，带超时等结果 | 只在非实时回调里等 | 无 |
| 状态帧线程 | 收 20004、解析、写三缓；超时写入“链路断开” | 只在 socket 上等 | 20004 |
| 普通指令线程 | 状态机：伺服、样条、夹爪、复位与查询，全部 XML-RPC 都从这里发 | 每次调用等应答 | 20003，一条长连接 |
| 即时指令线程 | STOP 等即时指令（见 D5） | 等回执 | 8080 |

规则：

- 实时线程不建线程、不 join、不等锁、不做网络；`on_deactivate`/`on_error` 也一样（它们由 ros2_control 在实时线程上同步调用）：
  只置标志并唤醒普通指令线程（信号量），由后者停发、结束伺服会话
- 执行器线程不直接碰 socket；要发的指令以请求形式交给普通指令线程
- 20003 只有一条连接、一个线程：互斥由状态机保证，不靠多连接隔离

```mermaid
flowchart LR
    rt["实时线程<br/>read / write"]
    ex["执行器线程<br/>生命周期、服务、action"]
    st["状态帧线程"]
    cmd["普通指令线程<br/>状态机"]
    ins["即时指令线程"]
    box["控制箱"]
    tb[("三缓")]
    ring[("点位环形队列")]
    req[("请求队列")]
    box -->|20004| st --> tb
    tb --> rt
    tb --> cmd
    rt --> ring --> cmd
    ex --> req --> cmd
    cmd -->|20003| box
    rt -.->|停用时| cmd
    ex --> ins
    cmd --> ins
    ins -->|8080| box
```

### 状态帧线程

状态帧使用三缓。请注意机械臂急停或掉电问题，超时就认为进入了急停状态并更新（强制写入）状态。

- 接收用带超时的 `recv`：超过 N 个状态周期没有完整帧，线程自己向三缓写一份“链路断开”的快照（带断开时刻），
  不等下一帧；读者只看快照，不用各自判超时
- 三缓是单写单读。读者有三个：实时线程、普通指令线程（队列长度、夹爪标志、故障位）、`~/status` 定时器。见 D3
- 判新帧用接收时刻与帧计数是否变化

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

状态与转移：

| 状态 | 进入 | 做什么 | 离开 |
|---|---|---|---|
| Idle | 启动；伺服会话结束；样条或夹爪完成且无伺服会话 | 只处理复位、查询、夹爪激活 | 激活 → Streaming；样条请求 → Spline |
| Streaming | 硬件激活（`ServoMoveStart`） | 环形队列有点就发 `ServoJ`；固件队列 > 0 时本段 cmdT − 1 ms，冷却 200 ms | 点位不变且已到位 → Paused；停用或故障 → Halted |
| Paused | 点位不变且已到位（参数可关） | 不发 `ServoJ`；固件队列排空后可接夹爪请求 | 新点位 → Streaming；夹爪请求 → Gripper |
| Gripper | 夹爪运动或激活请求，且固件队列为空 | 发 `MoveGripper` / `ActGripper`，按状态帧判断完成 | 完成或超时 → Paused（或 Idle） |
| Spline | 样条请求，且无伺服会话 | `NewSplineStart` → 逐点 `NewSplinePoint` → `NewSplineEnd`，按状态帧判断到达 | 到达、取消（经 8080 STOP）或故障 → Idle |
| Halted | 停用、故障、链路断开 | 清空环形队列与请求队列，不发运动指令；无故障的主动停用先请求 STOP 清空固件队列，再 `ServoMoveEnd` | 操作者重新激活 → Streaming |

- 夹爪与运动的互斥就是这张表：Gripper 只能从 Paused/Idle 进入，Streaming 与 Spline 期间夹爪请求排队或拒绝（见 D7）
- 夹爪期间实时线程把 `speed_scaling` 置 0，JTC 轨迹暂停；期间收到变化的点位怎么办见 D7
- 复位（`ResetAllError`）只在 Idle/Halted 受理（硬件非 active）
- 20003 传输出错：状态机进 Halted 并报通信故障，不重试（请求可能已送达）
- 一次调用可能长时间阻塞（如样条的到位阻塞点、夹爪运动中的第二条 `MoveGripper`）：阻塞期间唯一的停止手段是 8080 STOP，
  所以停止不能排在这个线程后面

### 即时指令线程

即时指令特殊情况启用。

- 用途：无故障的主动停用时清空固件队列；样条取消；（可选）样条的暂停 / 继续
- 发后等回执；超时判通信故障并断开，避免积压的指令延后执行

### 实时线程

- `read()`：取三缓最新快照 → 链路断开则报通信故障；否则按故障位分级，更新关节、`fault_class`、`speed_scaling`；
  有故障立即让普通指令线程停发
- `write()`：有故障返回 `DEACTIVATE`；单周期步长检查（URDF 速度限位 × cmdT，超限即保护停止）；点位入环形队列
- 接口句柄在 configure 时缓存，`read()`/`write()` 不做字符串拼接与按名查找
- 命令单位在插件边界统一换算（ROS 弧度，控制箱度）

### JTC 配置

由于发送指令到状态帧回报到达有无法消除的延迟（网络+控制箱20ms，机械臂自身控制惯性80-110ms不等），JTC 需要配置 open_loop_control，以防中断轨迹的回跳。

- 开环后 JTC 不再用反馈判断跟随误差，跟随监控需由驱动自己做（比较反馈与约 τ 之前发出的命令），见 D9
- 待确认：jazzy 的 JTC 在 `open_loop_control` 下取消/中止时的保持点是否取上一条命令（若仍取反馈，回跳照旧）

### 故障与恢复

| 情况 | 检测 | 驱动做什么 | 恢复 |
|---|---|---|---|
| 机器人故障（故障码、碰撞、安全停止、掉使能） | 状态帧 | 停发；`write()` 返回 `DEACTIVATE` → Inactive | 操作者排除原因 → `reset_error` → 激活 |
| 保护停止（单周期步长超限） | `write()` | 同上；控制箱未见到该指令 | 操作者重新激活 |
| 链路断开（含急停掉电） | 三缓里的“链路断开”快照 | 停发；见 D6 | 控制箱在线后操作者 configure → activate |

- 驱动不复位、不使能、不下使能、不写负载与工具；链路断开后只读重连 20004，让 `~/status` 显示控制箱回来后的自报状态

### ROS 接口

保持现有名称与类型（见 D1），上层（MoveIt 配置、调用方）不用改：

- gpio `<tf_prefix>fr_status/fault_class`、`<tf_prefix>speed_scaling/speed_scaling_factor`
- `~/status`（`DiagnosticStatus`，`transient_local`）、`~/reset_error`、`~/gripper/activate`、`<ns>/gripper_controller/gripper_cmd`
- 新增：样条的入口（见 D8）

## 待决定

每项给出选项，推荐项在前。维护者在此批注后本稿转为 approved。

| # | 问题 | 选项 |
|---|---|---|
| D1 | 对上层的 ROS 接口 | ① 保持现有名称与类型，只新增样条入口 ② 重新设计 |
| D2 | 接口解析库 | ① 沿用已在真机跑通的帧解析、XML-RPC 编解码与长连接、8080 帧格式，重写线程与状态机 ② 全部重写 ③ XML-RPC 改用 xmlrpc-c + libcurl（需重新真机验证） |
| D3 | 三缓的多个读者 | ① 状态帧线程写两份：三缓给实时线程，加锁副本给其他读者 ② 每个读者一个三缓 ③ seqlock，一份数据多读者 |
| D4 | 夹爪是否进第一版 | ① 第一版只做伺服与故障，夹爪第二步 ② 一起做 |
| D5 | 8080 的连接时机 | ① configure 时连上并一直持有（同现状；占用期间其他工具连不上） ② 需要时才连 |
| D6 | 链路断开后的生命周期 | ① 同现状：`ERROR` → Unconfigured，须重新 configure（急停掉电后所有连接都已失效） ② `DEACTIVATE` → Inactive，靠自动重连恢复连接 |
| D7 | 夹爪运动期间收到变化的点位 | ① 保持上一点（同现状，JTC 已因 `speed_scaling = 0` 暂停，只有不认缩放的控制器会走到这里，夹爪完成后由步长检查拦下） ② 立即保护停止 |
| D8 | 样条的入口 | ① 插件节点提供独立的 `FollowJointTrajectory` action，执行时 JTC 须停用 ② 仿 UR 的 passthrough 控制器，经接口把轨迹交给硬件 ③ 第一版不做 |
| D9 | 开环后的跟随监控 | ① 驱动比较反馈与 τ 前的命令，超差保护停止，τ 与容差真机标定 ② 第一版不做，只靠控制箱碰撞检测 |
| D10 | 新旧插件并存方式 | ① 新插件用新名字，launch 参数切换，真机验证通过后删旧的 ② 新分支直接替换 |
| D11 | 版本与端口 | ① 仍以 3.8.4 为准，只用 20004 / 20003 / 8080 ② 引入 20005 / 20007（需改 AGENTS.md 的版本锁定，并重新验证） |
| D12 | `docs/sdk_quirks.md` | ① 本稿“前提”一节作为设计依据，sdk_quirks 按“固件事实 / 排查过程”重写，另立计划 ② 保持现状，只作参考 |

样条的已知约束（D8 的依据，SDK 3.8.4 文档 `CPPRobotMovement.rst`“新样条运动”）：`NewSplinePoint` 只收速度百分比与
平滑半径，不收时间戳；`blendR = -1` 是到位阻塞。JTC 轨迹的时间参数化无法原样传给控制箱，执行时长由控制箱决定。

## Approach

每步一个或几个 PR，每个 PR 控制在维护者一次读完的大小（几百行以内），合入前由维护者审阅。
测试的预期值从需求推出，不从运行结果反推；假控制器沿用 `fr_robot_driver/test/fake_controller.hpp`。

1. 维护者批注“待决定”，本稿转为 approved
2. 接口解析库：状态帧线程（三缓、超时写入）、普通指令线程的 Idle / Streaming / Paused / Halted、即时指令线程；单元测试
3. 新插件：生命周期、`read()`/`write()`、故障与恢复、`~/status`、`reset_error`；mock 与假控制器测试
4. 真机：伺服轨迹、取消、故障与复位、急停（维护者在急停旁）
5. 夹爪：Gripper 状态、action、激活服务；真机开、合、夹住
6. 样条（若 D8 不为 ③）
7. 切换默认插件；删除旧插件与 `GripperSender`；更新 README、`docs/architecture.md`、TODO.md

## 不在范围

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
