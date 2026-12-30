# 架构

本仓库各包、进程、线程与控制箱之间的关系。图用 Mermaid 写成（GitHub 与多数 Markdown 预览直接渲染）。
图只画结构与数据流；故障分级与恢复见 [fault_handling.md](fault_handling.md)，用法见各包 README，设计的取舍见
[plans/architecture.md](plans/architecture.md)。

## 1. 系统上下文

一台机械臂对应一套 ros2_control 进程与一台法奥控制箱。驱动只经三个 TCP 端口与控制箱通信，不链接厂商 SDK（`libfairino`）。

```mermaid
flowchart LR
    subgraph upper["上层"]
        moveit["move_group<br/>fr_moveit_config"]
        app["应用 / 脚本<br/>action 客户端"]
        op(["操作者<br/>ros2 control CLI、gripper/activate、<br/>急停按钮"])
    end

    subgraph host["主机：每台机械臂一个 ros2_control_node（命名空间 &lt;ns&gt;）"]
        cm["controller_manager<br/>JSB、JTC"]
        plugin["FrRobotHardwareInterface<br/>fr_robot_driver 插件与三个网络线程"]
        hwnode["节点 &lt;tf_prefix&gt;fr_robot_hw<br/>~/status、夹爪服务与 action"]
        lib["fr_client_library<br/>协议解析与封装，无线程，不依赖 ROS"]
        cm <-->|"命令 / 状态接口"| plugin
        plugin --- hwnode
        plugin --> lib
    end

    subgraph box["法奥控制箱（软件版本 3.8.4）"]
        p20003["TCP 20003<br/>XML-RPC"]
        p20004["TCP 20004<br/>状态帧"]
        p8080["TCP 8080<br/>即时指令"]
        fw["固件运动队列<br/>最多 255 段，1 kHz 插补"]
        p20003 --> fw
        p8080 -->|STOP 清空| fw
    end

    arm["FR 机械臂"]
    grip["PGI-140 夹爪<br/>挂在控制箱上"]

    moveit -->|FollowJointTrajectory| cm
    moveit -->|ParallelGripperCommand| hwnode
    app --> cm
    app --> hwnode
    op --> hwnode
    op --> cm
    lib -->|"ServoJ、MoveGripper、<br/>ResetAllError、查询"| p20003
    p20004 -->|状态帧| lib
    lib -->|"STOP（无故障停用、保护停止）"| p8080
    fw --> arm
    fw -->|"MoveGripper，与 ServoJ 轮流执行"| grip
    op -.->|"急停：控制箱断电"| box
```

| 端口 | 方向 | 内容 | 主机侧 |
|---|---|---|---|
| 20003 | 请求 / 应答 | XML-RPC over HTTP/1.1 长连接（满 30 个请求或空闲 13 s 后换连接，不隐式重发） | `RobotApi`，只由普通指令线程使用 |
| 20004 | 控制箱推送 | 状态帧（3.7.6 起只追加字段，888–2075 B），按前缀取驱动用到的字段 | `StateStream`，状态帧线程；控制箱只服务一个客户端 |
| 8080 | 请求 / 回执 | 即时指令，驱动只用 STOP | `InstantChannel`，即时指令线程；控制箱只服务一个客户端 |

## 2. 包与依赖

```mermaid
flowchart BT
    subgraph repo["本仓库 src/fairino_ros2_driver"]
        lib["fr_client_library<br/>协议解析库 + 工具 fr_probe<br/>测试用假控制器 fr_fake_controller"]
        desc["fr_description<br/>参数化 URDF 宏，12 个型号"]
        grip["gripper_dahuan_pgi140<br/>夹爪 URDF 宏"]
        drv["fr_robot_driver<br/>硬件插件、URDF ros2_control 宏、launch、控制器配置"]
        mv["fr_moveit_config<br/>SRDF、OMPL + Pilz、move_group launch"]
    end

    subgraph ext["外部（ROS 2 Jazzy）"]
        rc["ros2_control<br/>hardware_interface、controller_manager"]
        ctl["joint_state_broadcaster<br/>joint_trajectory_controller<br/>parallel_gripper_controller（mock）"]
        rcl["rclcpp、rclcpp_action、kdl_parser<br/>control_msgs、diagnostic_msgs、std_srvs"]
        mi["MoveIt 2<br/>pilz_industrial_motion_planner"]
        net["xmlrpc-c、libcurl"]
    end

    lib --> net
    drv -->|链接| lib
    drv -->|xacro 引用| desc
    drv -.->|运行时| grip
    drv --> rc
    drv --> rcl
    drv -.->|运行时| ctl
    mv --> desc
    mv --> drv
    mv --> grip
    mv --> mi
```

- `fr_client_library` 只做协议：状态帧解析（原始布局与裁剪后的 `RobotState` 分开定义，由一个解析函数映射）、XML-RPC
  方法封装、8080 文本帧、型号与版本映射。不持有线程，所有调用可能阻塞，由调用方放在合适的线程里
- 假控制器 `fr_fake_controller`（模拟 20004、20003、8080）只在测试构建时编译并导出，供库与驱动的测试共用
- `fr_robot_driver/urdf/fr_controlled.urdf.xacro` 把 `fr_description` 的机械臂宏、可选的夹爪宏与 `fr_ros2_control.xacro`
  拼成 controller_manager 读取的一份 URDF；mock 与真机只差 `<hardware>` 一节。法兰核对用 KDL 从这份 URDF 建
  `<p>base_link` → `<p>flange` 的链

## 3. ROS 图（单台机械臂，真机分支）

`<ns>` 为 launch 的 `namespace`，`<p>` 为 `tf_prefix`。多机时每台机械臂各有一份下图（第 9 节）。

```mermaid
flowchart LR
    subgraph proc["ros2_control_node（/&lt;ns&gt;/controller_manager）"]
        direction TB
        subgraph rt["实时控制循环，1000 / cmd_t_ms Hz"]
            jsb["joint_state_broadcaster"]
            jtc["joint_trajectory_controller<br/>speed_scaling、interpolate_from_desired_state"]
            hw[["FrRobotHardwareInterface<br/>组件 &lt;p&gt;fr_robot"]]
        end
        node["节点 /&lt;ns&gt;/&lt;p&gt;fr_robot_hw<br/>挂在 controller_manager 的执行器上"]
        hw --- node
    end

    rsp["robot_state_publisher"]
    mg["move_group"]

    jtc -->|"&lt;p&gt;*_joint/position（命令）"| hw
    hw -->|"关节 position、velocity、effort、effort_target<br/>&lt;p&gt;fr_status/fault_class<br/>&lt;p&gt;speed_scaling/speed_scaling_factor<br/>&lt;p&gt;left_finger_joint/position"| jsb
    hw -->|状态接口| jtc

    jsb -->|"/&lt;ns&gt;/joint_states<br/>/&lt;ns&gt;/dynamic_joint_states"| rsp
    jsb -->|"/&lt;ns&gt;/joint_states"| mg
    rsp -->|"/tf、/tf_static"| mg
    mg -->|"action /&lt;ns&gt;/joint_trajectory_controller/<br/>follow_joint_trajectory"| jtc
    mg -->|"action /&lt;ns&gt;/gripper_controller/gripper_cmd"| node

    node <-->|"~/emergency_stop（Bool，20 ms）<br/>仅 emergency_peers 非空时订阅对方"| peer["同单元另一台机器的<br/>插件节点"]
    node -->|"~/status<br/>DiagnosticStatus，transient_local"| obs(["rqt_runtime_monitor<br/>上层监控"])
    opr(["操作者"]) -->|"~/gripper/activate（Trigger）"| node
```

接口的取值与语义见 [fr_robot_driver/README.md](../fr_robot_driver/README.md)“接口”一节。

## 4. 驱动内部：线程

```mermaid
flowchart LR
    rt["实时线程<br/>read / write"]
    ex["执行器线程<br/>生命周期、服务、action、~/status"]
    st["状态帧线程<br/>StateReceiver"]
    cmd["普通指令线程<br/>CommandWorker 状态机"]
    ins["即时指令线程<br/>InstantWorker"]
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

| 线程 | 做什么 | 会阻塞吗 |
|---|---|---|
| 实时线程（controller_manager） | `read()`：取本线程那份三缓的快照、更新接口；`write()`：把变化的点位放进环形队列 | 不会：无锁、不分配内存、不做网络 |
| 执行器线程（多线程执行器） | 生命周期回调；夹爪服务、action、`~/status` 定时器、`~/emergency_stop` 收发（各在独立的回调组）。对方的急停以原子的“最近一次正常上报时刻”交给实时线程，执行器停顿时按急停处理。网络请求交给普通指令线程，带截止时刻等结果 | 只在非实时回调里等 |
| 状态帧线程 | 从 `on_init` 起连着 20004；解析成裁剪后的状态，写三个读者各自的三缓；超时写入“链路断开”快照并给断开计数加一；断开后每 2 s 重连 | 只在 socket 上等 |
| 普通指令线程 | 状态机（第 5 节）；全部 XML-RPC 从这里发 | 每次调用等应答 |
| 即时指令线程 | 停用或保护停止时立即发 STOP，不等在途的 `ServoJ`；再应普通指令线程的要求补发一次 | 等回执 |

- 三个网络线程在 `on_init` 创建、析构时结束，生命周期内不新建线程
- `on_deactivate`、`on_error` 可能在实时线程上同步调用，只置标志、唤醒普通指令线程（信号量）
- 普通指令线程由 `write()`（新点位）、请求入队、状态帧线程（每帧）唤醒；Streaming 中最晚在停发死区结束时醒来
- ros2_control 保证生命周期回调与 `read()`/`write()` 不并发（组件锁，抢不到就跳过本周期）
- 执行器那份三缓可能被多个回调并发读，读时加锁

## 5. 普通指令线程的状态机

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

| 状态 | 做什么 |
|---|---|
| Offline | 无连接 |
| 无会话 | 不发运动指令；受理查询、夹爪激活、activate（含复位）、cleanup |
| Paused | 有伺服会话，不发 `ServoJ`；受理夹爪目标与激活 |
| Streaming | 点位一到就发 `ServoJ`；状态帧的固件队列长度 > 0 时本段 cmdT − 1 ms（不小于 1 ms），之后 200 ms 内不再缩短 |
| 夹爪待发 | 置“夹爪忙”，`read()` 输出 `speed_scaling = 0`；等 `write()` 确认同一周期点位没变 |
| 夹爪 | 发一次 `MoveGripper` 或 `ActGripper`，按状态帧判定结束；不可中断 |
| Stopping | 依次：清空点位队列与未开始的请求；从 Streaming 进入且无故障时发 STOP 并等回执；`ServoMoveEnd` |

停流有两次 STOP，互为保险。第一次：`on_deactivate`、`on_shutdown` 或 `write()` 的保护停止在置标志后直接唤醒即时指令线程，
与 20003 上在途的调用并行（仅 Streaming 且无故障时）。第二次：在途的 `ServoJ` 可能在第一次之后才到控制箱，所以普通指令线程
等它返回、清空点位队列后，在 Stopping 中再发一次。

伺服与夹爪之间没有直接转移，都经 Idle。夹爪期间收到停用、故障或保护停止，记下，夹爪结束回到 Paused 后再进 Stopping。
普通指令线程自己因故障结束伺服会话时，`write()` 看到标志并返回 `DEACTIVATE`。

## 6. 一个控制周期

```mermaid
flowchart TD
    R0([read]) --> R1{"快照为链路断开，<br/>或断开计数变了?"}
    R1 -->|是| RC["fault_class = 3<br/>return ERROR → on_error → Unconfigured"]
    R1 -->|否| R2["按故障字段分级，发布关节、fault_class、<br/>speed_scaling（夹爪忙时 0）、夹爪开度"]
    R2 --> R3{"有故障?"}
    R3 -->|是| R4["唤醒普通指令线程停发"] --> ROK([return OK])
    R3 -->|否| ROK

    W0([write，仅 Active]) --> W1{"有故障、联动急停、保护停止，<br/>或会话已因故障结束?"}
    W1 -->|是| WD["return DEACTIVATE → Inactive<br/>controller_manager 停用 JTC"]
    W1 -->|否| W2{"夹爪待发 / 夹爪?"}
    W2 -->|"待发：点位变了"| W3["撤销夹爪待发"] --> W4
    W2 -->|"待发：点位没变且本周期已输出 0"| WC["确认"] --> WOK([return OK])
    W2 -->|"夹爪：点位变了"| WS["保护停止，return DEACTIVATE"]
    W2 -->|"夹爪：点位没变"| WOK
    W2 -->|否| W4{"本周期是发送周期?<br/>（按 cmdT 整数倍抽取）"}
    W4 -->|否| WOK
    W4 -->|是| W5{"点位变了?"}
    W5 -->|否| WOK
    W5 -->|是| W6{"入环形队列成功?"}
    W6 -->|是| WOK
    W6 -->|"否：普通指令线程跟不上"| WS
```

`write()` 不检查点位数值；上游（JTC、`enforce_command_limits`）负责数值正确。

## 7. 生命周期回调

| 回调 | 线程 | 做什么 |
|---|---|---|
| `on_init` | 主线程 | 读 `<hardware>` 参数、核对 URDF 接口、建 KDL 链；创建并启动三个网络线程（20004 从此一直连着）；建插件节点 |
| `on_configure` | 执行器 | 普通指令线程：连 20003 → `GetSoftwareVersion`（白名单、型号）→ 读推送周期，设链路断开超时 max(3 × 周期, 100 ms) → 等新鲜帧 → 法兰核对 → 读负载与 TCP 记日志 → 连 8080 |
| `on_activate` | 执行器 | 无新鲜帧、急停、联动急停、普通指令线程 3 s 内未回到无会话 → 拒绝；`ResetAllError`，等故障清除（最多 1 s）；法兰核对；再查一次联动急停；命令接口与“上一条点位”设为实际位置；8080 断开则重连，连不上就失败；`ServoMoveStart` → Paused。第 2 步之后失败则请求停用 |
| `on_deactivate` | 实时或执行器 | 置停用标志 → Stopping |
| `on_error` | 实时 | 置标志；返回 SUCCESS → Unconfigured |
| `on_cleanup`、`on_shutdown` | 执行器 | 置 cleanup 标志，普通指令线程回到 Idle 时关闭 20003、8080 → Offline |

## 8. 启动顺序（真机分支）

```mermaid
sequenceDiagram
    autonumber
    participant L as fr_control.launch.py
    participant CM as ros2_control_node
    participant P as 插件
    participant SP as spawner
    participant O as 操作者

    L->>L: xacro → URDF；替换 controllers.yaml 的 __PREFIX__ / __NS__
    L->>CM: 启动（update_rate = 1000 / cmd_t_ms，enforce_command_limits，<br/>组件初始状态 inactive）
    CM->>P: on_init（20004 开始连接）→ on_configure
    Note over CM,P: configure 失败：controller_manager 退出（快速失败）
    L->>SP: 一个 spawner：joint_state_broadcaster（激活）、<br/>joint_trajectory_controller（--inactive）
    O->>CM: set_hardware_component_state fr_robot active
    CM->>P: on_activate（复位、法兰核对、ServoMoveStart）
    O->>CM: set_controller_state joint_trajectory_controller active
```

mock 分支不需要激活这一步，所有控制器直接激活（有夹爪时加 `gripper_controller`）。

## 9. 多机单元

```mermaid
flowchart TB
    subgraph cell["dual_fr_cell.launch.py"]
        subgraph A["命名空间 /alice，tf_prefix alice_"]
            a_cm["controller_manager + 插件"]
            a_rsp["robot_state_publisher"]
        end
        subgraph B["命名空间 /bob，tf_prefix bob_"]
            b_cm["controller_manager + 插件"]
            b_rsp["robot_state_publisher"]
        end
        t_rsp["/table/robot_state_publisher<br/>台面"]
        rviz["RViz（dual_cell.rviz）"]
    end
    tf[("/tf：world → alice_base_link、bob_base_link")]
    ca["控制箱 alice_ip"]
    cb["控制箱 bob_ip"]
    js[("/joint_states")]
    mg["move_group<br/>dual_move_group.launch.py"]

    a_cm --> js
    b_cm --> js
    js --> mg
    mg -->|"轨迹、夹爪目标"| a_cm
    mg -->|"轨迹、夹爪目标"| b_cm
    a_cm <-.->|"~/emergency_stop（仅真机）"| b_cm
    a_cm <--> ca
    b_cm <--> cb
    a_rsp --> tf
    b_rsp --> tf
    t_rsp --> tf
    tf --> rviz
```

每台机械臂由 `fr_control.launch.py` include 一次：话题、服务、action 靠命名空间隔离，TF 帧与关节名靠 `tf_prefix`
隔离，各自一个 controller_manager 与插件实例，连各自的控制箱。例外是关节状态：两臂都发到 `/joint_states`，供一个
`move_group` 使用。型号、基座位姿与夹爪写在 `fr_robot_driver/config/dual_cell.yaml`，驱动与 MoveIt 都读它。

ros2_control 不做碰撞检查，双臂之间的安全靠规划层：`fr_moveit_config` 的 `dual_move_group.launch.py` 用一份含台面与
两臂的 URDF 规划。经 `move_group` 执行的轨迹会排队，两臂不同时动。`dual_cell.launch.py` 同时启动驱动与 MoveIt，保证两边
用同一份单元文件。

急停联动在驱动之间直接进行：两个插件节点互相订阅 `~/emergency_stop`。对方的急停不并入本机的故障分级，由 `write()` 与各个受理指令的
入口单独判断（[fault_handling.md](fault_handling.md) 第二节）。没有居中的监视节点。ros2_control 自带的硬件组联动只在同一个
controller_manager 内有效，这里每台机械臂各有一个，所以用不上。
