# fr_robot_driver

法奥（Fairino）协作机器人的 ros2_control bringup，对标 `ur_robot_driver`（见
`references/Universal_Robots_ROS2_Tutorials` 的 `my_robot_cell_control` 模式）。内部结构见
[docs/architecture.md](../docs/architecture.md)，故障分级与恢复见 [docs/fault_handling.md](../docs/fault_handling.md)。

## 两条管线

1. **mock**：`use_mock_hardware:=true`（默认），`mock_components/GenericSystem`。
   `joint_state_broadcaster` + `joint_trajectory_controller` 完整可用。
2. **真机 / 仿真器**：`use_mock_hardware:=false`，硬件插件 `fr_robot_driver/FrRobotHardwareInterface`
   （依赖 `fr_client_library`，控制箱软件版本 3.8.3、3.8.4；3.8.3 仿真器与 3.8.4.2 真机已验证，见“验证”）。

两条管线的 action、话题与状态接口同名，上层不必区分；差别在“接口”与“夹爪”两节说明。

## 用法

```bash
# 单机（默认 fairino5_v6，mock）
ros2 launch fr_robot_driver fr_control.launch.py

# 指定型号 + tf_prefix + 命名空间
ros2 launch fr_robot_driver fr_control.launch.py \
  model:=fairino3_v6 namespace:=alice tf_prefix:=alice_

# 仿真器或真机（型号必须与控制箱一致）
ros2 launch fr_robot_driver fr_control.launch.py use_mock_hardware:=false ip:=$FR_ROBOT_IP model:=fairino5_v6

# 双机工作台（mock；真机须给出两台控制箱地址 alice_ip:=… bob_ip:=…）
ros2 launch fr_robot_driver dual_fr_cell.launch.py
```

`fr_control.launch.py` 参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `model` | `fairino5_v6` | `fr_description` 机型；真机须与控制箱型号对应 |
| `tf_prefix`、`namespace` | 空 | 多机隔离 |
| `use_mock_hardware` | `true` | |
| `initial_positions_file` | `config/initial_positions.yaml` | mock 的初始位形（场景属性） |
| `use_world_tf`、`world_origin_xyz`、`world_origin_rpy` | | 挂到 `world` 下的位姿（m、rad） |
| `joint_states_topic` | `joint_states` | 多机共用一个话题时给 `/joint_states` |
| `launch_rviz` | `false` | |
| `ip` | `192.168.58.2` | 控制箱地址（仅真机） |
| `emergency_peers` | 空 | 联动急停：同单元其他机器的 `~/emergency_stop` 话题，逗号分隔（仅真机；双机工作台自动填写） |
| `cmd_t_ms` | `8` | `ServoJ` 的 cmdT（整毫秒）；controller_manager 以 1000 / `cmd_t_ms` Hz 运行 |
| `rt_priority` | `0` | >0 时普通指令线程与即时指令线程用 `SCHED_FIFO`；没有权限则告警照常运行 |
| `allow_unverified_version` | `false` | 放行白名单（3.8.3、3.8.4）之外的软件版本 |
| `allow_unknown_model` | `false` | 放行型号表之外的控制箱型号 |
| `fk_check`、`fk_position_tolerance_mm`、`fk_angle_tolerance_deg` | `true`、`10`、`1` | 法兰核对 |
| `mock_gpio_commands` | `false` | mock：给 `fr_status`、`speed_scaling` 加回环命令接口，演练上层的故障处理 |
| `gripper`、`gripper_index` | `none`、`1` | `pgi140` 挂大寰 PGI-140；`gripper_index` 是控制箱上的夹爪编号 |

## 真机：启动与操作

**启动**：硬件停在 Inactive，`joint_state_broadcaster` 激活，`joint_trajectory_controller` 以未激活状态加载。
configure 时依次核对：控制箱型号对应 `model`、软件版本在白名单内、状态帧的法兰位姿与按 URDF（KDL）算出的
正运动学一致（位置 ≤ 10 mm、姿态 ≤ 1°）。**启动时 configure 失败，进程直接退出**，原因看 launch 日志。

本节的 `ros2 control` 命令适用于没有命名空间的单机；有命名空间时都要加 `-c /<ns>/controller_manager`，否则一直等不到服务。

**激活**（由操作者发起；激活时先 `ResetAllError`，等故障清除，最多 1 s）：

```bash
ros2 control set_hardware_component_state <tf_prefix>fr_robot active
ros2 control set_controller_state joint_trajectory_controller active
```

激活拒绝的情形：无新鲜状态帧、状态帧报急停、联动的机器处于急停或失联、复位后故障仍在（含未使能）、法兰核对失败、8080 连不上、上一次停用的收尾
或夹爪运动 3 s 内没有结束（等待期间 `read()` 被跳过，`/joint_states` 不更新）。拒绝只是一条错误日志，进程与服务仍在线。

**停下**：停用 JTC。它把命令留在最后一个点，机械臂停在那里，不回跳：

```bash
ros2 control set_controller_state joint_trajectory_controller inactive
```

需要停用硬件时，先停用 JTC，再停用硬件；恢复时先激活硬件，再激活 JTC。只经服务停用硬件不会停用 JTC
（ros2_control 4.50.0 实测），之后直接重新激活硬件，JTC 会接着写仍在推进的轨迹点。

**不要在运动中取消轨迹**：取消或超出容差时，JTC 保持的是反馈位置（跟随滞后约 130 ms），命令会一步跳回
约“速度 × 130 ms”，被 `enforce_command_limits` 钳成按 URDF 速度限位的反向运动。慢速时跳回量小。
新目标抢占旧目标不回跳（`interpolate_from_desired_state: true`）。

**机型**：`model` 默认 `fairino5_v6`，其他型号须显式给出。

## 接口

ros2_control 接口（mock 与真机同名）：

| 接口 | 真机 | mock |
|---|---|---|
| 6 个关节 `<p><joint>`：命令 `position`；状态 `position`、`velocity`、`effort`（反馈扭矩）、`effort_target`（控制箱的指令扭矩，只在 `/dynamic_joint_states`），均为关节侧 N·m | 插件 | 回环；两个扭矩恒 0 |
| `<p>fr_status/fault_class`（状态） | 0 正常 / 1 机器人故障或保护停止 / 2 急停 / 3 通信故障；只反映本机，不含联动急停 | 恒 0；`mock_gpio_commands` 时可写 |
| `<p>speed_scaling/speed_scaling_factor`（状态） | 1.0；夹爪忙时 0.0（JTC 轨迹时间停住） | 恒 1.0；同上 |
| `<p>left_finger_joint`（`gripper:=pgi140`）：状态 `position`（m，单侧行程 0–0.04）、`velocity`（恒 0） | 插件 | 另有命令 `position`、`max_effort` |

插件节点 `<ns>/<p>fr_robot_hw`，硬件处于任何生命周期状态都在：

- `~/status`（`diagnostic_msgs/msg/DiagnosticStatus`，QoS `transient_local` 深度 1）：状态变化时立即发，否则 1 Hz
  - `level`：OK；WARN（未连接，或控制箱可达但硬件 Unconfigured）；ERROR（任一故障，或联动急停）
  - `message`：如 `ok`、`robot fault: main_code=1 sub_code=149, ...`、`link down (possible controller power off)`、
    `controller reachable, hardware unconfigured`；联动急停写在本机状态之后：`linked emergency stop: <对方话题>`
  - `values`：`fault_class`、`main_code`、`sub_code`、`enabled`、`estop`、`linked_estop`（引起联动急停的对方话题，没有则 `none`）、`safety_stop0`、`safety_stop1`、`hardware_state`、
    `link`、`servo_stream`（off / streaming / paused）、`arm_commands`；有夹爪时 `gripper_active`、`gripper_fault`、
    `gripper_motion_done`、`gripper_position_source`、`gripper_busy`、`gripper_command_failures`；然后 `servo_queue_len`、
    有夹爪时 `gripper_position`（%）、`last_frame_age_ms`、`since`、`previous`。没有新鲜状态帧时，来自状态帧的值为 `unknown`
  - 20004 状态流从进程启动起一直连着，所以 cleanup、链路断开之后 `~/status` 仍显示控制箱自报的状态。此时以 `~/status` 为准：
    cleanup 之后 `joint_state_broadcaster` 发布的是冻结的值；链路断开（`read()` 出错）时 controller_manager 连
    `joint_state_broadcaster` 一起停用，`/joint_states`、`/dynamic_joint_states` 停发，`fault_class` 接口停在出错前的值
- `~/emergency_stop`（`std_msgs/msg/Bool`，每 20 ms）：本机自身是否处于急停或断链，供联动急停使用
- `~/gripper/activate`、`<ns>/gripper_controller/gripper_cmd`：见下节

## 夹爪（大寰 PGI-140）

`gripper:=pgi140` 把 `gripper_dahuan_pgi140` 挂到 `tool0`，多一个关节 `<tf_prefix>left_finger_joint`（开度 = 单侧手指行程，
0 闭合 – 0.04 m 全开；`right_finger_joint` 是 mimic，只出现在 TF）。mock 由 `gripper_controller`
（`parallel_gripper_action_controller`）提供 action；真机由插件节点提供同名同类型的 action
`<ns>/gripper_controller/gripper_cmd`（`control_msgs/action/ParallelGripperCommand`）。

**夹爪与机械臂轮流动**（控制箱的限制）：伺服流进行中控制箱不执行夹爪指令，夹爪运动中不执行 `ServoJ`。驱动只在机械臂
停发（Paused）且控制箱运动队列为空时发夹爪指令；发出前先把 `speed_scaling` 置 0，确认一个周期内机械臂命令没变；
夹爪运动一旦开始，到状态帧报完成为止不让机械臂动。夹爪运动期间机械臂命令变化（不认速度缩放的控制器，如
`forward_position_controller`）按保护停止处理。**使用约定**：机械臂与夹爪顺序执行，等前一个 action 结束再发下一个。

**激活**（只由操作者发起，激活必然张开到满行程，调用前确认手指之间无物、张开路径无障碍）：

```bash
ros2 service call /<ns>/<tf_prefix>fr_robot_hw/gripper/activate std_srvs/srv/Trigger
```

已激活、夹爪忙、机器人故障、急停（含联动急停）、保护停止、机械臂在动、未 configure、无新鲜状态帧时拒绝；夹爪故障不拒绝（激活就是清除夹爪
故障的办法）。等状态帧报激活且无故障，最多 3 s。激活状态属于控制箱，每次控制箱上电一次。

**action 语义**：

- 拒绝：position 不是恰好一个有限值；硬件非 Active；夹爪未激活、报故障或机器人故障
- 开度 m → %（÷ 0.04 × 100，四舍五入，限在 0–100）；力 = effort N ÷ 1.4 %（四舍五入，限在 1–100，未给有效正数时 20 %，
  即 28 N）；速度忽略（PGI-140 忽略速度参数）
- 一次一个目标：新目标被接受时旧目标立即 ABORTED；旧目标已发出的运动走完后才发新目标（控制箱不能打断夹爪运动）
- 等待：机械臂在动时目标等它停下，不限时；取消：未发出的永不执行，已发出的立即 CANCELED、运动照样走完
- 结果：状态帧的完成标志 1 到位 → SUCCEEDED（`reached_goal`）；2 途中受阻（夹住物体）→ SUCCEEDED 且 `stalled = true`；
  3 先受阻后到达（运动中失去物体）或其他 → ABORTED；控制箱错误码或 30 s 未完成 → ABORTED；硬件停用、机器人故障、
  夹爪不可用或被重新激活时，未发出的目标 ABORTED，已发出的在运动结束时 ABORTED
- 夹住之后不可观测：完成标志只在本次运动的时限内变化，之后物体被取走帧仍可能报 2，驱动不报告“是否仍夹着”

**开度**：状态帧的开度（%）× 0.04 m。运动开始后约 0.8 s 内帧报 0 %、之后约每 0.2–0.4 s 更新一次；帧报“0 %、未完成”
时，以及目标不为 0 % 而发出后帧还没报过非 0 开度时，沿用上一个已知开度。未激活时帧报 0 %，与实际位置无关，驱动报
全开（外轮廓最大，碰撞检查偏保守）。`~/status` 的 `gripper_position_source` 说明当前开度来自哪里；上层不要把“报全开”
当作实测开度。

## 故障与恢复

全部由操作者发起，驱动绝不自动复位。详见 [docs/fault_handling.md](../docs/fault_handling.md)。

| 现象 | 驱动做什么 | 恢复 |
|---|---|---|
| 机器人故障（故障码、碰撞、安全停止、掉使能、拖动示教） | 停发，硬件 → Inactive，controller_manager 停用 JTC | 排除原因 → 激活硬件（激活时复位）→ 激活 JTC |
| 保护停止（夹爪运动期间机械臂命令变化；点位队列满） | 同上；控制箱没见到那条命令 | 激活硬件 → 激活 JTC |
| 急停（本硬件：控制箱断电） | 先是链路中断（硬件 → Unconfigured）；控制箱自行上电后报 `main_code=1 sub_code=149`，不断电重启则激活失败 | 断电重启控制箱 → configure → 激活 `joint_state_broadcaster` → 激活硬件 → 激活 JTC |
| 联动急停（`~/status` 的 `linked_estop` 不是 `none`） | 发 `STOP`，硬件 → Inactive，controller_manager 停用 JTC；`fault_class` 不变 | 先恢复引起它的那台 → 激活硬件 → 激活 JTC |
| 链路中断（状态帧超时） | 硬件 → Unconfigured，关闭 20003、8080；controller_manager 停用 `joint_state_broadcaster` 与 JTC；20004 每 2 s 只读重连 | 控制箱在线后 configure → 激活 `joint_state_broadcaster` → 激活硬件 → 激活 JTC |

链路中断的判定：超过 max(3 × 推送周期, 100 ms) 没有状态帧；推送周期 configure 时读取，驱动不修改。

## 验证

mock 与真机分支用同一组检查：

- `ros2 control list_controllers`（有命名空间时加 `-c /<ns>/controller_manager`）全部 `active`（真机：激活硬件与 JTC 之后）
- `ros2 topic echo /<ns>/joint_states --once`（双机工作台：`/joint_states`）为初始位形（真机：为实际位形）
- 发一条 FollowJointTrajectory，读回的关节位置为轨迹终点

真机分支另查：`fr_status/fault_class` 为 0；`ros2 topic echo /<ns>/<tf_prefix>fr_robot_hw/status --once` 为 OK、`link: up`；
停用 JTC 后机械臂停在原处；停用硬件 → 激活硬件 → 激活 JTC 后能再动。
已验证：

- 3.8.3 仿真器（2026-12-02）：启动、激活、轨迹、抢占、运动中停用、cleanup → configure 循环
- 3.8.4.2 真机 FR5 V5.0（2026-12-03，只动 J6）：同上，另有停用 JTC 停在原处、J6 ±45° 连续往返 240 s（跟随滞后 138–141 ms、
  固件队列 ≤ 1）
- 3.8.4.2 真机 FR5 V6.0 + PGI-140（2026-12-03，操作者协助）：夹爪激活、开合、夹住（`stalled`）、抢占、与机械臂互斥、取消；
  拖动示教判为机器人故障并经激活恢复；拔网线与急停（静止、运动中）的链路中断、1/149、断电重启后恢复
- 3.8.4.2 真机两台 FR5 V6.0 + PGI-140（2026-12-30，只动 J6，不含 MoveIt）：同时往返 5 min（滞后 61–63 ms、固件队列 ≤ 1）；运动中停用；
  联动急停（对方急停、拔网线、驱动被强杀）与恢复步骤，含两台同时急停；对方下使能不联动

## 双机工作台 demo

alice 与 bob 的型号、基座位姿、夹爪写在 `config/dual_cell.yaml`；换单元时复制一份，用 `cell_file:=<路径>` 指定。
要用 MoveIt 规划时，启动 `fr_moveit_config` 的 `dual_cell.launch.py`：它把同一份文件交给驱动与 MoveIt（见该包 README）。

`dual_fr_cell.launch.py` 参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `cell_file` | `config/dual_cell.yaml` | 每臂的型号、基座位姿、夹爪 |
| `use_mock_hardware` | `true` | |
| `alice_ip`、`bob_ip` | 空 | 控制箱地址；真机必填 |
| `linked_estop` | `true` | 联动急停（仅真机），见下 |
| `launch_rviz` | `true` | |

默认单元是两台 FR5 对称安装（x=±0.4m，相向），各带 PGI-140，演示多机隔离与初始化配置的重要性：

- **零位**：两臂水平伸直越过中线，穿过对方肩柱
- **经典 ready 位** `[0,-90°,+90°]`：小臂上折后沿中线相向，尖端几乎相碰——
  单机安全的位形在多机场景**并不安全**
- **工作台位** `[pan+90°,-90°,+90°]`（`workbench_initial_positions.yaml`）：
  两臂折向各自台端

教训：**初始位形是场景的属性，不是机器人的属性**——`initial_positions_file`
由单元级 launch 按场景传入。同时注意 ros2_control 本身不做碰撞检查
（mock 会毫无阻拦地执行互穿轨迹），多机安全需要规划层（MoveIt，`fr_moveit_config` 的 `dual_cell.launch.py`）保证。

### 真机：联动急停（`linked_estop`，默认开）

一台急停、断链或驱动退出，另一台进入联动急停：停下，硬件退到 Inactive，手臂与夹爪的指令全部拒绝。普通故障（碰撞、安全停止、
掉使能、保护停止、拖动示教等）不联动。规则与恢复步骤（含两台同时急停）见
[docs/fault_handling.md](../docs/fault_handling.md) 第二、四节。

- 两台各干各的，用 `linked_estop:=false`；此时一台掉线，MoveIt 仍按它最后上报的位置规划另一台，没有提示
- 只用一台时，用 `fr_control.launch.py` 启动，它默认不联动
- mock 不加载驱动插件，没有联动

### 真机：两台共用一个外部急停

联动急停是普通软件，不是安全功能：它依赖主机、网络和 ROS 都正常，也停不了已发出的夹爪运动。上真机前，还要接一个能同时停下两台的
急停按钮：

- 按钮要有 4 组常闭触点，每台控制箱用 2 组：拆掉该控制箱安全端子上 `EI0+`–`EI0-`、`EI1+`–`EI1-` 的出厂跳线，各串入一组触点
  （官方手册“安全 I/O”，图 3.5-10、3.5-11）。触点不够时用安全继电器扩展
- 两台控制箱的回路各自独立，不要串成一个回路，也不要共用触点；同一台的 `EI0` 与 `EI1` 也要分开
- 急停用 `EI`，不用 `SI`：`SI` 是给安全门等防护装置用的安全停止
- 核对两台的急停停机类型：设为 1b 时不切断本体电源（`docs/sdk_quirks.md` F7）
- 接好后确认：按下按钮，两台都停止。恢复步骤见 [docs/fault_handling.md](../docs/fault_handling.md) 第四节“两台同时急停”

**安全门也要同时接到两台控制箱**：安全停止不联动，门开关只接一台时，开门后另一台会继续动。接法与急停相同，换成 `SI0+`–`SI0-`、
`SI1+`–`SI1-`（同一章，图 3.5-12）：每台各用 2 组常闭触点，两台的回路各自独立。接好后确认：开门，两台都停止。

## RViz 配置在哪里

| 场景 | 配置文件 | 由谁加载 |
|---|---|---|
| 双机工作台，不含 MoveIt | `fr_robot_driver/rviz/dual_cell.rviz` | `dual_fr_cell.launch.py`（`launch_rviz` 参数，默认 true） |
| 双机工作台，MoveIt 规划 | `fr_moveit_config/config/dual_cell.rviz` | `fr_moveit_config` 的 `dual_cell.launch.py`（`launch_rviz` 参数，默认 true） |
| 单机，MoveIt 规划 | `fr_moveit_config/config/moveit.rviz` | `fr_moveit_config/launch/moveit_rviz.launch.py` |
| 单机可视化 | `fr_description/rviz/view_robot.rviz` | `fr_description/launch/view_robot.launch.py` |

安装后位于 `share/<包>/` 下同名目录，也可手动打开：

```bash
# 双机工作台（需先启动 dual_fr_cell，或手动打开对应话题）
rviz2 -d $(ros2 pkg prefix fr_robot_driver)/share/fr_robot_driver/rviz/dual_cell.rviz
```

`fr_robot_driver/rviz/dual_cell.rviz` 的结构（Fixed Frame = `world`）：

- **Grid** — 台面坐标参考
- **TF** — 全帧关闭（减噪）+ **TF Key Frames** 只显示关键帧：
  `world`、`alice_/bob_` 的 `base_link`/`flange`/`tool0`
- **RobotModel ×3** — 各自订阅对应命名空间的描述话题：
  `/alice/robot_description`、`/bob/robot_description`、`/table/robot_description`
  （每个机器人一个 robot_state_publisher，描述话题即隔离接口）
- 预置视角（Views 面板）：*Overview (oblique)*、
  *Zero-pose check (closeup)*（零位互碰观察位）、
  *Flange closeup (both)*（中线对称特写）

演示零位互碰：启动后把两臂发到零位（`ros2 action send_goal ...`），
切到 *Zero-pose check* 视角即可看到两臂精确穿过对方肩柱。

## 多机隔离机制

| 维度 | 隔离手段 |
|---|---|
| topic/action | 节点 namespace（`/alice/joint_trajectory_controller/...`、`/bob/...`） |
| 关节状态 | 双机工作台两臂共用 `/joint_states`（MoveIt 只订阅一个话题），靠关节名前缀区分 |
| TF frame | `tf_prefix`（`alice_base_link`、`bob_tool0`），由 URDF 层保证 |
| controller_manager | 每机一个，namespaced |
| 控制器参数 | `config/controllers.yaml` 的 `__PREFIX__`/`__NS__` 令牌由 launch 按机替换 |

## 文件结构

```
urdf/fr_controlled.urdf.xacro       顶层：fr_description 宏 + 可选夹爪宏 + fr_ros2_control 宏
urdf/fr_ros2_control.xacro          <ros2_control> 生成宏（mock 与真机同名 fr_status、speed_scaling gpio）
urdf/table_cell.urdf.xacro          工作台静态场景（world + 台面）
urdf/dual_cell.urdf.xacro           整个双机单元（台面 + 两臂 + 夹爪），供 MoveIt 使用
config/dual_cell.yaml               双机单元的型号、基座位姿、夹爪
fr_robot_driver.xml                 硬件插件 FrRobotHardwareInterface 的 pluginlib 描述
include/ src/
  fr_robot_hardware_interface       插件：生命周期、read()/write()、ROS 接口（~/status、夹爪服务与 action）
  state_receiver                    状态帧线程（20004）与三份三缓
  command_worker                    普通指令线程（20003）：伺服、夹爪、请求的状态机
  instant_worker                    即时指令线程（8080）：STOP，与 20003 并行
  gripper_slot                      夹爪目标单槽位
  state_snapshot                    状态快照、故障分级、夹爪开度推断
  status_reporter                   ~/status 的内容与发布节奏
  emergency_link                    联动急停：~/emergency_stop 的收发
  fk_checker                        法兰核对（KDL）
  triple_buffer、spsc_ring          无锁三缓与单生产者单消费者环形队列
  thread_priority                   网络线程的 SCHED_FIFO 设置
test/                               对 fr_client_library 假控制器的插件测试与基础件测试
config/controllers.yaml             控制器配置（令牌模板）
config/initial_positions.yaml       单机初始位形
config/workbench_initial_positions.yaml  双机工作台初始位形
launch/fr_control.launch.py         单机 bringup（可被单元 launch 多次 include）
launch/dual_fr_cell.launch.py       双机工作台（含台面 rsp + RViz）
rviz/dual_cell.rviz                 工作台可视化配置
```

## 踩坑记录（本环境 Jazzy / ros2_control 4.50.0，源码在 `references/ros2_control`）

- `<ros2_control type=...>` 必须小写 `"system"`：大小写比较敏感，写错会静默
  跳过组件并报误导性的 "Wrong state or command interface configuration"
- 初始值参数键是 `initial_value`（旧键 `initial_position` 被静默忽略）
- Humble 时代需要自行再注册 mock 插件 XML；Jazzy 已由 ros2_control 正常导出，
  该 workaround 已随迁移删除
- 新版 spawner 的 `--param-file` 要求根键为**带命名空间的控制器全名**，
  且控制器必须声明插件 `type`
- 经服务 `set_hardware_component_state` 停用硬件不会停用占用它的控制器；只有硬件在 `write()` 返回 `DEACTIVATE`
  时才会（`defaults.deactivate_controllers_on_hardware_self_deactivate`）
- 启动时初始状态设置失败，controller_manager 默认直接退出（`hardware_components_initial_state.shutdown_on_initial_state_failure`）
