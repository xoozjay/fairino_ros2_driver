# 故障处理（固件 3.8.4）

硬件插件 `FrRobotHardwareInterface` 的故障分级、检测、生命周期与恢复流程。原则：**故障即停发、如实上报、
绝不自动复位**，恢复由操作者发起。内部实现见 [architecture.md](architecture.md)，操作命令见
[fr_robot_driver/README.md](../fr_robot_driver/README.md)。

## 一、ros2_control 提供的机制

行号指 `references/ros2_control`（4.50.0，与开发容器所装版本相同）。

| 机制 | 行为 | 源码 |
|---|---|---|
| `write()` 返回 `DEACTIVATE` | 组件 → **Inactive**；占用其命令接口的控制器被停用（`defaults.deactivate_controllers_on_hardware_self_deactivate`，默认 true） | `resource_manager.cpp:2623`、`controller_manager.cpp:3653` |
| `read()`/`write()` 返回 `ERROR` | 调 `on_error()`：SUCCESS → **Unconfigured**，FAILURE → Finalized；接口全部不可用 | `resource_manager.cpp:2517/2616`、`hardware_component.cpp:243` |
| `read()` 出错后的控制器 | controller_manager 停用所有用到该组件接口的控制器，**包括 `joint_state_broadcaster`**，不会自动重新激活 | `controller_manager.cpp:3299` |
| `read()` 返回 `DEACTIVATE` | 等同 `ERROR`：机器人故障不能在 `read()` 里返回 `DEACTIVATE` | `resource_manager.cpp:2515` |
| Inactive 组件 | 仍调用 `read()`、状态接口仍可用，不调用 `write()`：状态照常发布，运动指令从机制上停发 | `hardware_component.cpp:382/422` |
| 生命周期回调与 `read()`/`write()` | 不并发：组件锁 `component_mutex_`，`read()`/`write()` 抢不到锁就跳过本周期 | `resource_manager.cpp:2450/2551` |
| 服务 `set_hardware_component_state` | 只改硬件状态，**不停用占用它的控制器**（4.50.0 实测） | `controller_manager.cpp:3246` |
| 启动时初始状态设置失败 | 默认 controller_manager 抛异常退出（`hardware_components_initial_state.shutdown_on_initial_state_failure`） | `controller_manager.cpp:926` |
| 命令限幅 `enforce_command_limits` | 在 `update()` 末尾、`write()` 之前把位置命令钳到“上一条命令 ± 速度限位 × 周期”（真机 launch 打开） | `controller_manager.cpp:3592`、`joint_limits/src/joint_range_limiter.cpp` |

ros2_control 没有急停、保护停止或机器人模式的概念，也不负责安全。安全由控制箱固件与安全控制器保证，驱动的职责是
及时停发、如实上报、不擅自恢复。

## 二、故障分级

`<tf_prefix>fr_status/fault_class` 与 `~/status` 的 `fault_class`，只反映本机，不含联动急停：

| 等级 | 含义 | 检测 | 驱动做什么 |
|---|---|---|---|
| 0 | 正常 | | |
| 1 | 机器人故障 | 状态帧：`main_code ≠ 0`、`collisionState ≠ 0`、`safety_stop0_state`/`safety_stop1_state ≠ 0`、`rbtEnableState ≠ 1`、`robot_state == 4`（拖动示教） | 停发；`write()` 返回 `DEACTIVATE` → Inactive；JTC 被停用 |
| 1 | 保护停止 | 驱动自己：夹爪运动期间机械臂命令变化；点位队列满（普通指令线程跟不上） | 同上；控制箱没见到那条命令 |
| 2 | 急停 | 状态帧 `EmergencyStop ≠ 0` | 同机器人故障；激活拒绝 |
| 3 | 通信故障 | 超过 max(3 × 推送周期, 100 ms) 没有状态帧（链路断开） | `read()` 返回 `ERROR` → Unconfigured；关闭 20003、8080；20004 每 2 s 只读重连 |

优先级 3 > 2 > 1：链路不可信时，状态帧里的一切都不可信。

- 通信故障只由状态帧超时判定。主机与控制箱直连，TCP 层的错误由 TCP 处理；20003、8080 的调用失败只会因为控制箱已不在，
  而那时状态帧一定也停了
- 控制箱对调用返回的错误码（例如故障期间在途的 `ServoJ` 返回 14）只打日志（同一方法连续返回同一码只打一次），
  故障以状态帧为准
- `write()` 不检查点位数值（步长等）：数值正确由上游保证；数值不对就让控制箱报故障
- 错误码 `main_code`/`sub_code` 原样上报，不在驱动内翻译（含义查官方文档 `references/fr_documentation`，tag `3.8.4`）

**本硬件上的急停**：急停切断控制箱电源，网络上消失，状态帧里看不到 `EmergencyStop=1`。驱动先看到通信故障
（3，硬件 → Unconfigured）；松开后控制箱自行上电并报 `main_code=1 sub_code=149`、未使能，`~/status` 显示为 1。
`ResetAllError` 此时无效，只能断电重启控制箱。等级 2 只在状态帧真的报急停时出现。

**急停是整台机器的状态**：急停或联动急停期间，点位、夹爪目标、夹爪激活、JTC 激活、硬件激活都被拒绝。结束后硬件仍是 Inactive，
点位、夹爪目标与 JTC 激活要等操作者重新激活硬件；夹爪激活（`~/gripper/activate`，也由操作者发起）不要求硬件 Active。JTC 激活由
ros2_control 拒绝（硬件不是 Active），其余由插件判断。

**联动急停**（`emergency_peers`，默认无；双机单元由 `linked_estop` 打开）：同单元的另一台机器处于急停、断链，或它的驱动失联。它与
本机的故障是两回事：

| | 本机急停、故障 | 联动急停 |
|---|---|---|
| 本机控制箱 | 自己已停下 | 正常，会继续走完已收到的点 |
| 驱动怎么停 | 停发 | 停发并发 `STOP`；硬件 → Inactive，之后控制箱不再收到点位 |
| 上报 | `fault_class` | `~/status` 的 `linked_estop` 写明是哪台；`fault_class` 不变，两者同时出现时都报 |
| 恢复 | 恢复本机（第四节） | 恢复那一台，再激活本机 |

- 每个驱动每 20 ms 在 `~/emergency_stop`（`std_msgs/Bool`）上报自己是否处于急停。断链也算：本硬件的急停就是控制箱断电，
  两者分不开；断链引起的急停持续到操作者重新 configure 那台机器
- 200 ms（Fast DDS 低于 3.2.6 时为 400 ms，含 Jazzy 自带的 2.14）没有收到对方的上报也算急停：不知道那台机器在做什么。
  旧版 Fast DDS 在本机有新 ROS 进程启动时，可能让驱动停发 333 ms
  （[Fast-DDS#6535](https://github.com/eProsima/Fast-DDS/issues/6535)）；时限在编译时按版本选定
- 只上报自身原因，不转报联动引起的急停，否则两台互相锁死，谁也激活不了
- 等级 1（机器人故障、碰撞、保护停止、拖动示教）不联动：它们可以就地恢复，是否按急停由操作者决定
- 对方恢复后不自动恢复：每台都由操作者激活，先后不限
- 已发出的夹爪运动控制箱无法中途打断（`docs/sdk_quirks.md` G15），联动急停也停不了它，只有硬件急停可以

## 三、生命周期

```mermaid
stateDiagram-v2
    [*] --> UNCONFIGURED
    UNCONFIGURED --> INACTIVE: on_configure\n连 20003、8080；版本、型号、推送周期\n首帧、法兰核对
    INACTIVE --> ACTIVE: on_activate（操作者）\nResetAllError，等故障清除\n法兰核对；命令 := 实际位置\nServoMoveStart
    ACTIVE --> INACTIVE: write() 返回 DEACTIVATE\n机器人故障、急停、联动急停、保护停止
    ACTIVE --> INACTIVE: 操作者停用
    INACTIVE --> UNCONFIGURED: on_cleanup
    ACTIVE --> UNCONFIGURED: 链路断开\nread() 返回 ERROR
    INACTIVE --> UNCONFIGURED: 链路断开\nread() 返回 ERROR
```

- `on_deactivate`、`on_error` 可能在实时线程上同步调用（`write()`/`read()` 返回 `DEACTIVATE`/`ERROR` 时）：只置标志、唤醒
  普通指令线程，网络部分由后者完成。本机无故障时（主动停用、联动急停）会发两次 8080 `STOP` 清空固件运动队列（立即一次，在途的
  `ServoJ` 返回后再一次），再 `ServoMoveEnd`；本机有故障时固件
  已自己停下，只 `ServoMoveEnd`
- `on_error` 返回 SUCCESS（否则组件进入 Finalized）
- 启动时 configure 失败，controller_manager 直接退出（快速失败，原因看 launch 日志）；之后由操作者发起的 configure 失败，
  进程照常在线
- 20004 状态流从 `on_init` 起一直连着，configure、cleanup 不动它：硬件处于任何生命周期状态，`~/status` 都能显示控制箱
  自报的状态

## 四、恢复流程（全部由操作者发起）

下面的 `ros2 control` 命令适用于没有命名空间的单机。有命名空间时都要加 `-c /<ns>/controller_manager`，否则一直等不到服务，例如
`ros2 control set_hardware_component_state -c /alice/controller_manager alice_fr_robot active`。

**机器人故障、保护停止**：

1. 查看 `~/status` 的 `main_code`、`sub_code`、`message`，排除原因
2. 激活硬件：`ros2 control set_hardware_component_state <tf_prefix>fr_robot active`。激活时驱动发 `ResetAllError`，等状态帧的
   故障位清零（最多 1 s）；仍有故障（含未使能）则激活失败，日志写明故障。`ResetAllError` 不会掉使能
3. 激活 JTC：`ros2 control set_controller_state joint_trajectory_controller active`

激活即以实际关节位置开始新的伺服会话（命令 := 实际位置），之后的轨迹从实际位置起步。

**急停**：断电重启控制箱 → configure（`set_hardware_component_state <tf_prefix>fr_robot inactive`）→ 激活 `joint_state_broadcaster`
（`ros2 control set_controller_state joint_state_broadcaster active`，链路断开时被停用了）→ 激活硬件 → 激活 JTC。

**联动急停**：先恢复引起它的那台（`~/status` 的 `linked_estop` 写明是哪台），再在本机激活硬件 → 激活 JTC。

**两台同时急停**（共用的外部急停）：两台都断电重启 → 两台都 configure、激活 `joint_state_broadcaster` → 逐台激活硬件 → 激活 JTC。
有一台还没 configure，另一台就激活不了。

**驱动进程退出**：另一台随之联动急停；重启整个 launch，再逐台激活。

**通信故障**：确认控制箱在线（`~/status` 的 `link: up`）→ configure → 激活 `joint_state_broadcaster` → 激活硬件 → 激活 JTC。驱动在 Unconfigured 期间只读重连
20004，不连 20003、8080，不发任何指令。

## 五、停下与停用

- **停下**：停用 JTC。JTC 停用时把命令留在最后一个点，机械臂停在那里，不回跳
- **停用硬件**：先停用 JTC，再停用硬件。只经服务停用硬件不会停用 JTC（第一节）
- **不要在运动中取消轨迹**：取消或超出容差时，JTC（4.43.1）保持的是反馈位置（`set_hold_position()` 取状态接口），命令一步跳回
  约“速度 × 跟随滞后（约 130 ms）”，被 `enforce_command_limits` 钳成按 URDF 速度限位的反向运动
- 停发 `ServoJ` 不等于停止：固件运动队列（最多 255 段）里的段会走完；立即停止用 8080 `STOP`

## 六、状态上报

- **`fault_class` 状态接口**：经 `joint_state_broadcaster` 发布在 `dynamic_joint_states`，供在 ros2_control 内部做判断的控制器
  使用。硬件 Inactive 时照常更新；Unconfigured 后不再调用 `read()`：cleanup 之后 broadcaster 继续发布冻结的值（2026-12-02
  仿真器所见）；链路断开时 broadcaster 被一起停用，`/joint_states` 与 `fault_class` 都停发（2026-12-03 真机所见）。以 `~/status` 为准
- **`~/status` 话题**：插件节点 `<ns>/<tf_prefix>fr_robot_hw` 发布，硬件任何生命周期状态下都在；由节点上的定时器（非实时线程，
  100 ms 检查，状态变化时立即发，否则 1 Hz）发布，`read()`/`write()` 不发布。链路断开时报
  `link down (possible controller power off)`，不断言是网络故障。联动急停只在这里上报。字段见 `fr_robot_driver/README.md`“接口”一节
- **mock 对等**：mock 分支声明同名接口；`mock_gpio_commands:=true` 给它们加回环命令接口，用来演练上层的故障处理
