# 双臂单元的 MoveIt 配置

- Status: done（mock；真机见 `TODO.md`）

## Goal

用一个 `move_group` 规划两台机械臂，检查臂、夹爪、台面之间的碰撞。两臂平时各自工作，交互时一臂静止、另一臂靠近。
两台的型号与基座位姿可配置，目前都带 PGI-140。

## Done when

- mock：`dual_fr_cell.launch.py` 加双臂 `move_group` 启动后，两臂与两个夹爪都能规划并执行；目标会撞到另一臂或台面时，
  规划被拒
- mock：两臂用不同型号、不同基座位姿也能启动和规划
- 自动测试：双臂配置里的规划组、关节限位、运动学与控制器的关节名都与 URDF 一致

## Context

2026-12-28 的实测（MoveIt Jazzy，两台 `fairino5_v6`，现有工作台布局，mock）：

- 每臂一个 controller_manager、一个 `move_group`：两臂的轨迹都能规划和执行，互碰的目标被拒
- 经 `move_group` 执行的两条轨迹会排队，前一条走完后一条才动

## Approach

1. **单元描述只写一处**：`fr_robot_driver/config/dual_cell.yaml` 记每臂的型号、基座位姿、夹爪；驱动 launch 与 MoveIt 都读它，
   两边不会不一致。换单元时用 `cell_file:=` 指定另一份。控制箱地址仍由 launch 参数给出，不写进文件
2. **驱动侧结构不变**：每臂一个 controller_manager。两臂的 `joint_states` 改发到同一个 `/joint_states`，因为 `move_group`
   只订阅一个话题
3. **`fr_moveit_config`**：单臂 SRDF 的内容提成宏，单臂与双臂共用；新增双臂 SRDF 与 `dual_move_group.launch.py`
4. `joint_limits.yaml` 去掉写死的 FR5 速度，速度取自各型号的 URDF（`TODO.md` 已有此项）

## 不在本计划

- 两臂同时运动：优先级靠后。经 `move_group` 执行会排队；可行的做法是把轨迹直接发给各臂的控制器，并在两臂之间放虚拟隔板
  （2026-12-28 mock 实测可行）
- 物块交接 demo：已另行实现，经其他 SDK 接入
- 烧杯倾倒 demo：在本计划完成后做；一臂拿一个烧杯，接液的一臂静止

## 未采纳

- **两臂共用一个 12 关节控制器**：同一时间只能执行一条轨迹，以后无法让两臂各动各的
- **每臂一个 `move_group`**：要在两边同步场景物体

## Result

2026-12-28，mock：

- 默认单元（两台 `fairino5_v6` 加 PGI-140）：两臂经 OMPL 与 Pilz PTP、两个夹爪经 OMPL 都规划并执行成功；alice 伸向 bob、
  bob 压向台面的目标都被拒
- 另一单元（`fairino5_v6` 加夹爪、`fairino3_v6` 无夹爪，基座位姿不同）：启动、规划、执行成功
- 夹爪组原先无法经 OMPL 规划（`No acceleration limit was defined for joint …left_finger_joint`），单臂配置也有此问题；
  `joint_limits.yaml` 补了该关节的加速度
- 每臂的控制器改由一个 spawner 加载：双臂启动 4.3～6.7 s → 1.8～2.5 s，单臂 1.3 s → 1.0 s
- `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 会让节点发现时常多等约 3 s，改动前双臂启动因此要 11～14 s

2026-12-29，补充：

- 驱动与 MoveIt 分开启动时，漏给一边 `cell_file` 不会有任何提示，MoveIt 会按旧布局避碰。新增 `fr_moveit_config` 的
  `dual_cell.launch.py`，只收一次 `cell_file`，转给两边
- 双机的 RViz 原先读不到模型（没有全局 `/robot_description`，固定坐标系 `base_link` 不存在）；改为直接给它模型参数，并用
  单独的 `config/dual_cell.rviz`
- 联动急停：一臂掉线后，另一臂原先照常规划和执行。先试过在驱动之外加节点、停用另一臂的 JTC，不可行：那台机器的硬件仍是
  Active，夹爪目标照样发到控制箱。改为驱动把对方的急停并入自己的故障分级（`docs/fault_handling.md` 第二节）。两个真插件加
  假控制箱实测：bob 急停后，alice 的轨迹、夹爪目标、夹爪激活、JTC 激活、硬件激活全部被拒，控制箱收到的指令数不再增加；
  bob 的普通故障不影响 alice
