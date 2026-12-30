# Vendor URDF 已知问题（迁移记录）

> **状态（除“未解决”一节外均已解决）**：以下问题来自 vendored URDF（上游
> [frcobot_ros2](https://github.com/FAIR-INNOVATION/frcobot_ros2)），已全部被
> `fr_description` 的命名规范化吸收——vendor 文件仅存于
> `references/fairino_vendor/` 作只读基线。本文保留作迁移记录与对照。

| vendor 问题 | 涉及文件 | 新包中的处理 |
|---|---|---|
| `tool_Link`/`gripper_Link` 的 link 定义被注释掉，但 `tool` joint 仍引用（断链，URDF 无法解析） | `FR3WML.urdf`、`FR3WMS.urdf`、`FR5WM.urdf` | 断链 joint 丢弃；`flange` + `tool0` 取代其语义 |
| link 名大小写不一致：FR* 系列用 `wrist3_Link`（大写 L），v6 系列用 `wrist3_link` | 全部 FR*.urdf | 统一为 `wrist_3_link` 等规范名 |
| 关节名两套：`j1..j6` 与 `joint1..joint6`（fairino3_mt_v6） | 混用 | 统一为 `shoulder_pan_joint … wrist_3_joint` |
| 拼写错误 `uppperarm_link`（三个 p） | `fairino30_v6.urdf` | 统一为 `upper_arm_link` |
| 全部 link 缺 `<collision>` | `fairino3_mt_v6.urdf` | 不收录该型号：没有碰撞几何，MoveIt 不会避开它 |
| FR* 系列引用相对 mesh 路径 `../meshes/...`（URDF 加载期无法解析） | 全部 FR*.urdf | 重写为 `package://fr_description/meshes/...` |
| 零值 `<dynamics>`/`<calibration>`/`<safety_controller>`（SolidWorks 导出噪音） | 全部 | 丢弃 |

## 未解决

- **上臂、前臂质心的 x 方向反了**：连杆坐标系里肘与腕在 −x 方向，质心却写在 +x，例如 `fairino5_v6` 的上臂质心落在肩关节
  下方。`fr_description` 原样沿用。涉及 `fairino3_v6`、`fairino5_v6`、`fairino10_v6`、`fairino16_v6`、`fairino20_v6`、
  `fairino30_v6`、`fr3wml`、`fr3wms`；`fairino5_v5` 只有前臂。真机佐证（FR5 V6.0，2026-12-30）：J2 转 11° 时控制箱的指令扭矩
  变为 2 倍，按现有质心算重力矩只变 8 %，翻转 x 后变为 2.7 倍。影响重力矩、动力学计算与仿真，不影响运动学、碰撞检查与轨迹规划。

## 背景说明

- FR* 系列（`FR3WML/FR3WMS/FR5WM.urdf`）是 SolidWorks 导出版，v6 系列是厂商整理版，
  两者出自不同流水线，命名风格不一致是历史原因。
- 迁移时的数值等价性（关节原点/轴/限位、质量/质心/惯量、mesh 路径）已逐项脚本化校验，
  见 `fr_description/README.md`。

## ROS 1 `frcobot_ros` V5 机型迁移问题记录

`fairino3_v5`、`fairino5_v5`、`fairino10_v5` 迁移自上游 ROS 1 [frcobot_ros](https://github.com/FAIR-INNOVATION/frcobot_ros)，其原有 URDF 存在以下问题并在规范化时一并处理：

| 上游问题 | 涉及文件 | 新包中的处理 |
|---|---|---|
| `tool_Link.STL` 为 84 字节空 STL，且 `tool` fixed joint 挂在其下 | `fr3v5.urdf` | 丢弃 `tool_Link.STL`，由宏的 `flange` + `tool0` 替代 |
| 非 DH 连杆坐标系、`d1=0.155`（真机为 `0.152`）、`j6` 旋转 `ry=2.268928`；`shoulder_Link.STL` 按 J2 坐标系导出 | `fr5_robot.urdf` | 运动学按 3.8.4.2 真机黑盒实测的 DH 参数重建；各连杆 visual/collision 原点与惯量旋转/平移对齐到规范 DH 坐标系 |
| `upperarm_Link`/`forearm_Link`/`wrist1_Link` 惯量明显为同一子装配体复制数据（未修正源参数） | `fr5_robot.urdf` | 按原点变换保留数值，仅作坐标系对齐 |
| 非 DH 连杆坐标系、`j5` 轴倾斜约 4°、`d4` 记为 `0.196`（STEP 实测 `0.1943`）、`base_link` 惯量为 Y-up、碰撞体原点与视觉网格不匹配 | `fr10_robot.urdf` | 运动学按官方 `FR10-V5.0.STEP` 装配体圆柱轴线与法兰面重建；visual/collision 与惯量分别对齐到规范 DH 坐标系 |
