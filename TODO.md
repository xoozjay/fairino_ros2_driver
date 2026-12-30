# TODO

未决事项、未验证的断言与已知风险。设计与现状见各包 README 和 `docs/`；改动历史见 `git log`。

## 待办

### 驱动（真机）

- [ ] 长轨迹中 cmdT 缩短（固件队列 > 0 时 −1 ms、200 ms 冷却）是否真在起作用：2026-12-03 真机 J6 连续往返 240 s 无积压，
      但分不清是补偿生效还是本次控制箱没丢拍（驱动不记录缩短）—— done when: 有直接证据（例如计数进 `~/status`）
- [ ] 插回网线 2.4 s 后又出现一次 2 s 的链路断开，下一次重连即恢复（2026-12-03 真机，一次）—— done when: 复现并查明原因
- [ ] 运动中停用时，在途的 `ServoJ` 可能在并行的第一次 `STOP` 之后才到控制箱：减速中的机械臂会不会被这一段带出速度突跳或超速故障
      （只动 J6 时没有：2026-12-30，两台 FR5 V6.0，10、30°/s 各停 20 次，无故障，速度波动与中途不停时相当）—— done when: 真机大关节
      低速、再到常用速度，运动中反复停用硬件，无故障
- [ ] 链路断开超时 max(3 × 推送周期, 100 ms) 是否会误报 —— done when: 真机长时间使用无误报
- [ ] 法兰核对在真机上的实际偏差与容差（位置 / 姿态）—— done when: 真机多姿态实测记录
      （正装真机起始位形：0.101 mm / 0.0005°，`flange_cur_pos` 单位 mm/deg）
- [ ] 非正装（倾斜、倒装）时的基坐标系约定 —— done when: 真机确认 `flange_cur_pos` 的参考系
- [ ] 型号表除 FR5 V6.0、FR5 V5.0（2026-12-03 真机 `FR5-V1-001(V5.0)`）外各行的真实型号字符串 —— done when: 实物或厂商确认
- [ ] 链路断开只看有没有完整帧，不查帧计数是否在变：控制箱发合法但帧号冻结的帧时漏判（风险极低）
      —— done when: 决定是否在状态帧线程里加帧号检查
- [ ] 真机双机 MoveIt（`fr_moveit_config` 的 `dual_cell.launch.py`，显式 `alice_ip` / `bob_ip`；驱动层已验证）—— done when: 两台基座
      位姿已标定；共用的外部急停已接好并确认能同时停下两台（`fr_robot_driver/README.md`“双机工作台 demo”）；会相撞的目标被拒，低速
      轨迹执行成功
- [ ] `effort`、`effort_target` 的换算系数（`docs/sdk_quirks.md` R9）只在 FR5 V6.0 的 J2 上有实测佐证 —— done when: 法兰挂已知
      重量，读数变化与算出的关节力矩一致
- [ ] 样条（passthrough）：按 UR passthrough 的方式把整条轨迹交给控制箱；`NewSplinePoint` 不收时间戳，轨迹的时间参数化
      传不过去 —— done when: 评估精度、延迟与中止语义后决定是否立计划

### 规划层（fr_moveit_config）

计划：[docs/plans/20261013-moveit-config.md](docs/plans/20261013-moveit-config.md)（单臂 + 整圆验收）、
[docs/plans/20261228-dual-arm-moveit.md](docs/plans/20261228-dual-arm-moveit.md)（双臂）

- [ ] `tf_prefix` 非空时 MoveIt 配置不可用：`move_group.launch.py` 改控制器关节名时读顶层 `joint_trajectory_controller`，
      它实际在 `moveit_simple_controller_manager` 下，前缀未加上（MoveIt 找不到控制这些关节的控制器）；`joint_limits.yaml`
      的键与夹爪关节同样无前缀（缺加速度限位）。双臂用的 `dual_move_group.launch.py` 不受影响 —— done when: 修复并加带
      `tf_prefix` 的配置测试
- [ ] 双臂同时运动：经 `move_group` 执行会排队；把轨迹直接发给各臂的控制器、两臂之间放虚拟隔板在 mock 上可行（优先级低）
      —— done when: 两臂各自执行轨迹且互不越界
- [ ] 双机烧杯倾倒 demo：一臂倾倒，接液的一臂静止 —— done when: 真机装水倾倒成功

### 描述包（fr_description）

- [ ] 8 个型号的上臂与前臂、`fairino5_v5` 的前臂质心 x 方向反了（[docs/vendor_urdf_issues.md](docs/vendor_urdf_issues.md)“未解决”）
      —— done when: 质心改正，按 URDF 算的重力矩随姿态的变化与真机一致

### 单元组合层

- [ ] 单机工作单元（对标 `my_robot_cell`）；双机已有 `dual_cell.launch.py`
- [ ] 评估 Gazebo / Ignition 仿真路线（当前只有 mock）

### 代码与测试

- [ ] `fr_control.launch.py` 用 `1000 // cmd_t_ms` 算频率，`cmd_t_ms` 不整除 1000 时插件拒绝且报错指向 `update_rate_hz` —— done when: launch 直接校验
- [ ] 临时文件名会冲突：launch 的控制器 yaml 只按 `tf_prefix` 命名（`/tmp/fr_controllers_<tf_prefix>.yaml`），同一 `tf_prefix`
      不同命名空间的两次启动互相覆盖 —— done when: 用唯一文件名
- [ ] 插件把设计稿里的常量（各类超时、冷却、重连间隔、夹爪判定时间）都做成了 `<hardware>` 参数，用来给测试提速 ——
      done when: 决定保留为参数，还是收回为常量并让测试按真实时长运行
- [ ] 单臂 `move_group.launch.py` 没有配置测试：`test_srdf` 只验证能解析，抓不到 launch 配置错误（双臂有 `test_dual_cell.py`）

### 杂项

- [ ] 确认远程 `github` 上的 LFS 对象齐全（131 个 mesh 与图片）—— done when: 全新克隆后 `git lfs pull` 无缺失
- [ ] `initial_positions.yaml`（单机默认位形）与工作台位形的关系可考虑写进
      [docs/extension_pattern.md](docs/extension_pattern.md)

## 未验证

- 8080 即时指令回执内容 `1` 的含义与失败取值
- 参数个数不符时控制箱的处理（`ERR_PARAM_NUM`）
- SI0/SI1 安全停止在急停以外的原因下能否由 `ResetAllError` 清除（急停后不能，见 `docs/sdk_quirks.md` F4）

## 已知风险

- **联动急停的停下距离**：另一臂断电时，本机要等它的驱动判定断链（max(3 × 推送周期, 100 ms)）才收到，再发 `STOP`；驱动进程
  退出则要等 200 ms（Fast DDS 低于 3.2.6 时 400 ms）。真机只动 J6 的实测（2026-12-30，FR5 V6.0）：对方急停或断网，10°/s 时 0.21～0.24 s、
  1.5～1.9° 停稳；对方驱动被强杀（时限 400 ms），10°/s 时 4.6°，30°/s 时 13～14° —— impact: 两臂靠近时须低速，并留出这段距离
- **联动急停仍可能误报**：强杀对方驱动时，本机的发布停顿过 1.0 s（2026-12-30，9 次中 1 次，Fast DDS 2.14.6），超过 400 ms 的时限。若本机
  其他 ROS 进程崩溃也引起同样的停顿，正常的机械臂会停下；强杀无关进程 18 次未见（最长 0.35 s）—— impact: 只会多停，恢复后重新激活
- **`ServoJ` 往返最大 7.7 ms，接近 8 ms 周期**（真机 S17，单一机型）：普通指令线程跟不上 `write()` 时点位队列积压，
  满 256 即保护停止；cmdT 比往返短时必然如此 —— impact: `cmd_t_ms` 取小值前须在目标机型上实测往返
- **急停在本硬件上表现为控制箱断电**（F4、S21）：断线期间驱动只能报"链路中断"，分不清急停、掉电与网络，
  要等控制箱重新上线、`~/status` 报 1/149 才能确定 —— impact: 断线那 ~20 s 内上层只知道"断了"
- **控制箱 20004 与 8080 单客户端**：驱动进程从启动起一直占着 20004（硬件 Unconfigured 也占），`fr_probe` 只能在驱动
  进程退出后使用 —— impact: 真机排障窗口
- **`ServoJ` 不受全局速度/加速度限制**（S14），驱动也不检查点位数值：保护只有 URDF 限位与 `enforce_command_limits`，
  数值错误由控制箱报故障 —— impact: 上游配置错误（如关掉 `enforce_command_limits`）会直接撞到固件保护
- **长轨迹泄放靠流中把单条 `cmdT` 减 1 ms**（S3、S17）：控制箱固件执行 `ServoJ` 队列合计慢约 1000 ppm，固件队列读数
  大于 0 即发一段 `cmd_t_ms - 1` ms（200 ms 冷却），该段速度高 1/(`cmd_t_ms` − 1)（8 ms 时 +14 %）。3.8.4.2 真机已确认可行、
  反馈速度纹波不变、现场无可感振动或声音 —— impact: 其他固件版本未验证
- **运动中取消或中止轨迹会回跳**（JTC 4.43.1 保持反馈位置）：命令一步跳回约“速度 × 130 ms”，被 `enforce_command_limits`
  钳成按 URDF 速度限位的反向运动 —— impact: 运动中不要取消，停下用停用 JTC
- **只经服务停用硬件不会停用 JTC**（ros2_control 4.50.0 实测）：JTC 继续推进轨迹，之后直接重新激活硬件，机械臂会以最高 URDF
  速度追向仍在推进的轨迹点 —— impact: 只能靠操作规程（先停 JTC 再停硬件）避免
- **跟随监控不做**：跟随滞后约 130 ms 是结构性的，JTC 路径容差只能放到 0.85 rad（约 49°），跟随异常只剩控制箱碰撞检测兜底
- **故障恢复全由操作者发起**，驱动绝不自动复位（[docs/fault_handling.md](docs/fault_handling.md)）
  —— impact: 无人值守时故障即停机
