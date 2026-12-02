# fr_client_library

法奥控制器的纯 C++17 接口解析库（基线固件 3.8.4，不依赖 ROS）。封装控制箱的三条 TCP 协议通道与型号/版本映射，不包含线程、队列、状态机或任何调度策略。

## 模块

| 头文件 | 作用 |
|---|---|
| `raw_state_frame.hpp` | 20004 状态帧的原始线缆结构体（`RawStateFrame`，按 SDK 3.8.4 `ROBOT_STATE_PKG` 对齐） |
| `robot_state.hpp` | 裁剪后的 `RobotState`、映射函数 `extractRobotState` 与字节流重组器 `StateFrameParser` |
| `state_stream.hpp` | `StateStream`：连接 20004、带超时阻塞读取下一帧、关闭 |
| `robot_api.hpp` | `RobotApi`：20003 上的同步 XML-RPC 调用（xmlrpc-c + libcurl），含 keep-alive 轮换与禁止隐式重发 |
| `instant_channel.hpp` | `InstantChannel`：8080 上的 `/f/b` 文本帧封装与同步 `STOP` 收发 |
| `software_version.hpp` | 软件版本解析与已验证白名单（3.8.3、3.8.4） |
| `robot_model.hpp` | 控制器型号字符串到 `fr_description` 机型的映射 |
| `tcp_socket.hpp` | 带超时与可中断 `close()` 的非阻塞 TCP 辅助类 |

测试辅助工具 `FakeController`（20004 / 20003 / 8080 协议级假控制器）位于 `test/` 目录，不打入正式库；只在测试构建时编译，
并导出为 `fr_client_library::fr_fake_controller`（头文件 `fake_controller.hpp`），供驱动的测试使用。

## 工具

- `fr_probe <ip> [--watch]`：只读探测软件版本与 20004 实时状态帧。注意 20004 与 8080 在控制箱上同时只服务一个客户端，驱动运行时 `fr_probe` 收不到帧。
