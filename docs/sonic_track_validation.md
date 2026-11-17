# SONIC 适配验证（2026-11-16）

目标：Xmimic_sdk3；来源：相邻 xmigcs_dex3 的 `policy/sonic_track`。
使用 `export_100000_20261103_111558`，encoder / decoder 及三个参考文件保持源内容。
验证环境为本项目 Python 3.10、ROS 2 Humble、ONNX Runtime、真实 sptlib，
`.venv` 的 MuJoCo **3.3.7** 和 `.venv-mj4` 的 MuJoCo **4.0.0**。

## 数值与接口

- 20 项 SONIC 单元/集成测试通过：导出校验、真实 ONNX 对照、未来参考排列、
  10 帧历史、固定朝向对齐、50/100 Hz 调度、待机循环接缝、自然结束、手动返回、
  选中与正在播放动作分离、重复/过期命令、准备阶段 PLAY 不排队、STOP 优先、
  非有限反馈/推理失败退出、29 关节发布、真实并联踝转换和 float32 限幅。
- encoder 验证样本最大绝对误差为 0；decoder 最大误差 `2.86102294921875e-6`。
- 待机参考 1279 帧 / 25.56 s，步行 1030 帧 / 20.58 s，下蹲 494 帧 / 9.86 s。
  待机循环额外有 1 秒接缝过渡，播放/返回各有 1 秒过渡。
- 19 项 InstantTrack 回归通过。测试改为读取当前配置选中的 `ckpt_438000` 步行包，
  保留用户的模型配置，不再写死另一个跑步导出包。
- `scripts/check_onboard_terminal.py` 原有 25 条状态切换、WALK/VEL、FILTER/REF、
  HANG 硬件隔离检查通过。
- `./xrobot3 check` 通过，包含 SDK-A 硬件契约、6 个 InstantTrack 导出包、SONIC
  导出及参考校验、MuJoCo 4.0 模型加载。

## SDK3 模型物理闭环

使用 SDK3 自带 `sdk/policy/sdk_a_to/scene_unitree_visual.xml`，物理步长 1 ms、
Newton 求解器、100 次迭代。离线链路通过生产 RobotInterface、MotorCtrl 解码和 PD；
ROS 链路启动正式 `rl_control_node.py` 与 SDK3 仿真桥。

| 链路 / 场景 | MuJoCo | 控制 Hz | 时长 | 最低根高度 m | 最大关节速度 rad/s | 结果 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| 离线 / 完整步行 | 3.3.7 | 50 | 35 s | 0.836 | 11.542 | 返回 IDLE |
| 离线 / 完整步行 | 3.3.7 | 100 | 35 s | 0.800 | 13.475 | 返回 IDLE |
| 离线 / 完整下蹲 | 3.3.7 | 50 | 25 s | 0.508 | 7.736 | 返回 IDLE |
| 离线 / 完整下蹲 | 4.0.0 | 50 | 25 s | 0.557 | 7.498 | 返回 IDLE |
| 离线 / 待机循环 | 4.0.0 | 50 | 60 s | 0.951 | 7.498 | 完成 2 次完整循环 |
| ROS / 完整步行 | 4.0.0 | 约 50 | 40 s | 0.859 | 9.036 | PLAYING → RETURNING → IDLE |
| ROS / 完整下蹲 | 3.3.7 | 约 50 | 30 s | 0.535 | 8.859 | PLAYING → RETURNING → IDLE |

所有工况在初始准备阶段启用 SDK3 吊带，离线在第 3 秒解除，ROS 在策略运行约 3 秒时
发送 HANG OFF，之后由策略独立控制。策略推理均为 50 Hz。检查要求反馈有限、
根高度不低于 0.45 m、关节速度不超过 30 rad/s，且覆盖动作结束/待机循环。
这些是回归判据，不是硬件安全认证。

ROS 验证仅使用 `127.0.0.1`、Domain 178、`ROS_LOCALHOST_ONLY=1`；控制台绑定临时
loopback 端口。未连接或驱动真机。表中 ROS 步行时长来自 `normal_p0/result.json`，
该次 `sonic_report.json` 的 `simulated_seconds` 采用旧脚本的最后遥测时间 39.001 s；
后续脚本已改为记录实际总仿真时长。

## 报告与复现

本地报告位于忽略目录 `output/sonic_track/`：

- `model_check.json`
- `walk_mj337.json`、`walk_100hz_mj337.json`
- `squat_mj337.json`、`squat_mj4.json`、`idle_mj4.json`
- `ros_walk_mj4/sonic_report.json`、`ros_squat_mj337/sonic_report.json`
- 两个 ROS 目录内的 `console.log`、`normal_p0/result.json` 和 `normal_p0/trace.npz`

复现命令见 [SONIC 使用文档](../sdk/policy/sonic_track/README.md)。正式仿真桥原有
SDK-A tracking/recovery 指标不适用于 SONIC；本次以 SONIC 阶段、推理和物理检查作为判据。

真机适配覆盖 SDK 配置、29 关节顺序、PD 增益、训练与 SDK effort 上限交集、
串/并联踝转换、传输消息和退出状态恢复。IMU 实际安装、关节零位/方向、通信时延、
真实接触动力学及现场稳定性尚未在机器人上验证。
