# InstantTrack 适配验证（2026-11-16）

此文记录初次适配的自动播放版本。当前流程已改为独立 IDLE 循环、手动 PLAY、结束后
返回 IDLE；最新结果见 [IDLE 验证记录](instant_track_idle_validation.md)。

目标仓库：Xmimic_sdk3。源策略：相邻 xmigcs_dex3 的 `policy/instant_track`。
本次验证使用现有 `xmigcs_dex3/.venv/bin/python`（Python 3.10.20），系统 ROS 2 Humble、
ONNX Runtime、真实 sptlib 和 MuJoCo **3.12.0**。目标项目自带 `.venv/.venv-mj4` 尚未安装，
未在 MuJoCo 3.3.7 或 4.0 上重跑；启动命令中的版本名称不能作为此次测试版本的依据。

- 19 项单元/集成检查通过：原训练观测、ONNX 对照、50/100 Hz 调度、自动播放、暂停/续播、
  结束保持、重复/过期指令、同周期 STOP 优先、准入失败及非有限输出转 STOP、29 关节发布、真实 sptlib 踝转换、
  训练/SDK3 上限交集及 float32 发布保护。
- 6 个导出包 SHA-256、张量契约及验证样本全部通过。最大 action 绝对误差 `4.0531158e-6`。
- 原项目 `scripts/check_onboard_terminal.py` 的 25 态切换、WALK/VEL、FILTER/REF、HANG 隔离检查通过。
- 原项目 `sdk/local_setup/check_sdk_a_hardware.py` 通过，SDK-A 关节/增益/限幅契约保持一致。

默认跑步及落腿动作使用 SDK3 自带可视化模型，1 kHz 物理步、生产 MotorCtrl/PD 链路：

| 检查 | 命令频率 | 时长 | 支撑 | 最低根高度 | 最大关节速度 | 结果 |
| --- | ---: | ---: | --- | ---: | ---: | --- |
| 参考首帧起播 | 50 Hz | 15 s | 无 | 0.878 m | 12.673 rad/s | FINISHED，750 次推理 |
| FIX 姿态立即进入准备 | 50 Hz | 18 s | 无 | 0.842 m | 13.143 rad/s | 2 秒准备后播放，FINISHED，900 次推理 |
| 参考首帧起播 | 100 Hz | 15 s | 无 | 0.882 m | 13.258 rad/s | FINISHED，750 次推理 |
| 正式 ROS 节点/仿真桥 | 约 49.97 Hz | 18 s | 准备前开启吊带，进入策略约 4 s 后解除 | 0.874 m | 11.258 rad/s | FINISHED，第 153 帧 |

物理检查要求高度不低于 0.45 m、速度不超过 30 rad/s、反馈有限，且确实到达 FINISHED。
这些是本次回归检查的判据，不是硬件运动安全认证。离线测试不含 ROS 调度时延，最后一项含实际 DDS。

另外尝试了先让 FIX 无支撑保持 3 秒再准备：在尚未进入 InstantTrack 时约 1.38 秒失稳。
这说明当前 SDK3 的静态 FIX 不能作为此次工况下的独立平衡控制器。因此运行说明使用支撑下
进入 FIX/InstantTrack 的流程，未把该失败记为成功。

详细输出在本地忽略目录 `output/instant_track/`：
`models.json`、`offline_sim.json`、`offline_prepare_immediate.json`、
`offline_reference_100hz.json`、`offline_prepare.json`（失败对照），以及
`ros_closed_loop/instant_report.json`、`ros_closed_loop/console.log` 和 `normal_p0/trace.npz`。
新脚本 `scripts/check_instant_track_ros.py` 每次使用新输出目录，避免误用已有结果。

未连接或驱动真机。实机 IMU 安装、关节零位/方向、接触动力学和现场稳定性仍需在机器人上验证；
此次“真机适配”指共用正式硬件接口、配置、消息和并联踝限幅链路，并完成不发网的离线验证。

可复现 ROS 脚本复跑也通过：`output/instant_track/ros_20261116_164322/instant_report.json`，
最低根高度 0.876 m，最大关节速度 12.866 rad/s，控制频率 49.974 Hz，最终 FINISHED。
