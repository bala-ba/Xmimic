# InstantTrack 独立 IDLE 循环验证（2026-11-16）

## 当前默认：LAFAN1 站立片段

已选用筛选结果中的第一段 5 秒站立动作：`sprint1_subject4` 第 1790–1940 帧
（0 起算、含首尾），对应 59.67–64.67 秒。原始 151 帧 / 30 Hz 重采样为
251 帧 / 50 Hz，末尾增加 1 秒平滑接缝，完整 IDLE 循环为 6 秒。
配置见 `sdk/policy/instant_track/config/instant_track.yaml`；播放完仍返回此独立 IDLE。

资源为 `motions/lafan_stand_sprint1_subject4_f1790_1940_sdk3_grounded.pkl`，
SHA-256 为 `d30cb526e2647eef7261e4a9e4379495d8e2feb0dd224d2a124e7a965549b439`。
仅将源根高度统一上移 31.36 mm，以匹配 SDK3 模型地面；关节角和朝向保持源数据。
相邻 JSON 保存原 CSV 路径、校验值、来源帧和变换。SONIC 的 IDLE 配置未改变。
继续使用用户选择的 `ckpt_438000`（601 帧直行），准备、动作过渡和准入阈值不变。

新参考下 21 项 InstantTrack 测试和 6 个导出包数值回归通过，目标最大误差仍为
`7.1674585e-6`。以下测试均使用 SDK3 模型、正式 MotorCtrl/PD 和 1 ms 物理步长，
初始吊带在进入策略约 4 秒时解除，策略推理为 50 Hz。

| 场景 | MuJoCo | 控制频率 | 时长 | 最低根高度 | 最大关节速度 | 结果 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| LAFAN1 IDLE 循环 | 4.0.0 | 50 Hz | 60 s | 0.936 m | 8.445 rad/s | 9 个完整循环 |
| IDLE → 完整步行 → IDLE，5 s 发 PLAY | 4.0.0 | 50 Hz | 30 s | 0.926 m | 8.445 rad/s | 完整播放并自动返回 |
| 返回后再次 PLAY，首次在 8 s 起播 | 3.3.7 | 100 Hz | 50 s | 0.881 m | 18.375 rad/s | 完整播放 2 次并返回 |
| 正式 ROS 2 节点与仿真桥，6 s 发 PLAY | 4.0.0 | 约 50 Hz | 30 s | 0.912 m | 14.711 rad/s | 完整播放后返回新 IDLE |

另保留一次未覆盖播放流程的记录：MuJoCo 3.3.7 / 100 Hz 在第 5 秒发 PLAY 时，
腿/腰最大跟踪误差约 0.387 rad，高于现有 0.35 rad 阈值，命令被拒绝并保持 IDLE。
将首次命令推迟至第 8 秒后，两次播放及返回通过；未放宽阈值。手动使用时若提示姿态
未收敛，应继续等待并再次 PLAY，IDLE / READY 本身不表示已通过 PLAY 准入检查。

ROS 功能闭环通过，末次遥测控制频率 49.871 Hz、FSM 平均计算耗时 5.629 ms。
**抖动检查仍有告警**：`crit_ratio=0.0119`、`max_twitch=1.0`，主要为左踝 pitch
和右肘 pitch。抖动告警不在功能通过判据内，原因尚未定位。本次只使用 localhost DDS
及 Domain 177，未连接真机，不能据此认定实机稳定性已验证。

报告位于 `output/instant_track/`：

- `lafan_idle_models.json`、`lafan_idle_60s_mj4.json`、`lafan_play_mj4.json`。
- `lafan_replay_100hz_mj337.json`：5 秒起播被拒绝，流程覆盖失败的原始记录。
- `lafan_replay_wait_100hz_mj337.json`：8 秒起播、两次完整播放通过。
- `ros_lafan_idle_play_mj4/instant_report.json` 及其 `normal_p0/` 原始仿真、抖动记录。

## 历史验证：原 SONIC IDLE 参考

以下结果使用更换前的 SONIC IDLE 文件，不代表当前 LAFAN1 参考的物理验证结果。

流程改为 `PREPARING → IDLE → PLAYING → RETURNING → IDLE`。
IDLE 使用与 SONIC 相同的 `idle_loop_001__A028.pkl`，独立复制到 InstantTrack 目录，
SHA-256 为 `8fe618e8befeac92e99168162b80c0235a9dc07f19804ff2e013dbbb07452ec1`。
保留用户选择的 `ckpt_438000`（601 帧直行）及原始模型权重。

## 行为和数值

- 进入策略后先用 2 秒过渡到 IDLE；不自动播放，准备期 PLAY 不排队。
  FIX → PLAY 快捷入口已取消。重复选择策略不清空历史或重启动作。
- PLAY 从当前 IDLE 姿态平滑进入选中动作；完整播放后用 1 秒过渡返回 IDLE。
  可再次 PLAY，或用 IDLE/I 提前返回；PAUSE 保留暂停、PLAY 续播。
- IDLE 为 1279 帧 / 25.56 秒的动态参考，加 1 秒接缝过渡后循环。
  选择 NEXT/PREVIOUS 不改变正在跟踪的 IDLE，也不打断当前动作。
- 保留 InstantTrack 的 10×99 历史和 730 维目标。未来帧为 f+1..f+10（间隔 20 ms），
  包含未来根局部速度、关节位置和 0.1 倍关节速度；idle 采用中心差分。
  对 6 个导出包的正常动作段重建 goal 并与冻结数据对照，最大误差 `7.1674585e-6`。
  原 ONNX 验证向量全部通过，最大 action 误差 `3.8146973e-6`。
- 21 项 InstantTrack 测试通过，覆盖循环/过渡、播放/重播/暂停、参考和历史连续性、
  准入检查、过期/重复事件、STOP 优先、异常退出、50/100 Hz、状态接口及真实 sptlib。
- 共享姿态过渡与播放管理抽至 `sdk/common/motion_reference.py`；SONIC 原有 20 项
  测试全部通过。原 25 条终端状态切换及 WALK/VEL/FILTER/REF 检查通过。

## 物理与 ROS 2

使用 SDK3 自带 `scene_unitree_visual.xml`、正式 MotorCtrl/PD 链路，物理步长 1 ms。
初始准备启用 SDK 吊带，进入策略约 4 秒后解除。策略一直以 50 Hz 推理。

| 场景 | MuJoCo | 控制频率 | 时长 | 最低根高度 | 最大关节速度 | 结果 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| IDLE 循环 | 3.3.7 | 50 Hz | 60 s | 0.925 m | 11.846 rad/s | 2 个完整循环 |
| IDLE → 完整步行 → IDLE | 4.0.0 | 50 Hz | 30 s | 0.921 m | 10.265 rad/s | 自动返回 |
| 返回后再次 PLAY | 3.3.7 | 100 Hz | 45 s | 0.874 m | 14.148 rad/s | 完整播放 2 次并返回 |
| 播放途中 IDLE | 4.0.0 | 50 Hz | 20 s | 0.939 m | 10.265 rad/s | 手动返回并持续待机 |
| 正式 ROS 2 节点与仿真桥 | 4.0.0 | 约 50 Hz | 30 s | 0.925 m | 11.467 rad/s | 完整播放后返回 IDLE |

功能检查要求反馈有限、根高度 ≥0.45 m、关节速度 ≤30 rad/s，且覆盖指定状态流程。
ROS 使用 127.0.0.1、Domain 177，不访问真机网络。最后一次遥测控制频率 49.945 Hz，
FSM 平均计算耗时 6.780 ms。

**功能闭环通过，但抖动检查存在告警。** 该 ROS 运行的 JitterMonitor 报告
`crit_ratio=0.0087`、`max_twitch=1.0`，主要涉及腰部 roll 和右肘 pitch；告警原因尚未定位。
这些指标来自 `normal_p0/result.json`，没有计入上述功能通过判据，也没有修改监测阈值。
本次未连接真机，不能据此宣称实机稳定性或硬件安全已验证。

当前默认步行包完成了上述物理检查；其余 5 个导出包完成数值回归，未逐个重跑新的 IDLE
前后衔接物理场景。固定 IDLE 参考之外的运动模型能力仍由所选 checkpoint 决定。

## 复现和报告

命令见 [使用说明](../sdk/policy/instant_track/README.md)。本地报告位于
`output/instant_track/`：

- `idle_models.json`：6 包 ONNX 和目标布局对照、idle 文件校验值。
- `idle_loop_mj337.json`、`idle_play_mj4.json`。
- `idle_replay_100hz_mj337.json`、`idle_interrupt_mj4.json`。
- `ros_idle_play_mj4/instant_report.json`：正式 ROS 功能检查。
- `ros_idle_play_mj4/normal_p0/result.json`、`trace.npz`、`console.log`：原始仿真及抖动记录。

旧的自动播放/FINISHED 版本记录保留在 [初次适配验证](instant_track_validation.md)，
其中的状态语义不再代表当前实现。
