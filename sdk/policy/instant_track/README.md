# InstantTrack / Xmimic SDK3

从 `xmigcs_dex3/policy/instant_track` 移植，使用 `ckpt_438000` 的 EMA `pi` 权重。
6 个完整导出包、参考动作和验证向量均包含在本目录；部署不依赖原项目、训练仓库、PyTorch 或 mjlab。
manifest 中的原始绝对路径仅为来源记录，不参与加载。

## 启动

按项目根目录的安装说明配置 ROS 2、Python 环境及 SDK3 原生库，然后运行：

```bash
# 在 Xmimic_sdk3 根目录
./xrobot3 run --interface lo                    # 本地仿真，默认 MuJoCo 4.0
./xrobot3 run --interface lo --physics 3.3.7    # 已安装稳定版环境时

# 真机 offboard：替换为实际网卡名
./xrobot3 run --interface ROBOT_INTERFACE

# 机载部署，沿用原 SDK3 流程
./xrobot3 deploy --host USER@ROBOT
./xrobot3 body --host USER@ROBOT
./xrobot3 run --host USER@ROBOT
```

`run` 的仿真/真机分别读取 `sdk/config/sdk_a_sim.yaml` 和 `sdk_a_hardware.yaml`，
两者均启用 `instant_track.enabled: true`，启动停在 STOP。
仿真默认 DDS Domain 174，真机默认 0；需要时使用 `--domain`。
如果直接运行控制节点，先设置 `XMIGCS_CONFIG` 为上述对应配置的绝对路径，
不要用历史 `dex_config.yaml` 代替 SDK3 启动配置。

在终端输入完整指令并回车；网页控制台也提供对应按钮：

| 指令 | 行为 |
| --- | --- |
| `ZERO` / `FIX` | 进入准备姿态；SDK3 的 `STAND` 指令也是 FIX 的别名 |
| `INSTANTTRACK` / `B` | 从 ZERO/FIX 进入，2 秒平滑准备后进入 IDLE 循环跟踪 |
| `PLAY` / `P` | IDLE 中开始播放选中动作；HOLD 中续播。准备期的 PLAY 不会排队 |
| `IDLE` / `I` | 提前平滑返回独立 IDLE 循环 |
| `PAUSE` | 暂停动作推进，策略持续推理；PLAY 可续播 |
| `NEXT` / `PREVIOUS` | 选择当前导出包内的参考，不改变 IDLE 或中断正在播放的动作 |
| `STOP` / `ZERO` / `FIX` | 退出跟踪 |

状态流程为 `PREPARING → IDLE → PLAYING → RETURNING → IDLE`。
IDLE 当前循环跟踪 LAFAN1 `sprint1_subject4` 第 **1790–1940 帧**（0 起算，含首尾），
对应 **59.67–64.67 秒**的 5 秒站立片段。原数据为 30 Hz / 151 帧，运行时重采样为
50 Hz / 251 帧。文件为 `motions/lafan_stand_sprint1_subject4_f1790_1940_sdk3_grounded.pkl`。
该版本仅将源根高度统一上移约 31.36 mm，以匹配 SDK3 地面；关节角和朝向保持源数据。
同名 JSON 记录来源帧、SHA-256 和变换。旧的 SONIC idle 文件仍保留，可通过配置切回。
动作开始和返回均有 1 秒过渡，idle 自身首尾也有 1 秒平滑接缝，完整待机循环为 6 秒。
播放完成自动返回 IDLE 后，再次 PLAY 会从选中动作开头播放。
重复选择 INSTANTTRACK 不重置历史、时钟或正在播放的参考。
PLAY 在准备阶段被忽略；需要等待 IDLE / READY 后再次输入。FIX → PLAY 已取消，
所有入口均需先 INSTANTTRACK 进入 IDLE。IDLE 是主动动作跟踪，不是原地位置锁定。
`NEXT/PREVIOUS` 仅切换同一 manifest 内的 motion；当前各包只含一条。
旧的原始单键键盘适配器也支持 `b/p/i/[/]`，默认 SDK3 启动仍使用上述行式终端。

仿真先逐行输入 `HANG ON → ZERO → INSTANTTRACK`，等待 `IDLE / READY`，
进入策略约 4 秒后 `HANG OFF`；确认待机跟踪正常后 `PLAY`。
若 PLAY 提示姿态误差未收敛，继续等待后重试；IDLE / READY 不等于已通过播放准入检查。
本次 MuJoCo 3.3.7 / 100 Hz 测试在第 5 秒起播被拦截，第 8 秒起播通过。
播放途中 `IDLE` 可返回待机；`PAUSE` 会停在当前参考，随后 `PLAY` 续播。
本次测试中，固定姿态的 FIX 单独无支撑停留会失稳；不要把 FIX 当作主动平衡站立策略。
真机需要实际支撑及现场确认；`HANG` 只作用于仿真。STOP 是 SDK3 位置保持，不是硬件断电。

## 模型与控制契约

当前 `config/instant_track.yaml` 保留用户选择的
`model/ckpt_438000`：第一段直行，共 601 帧、12 秒。
停止控制程序后，修改 `export_dir` 并重启可切换为以下任一包：

| 包 | 动作 | 帧数 |
| --- | --- | ---: |
| `ckpt_438000_run1_subject2_first_forward` | 跑步及落腿收尾 | 154 |
| `ckpt_438000` | 第一段直行（当前配置） | 601 |
| `ckpt_438000_squat_001__A362` | 下蹲 | 494 |
| `ckpt_438000_jump_and_land_light_001__A001_M` | 轻跳落地 | 485 |
| `ckpt_438000_salute_002__A067` | 敬礼 | 122 |
| `ckpt_438000_full_backup_before_first_forward` | 完整 walk1_subject1 | 13066 |

相对 `export_dir` 和 `idle_motion_file` 基于 `sdk/` 解析，与运行时工作目录无关。
独立 idle 文件随本目录携带，不依赖 SONIC 的模型权重。
Runtime 校验 SHA-256、29 关节名称、ONNX 输入输出及动作数组。
输入为 `(1,10,99)` 观测历史和 `(1,730)` 未来参考；目标为 `q_default + 0.25 * action`，
参考残差已经在 ONNX 内，部署端不重复叠加，也不额外裁剪 action。
动态参考按 InstantTrack MotionLib 生成：未来第 1–10 帧、20 ms 间隔，当前参考朝向下的
相对位移和旋转、未来根局部线/角速度、关节位置及 `0.1*dq`。IDLE 的速度使用训练中的
中心差分；动作播放与过渡共用连续时间线，未来参考会预览返回和循环接缝。
与 SONIC 共用的是姿态过渡和播放管理，不共用网络输入布局或观测历史。
IMU 沿用 SDK3 的 Euler xyz 机身姿态和机体角速度，不使用 SDK-A 旧仿真安装旋转。

新状态编号为 **18**；SDK3 的 17 已被 FIX 使用。原 SDK-A/WALK 状态保持可用。
当前 SDK3 两个启动配置的实际 `dt` 为 0.02 秒，即 50 Hz 命令/50 Hz 推理。
InstantTrack 也支持 0.01 秒控制循环，按整数 tick 隔拍推理；观测历史、参考帧时钟始终为 50 Hz。
此兼容性不表示其他策略的 YAML 可以不做调整就改全局循环频率。

策略输出使用训练包 Kp/Kd。每个控制周期重新计算串联 PD 力矩约束；接口在 InstantTrack
状态下取训练包与 SDK3 配置力矩上限的逐关节较小值，继续执行并联踝成对限幅和 float32
消息精度保护。真机四个踝电机增益仍为 15/1.25；原始串联目标及上一拍网络 action 不被
串并联转换改写。离开此状态恢复 SDK3 原有限幅配置。
PLAY 时以当前 IDLE 参考检查腿/腰跟踪误差和机体倾角；未收敛时保持 IDLE。
非有限反馈或推理异常转入 STOP，旧播放事件不会自动重启动作。

## 验证

```bash
source env.sh
python scripts/check_instant_track.py             # 6 个包的校验和、观测与 ONNX 对照
python -m unittest policy.instant_track.test_instant_track policy.instant_track.test_sdk3 -v
python scripts/check_instant_track_sim.py --scenario idle --seconds 60
python scripts/check_instant_track_sim.py --scenario play --seconds 30
python scripts/check_instant_track_sim.py --scenario replay --play-at 8 --dt .01 --seconds 50
python scripts/check_instant_track_sim.py --scenario interrupt --seconds 20
.venv-mj4/bin/python scripts/check_instant_track_ros.py  # 仅 loopback，Domain 177，约 30 秒
```

`./xrobot3 check` 也会运行全部 InstantTrack 导出包数值检查。
离线物理检查使用 SDK3 自带 `scene_unitree_visual.xml`、实际 MotorCtrl 序列化及 xmujoco PD；
ROS 检查启动正式控制节点和 SDK3 仿真桥，限定 localhost DDS，不连接真机。
当前 IDLE 行为的验证结果见 [IDLE 验证记录](../../../docs/instant_track_idle_validation.md)，
此前自动播放版本的历史记录见 [初次适配验证](../../../docs/instant_track_validation.md)。
