# SONIC Track · SDK3

接入自 `/home/lzp/projects/xmigcs_dex3/policy/sonic_track`，使用导出包
`export_100000_20261103_111558`（训练步数 100000）。encoder、decoder、契约及
三个参考动作均随本目录携带，运行不再依赖源项目、训练环境或源项目的 MuJoCo 模型。

## 启动仿真

当前工作区的 `.venv` 和 `.venv-mj4` 已补齐 `joblib==1.6.0`。新环境按根目录安装流程执行
`bash install.sh` 和 `bash scripts/setup_mujoco4_dev.sh`。已有环境只需补依赖：

```bash
cd /home/lzp/projects/Xmimic_sdk3
uv pip install --python .venv/bin/python joblib==1.6.0
uv pip install --python .venv-mj4/bin/python joblib==1.6.0
./xrobot3 check
./xrobot3 run --interface lo
```

默认使用 MuJoCo 4.0；切换到 3.3.7：

```bash
./xrobot3 run --interface lo --physics 3.3.7
```

在启动后的控制终端中逐行输入，或使用 `http://127.0.0.1:12888/` 的按钮：

```text
HANG ON
ZERO
SONICTRACK
```

保持吊带，等待日志出现 `READY / IDLE LOOP`，进入 SONIC 约 3 秒后输入：

```text
HANG OFF
```

此时策略自动跟踪待机循环。要播放默认步行动作，输入：

```text
PLAY
```

完整步行约 20.58 秒，加上前后各 1 秒过渡后自动返回待机。返回 IDLE 后切换下蹲：

```text
NEXT
PLAY
```

下蹲参考约 9.86 秒，结束后同样返回待机。`IDLE` 提前平滑返回待机；`STOP` 退出策略。
仿真验证采用上述初始吊带流程，未将静态 ZERO/FIX 当作无支撑的平衡控制器。

## 指令语义

| 指令 | SONIC 行为 |
| --- | --- |
| `SONICTRACK` / `SONIC` / `T` | 从 ZERO 或 FIX 进入；约 1 秒姿态/增益准备，约 2 秒后 READY |
| `PLAY` / `P` | READY 且 IDLE 时播放选中参考；准备期指令不会排队，播放中重复指令不重启 |
| `NEXT` / `]`、`PREVIOUS` / `[` | 循环选择步行/下蹲；不会中断正在播放的动作 |
| `IDLE` / `PAUSE` / `I` | 约 1 秒过渡回移动的待机循环，历史观测保持连续 |
| `ZERO` / `FIX` / `STOP` | 退出 SONIC，恢复相应 SDK 状态和力矩上限 |

IDLE 会继续运动和推理。需要退出策略时使用 `STOP`；SDK STOP 是位置保持控制。
从其他策略切换过来需要先进入 ZERO 或 FIX。**先选择 SONICTRACK 再 PLAY**；
InstantTrack 也需要先选中策略、进入 IDLE，再使用 PLAY；FIX → PLAY 已不再直接启动跟踪。
重复选择 SONICTRACK 不重置当前播放或历史。配置 `control_tool: keyboard` 时可用
`z → t`、`p`、`i`、`[` / `]`、`c`；默认终端模式使用上表命令并回车。

## 真机接口

SONIC 已在 `sdk/config/sdk_a_hardware.yaml` 启用，使用现有 ROS 2 29 关节消息、
硬件 IMU 反馈、真实 `sptlib` 并联踝转换及 SDK 力矩限幅。启动方式与其他 SDK 策略相同：

```bash
./xrobot3 interfaces
# 将 ROBOT_INTERFACE 替换为实际有线网卡名称
./xrobot3 run --interface ROBOT_INTERFACE
# 或使用已经完成部署且驱动已启动的机载环境
./xrobot3 run --host USER@ROBOT
```

使用实体支撑完成 `ZERO → SONICTRACK` 准备；`HANG` 只作用于仿真。
此次未连接或驱动真机；实机零位、IMU 安装、方向和运动稳定性仍需现场验证。
具体验证范围见 [验证记录](../../../docs/sonic_track_validation.md)。

## 接口与配置

- 配置：`config/sonic_track.yaml`。相对路径以项目的 `sdk/` 为根；可使用绝对路径。
- 默认参考：`idle_loop_001__A028.pkl`；可选动作：步行 A022、下蹲 A362。
- 主循环读取 `RobotData.control_dt_`，支持 0.01 或 0.02 秒，策略固定 50 Hz。
  当前两个 SDK3 启动配置均为 0.02 秒；不兼容的时间步会在加载时明确报错。
- 状态编号 19，避免与 SDK_A=16、FIX=17、INSTANTTRACK=18 冲突。
- encoder 输入 1751，输出 64；decoder 输入 994，输出 29。保留源策略的未来参考、
  10 帧分项历史、朝向对齐、动作缩放/裁剪、PD 参数及关节顺序映射。
- 使用 SDK3 自带 `scene_unitree_visual.xml` 和 MotorCtrl/PD 仿真链路。
  真机使用训练 effort 与 SDK 限值的较小值，再经并联踝与 float32 发布保护。
- 非有限反馈、非法输出或推理异常进入 STOP；重新启动需要显式经过 ZERO/FIX。
- `/sdk_a/status` 和 `/sdk_a/performance` 提供 `sonic_track` 状态、当前/选中动作、
  READY 标志和推理次数；Web 控制台已显示这些信息。

修改模型时应整体替换验证过的导出包；运行时检查模型和映射的 SHA-256。
PKL 动作通过 joblib 加载，仅使用可信的本地导出文件。

## 验证命令

```bash
cd /home/lzp/projects/Xmimic_sdk3
source env.sh
python scripts/check_sonic_track.py
python -m unittest policy.sonic_track.test_sonic_track policy.sonic_track.test_sdk3 -v

# 离线物理闭环，无 DDS；默认 .venv 为 MuJoCo 3.3.7
python scripts/check_sonic_track_sim.py --scenario walk
python scripts/check_sonic_track_sim.py --scenario squat
python scripts/check_sonic_track_sim.py --scenario idle
# 100 Hz 控制循环，推理仍为 50 Hz
python scripts/check_sonic_track_sim.py --scenario walk --dt 0.01

# MuJoCo 4.0
.venv-mj4/bin/python scripts/check_sonic_track_sim.py --scenario squat

# 正式 ROS 2 节点 + 仿真桥，仅 loopback，独立 Domain 178
.venv-mj4/bin/python scripts/check_sonic_track_ros.py --scenario walk
python scripts/check_sonic_track_ros.py --scenario squat
```

ROS 验证每次创建独立输出目录、使用临时控制台端口，避免覆盖旧结果或占用交互控制端口。
详细报告保存在 `output/sonic_track/`，其中 ROS 原有 SDK-A 指标不是 SONIC 成功判据，
应查看 `sonic_report.json` 的动作阶段及物理检查结果。
