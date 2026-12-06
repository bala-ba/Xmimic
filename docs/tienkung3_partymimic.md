# TienKung3 PartyMimic v1.0.0

本版本将五个原始训练检查点、对应的 FP32 ONNX 策略、29 自由度机器人场景、网格和控制参数保存在同一个 Git 仓库。仿真和机载推理直接读取仓库内的 ONNX。检查点、ONNX 和验证向量的 SHA-256 记录在各模型目录的 `manifest.json` 中。

| 模型 ID | 训练配置 | 步数 |
| --- | --- | ---: |
| `S1` | Stage 1，8192 个环境 | 120000 |
| `S1_mass` | Stage 1，8192 个环境，质量随机化 | 120000 |
| `S7` | Stage 7，8192 个环境 | 120000 |
| `S7_mass` | Stage 7，8192 个环境，质量随机化 | 120000 |
| `S1_mass_240k` | Stage 1，16384 个环境，质量随机化，模型与策略批量均为 8192 | 240000 |

## 从新检出运行 MuJoCo

以下命令适用于 Linux x86-64 和 Python 3.12。将最后一条命令加上 `--view` 可打开实时窗口。服务器默认使用无窗口模式。

```bash
git clone --depth 1 --branch v1.0.0 https://github.com/bala-ba/Xmimic.git
cd Xmimic
python3.12 -m venv .venv-partymimic
.venv-partymimic/bin/python -m pip install -r sdk/policy/partymimic/requirements-sim.txt
.venv-partymimic/bin/python scripts/partymimic.py check
.venv-partymimic/bin/python scripts/partymimic.py sim --model S1_mass_240k
```

`check` 逐个核对模型文件、PyTorch 和 ONNX 的动作输出、关节顺序、惯量、控制增益与力矩上限。随仓库提供的 `standing_reach` 是一段 5 秒的程序生成抬臂动作。运行结束后打印完成步数、终止原因和关节跟踪 RMSE。物理步长为 5 ms，每四步做一次闭环策略推理。浮动基座从参考首帧初始化。

## 使用自己的动作

```bash
.venv-partymimic/bin/python scripts/partymimic.py sim --model S7_mass --motion assets/tienkung3/standing_reach.npz --view
```

参考文件采用 Retarget_X NPZ 格式。`qpos` 的形状为 `(T, 36)`，列依次为世界坐标骨盆 xyz（米）、骨盆四元数 wxyz 和 29 个关节角（弧度）。`fps` 是正的标量。`joint_names` 可选，提供时按名称重排，否则使用模型清单定义的顺序。运行时重采样到 50 Hz。应至少提供三个策略帧。原 20 条基准动作的相对文件名列在 [benchmark_clips.csv](../sdk/policy/partymimic/benchmark_clips.csv)，使用自有数据目录中的对应 NPZ 即可复测。

策略读取最近 10 帧的 99 维观测，以及未来 10 帧的 730 维目标。原生仿真在动作边界保留最后一个真实样本的速度，对越界的保持帧将骨盆线速度、角速度和关节速度清零。SDK 的交互播放使用已有的待机、动作过渡和返回待机轨迹。

## 安装和部署 SDK

机载路径使用 Linux x86-64、ROS 2 Jazzy（Ubuntu 24.04 / Python 3.12）或 Humble（Ubuntu 22.04 / Python 3.10）以及对应的 body_control。项目带有这两个平台的消息包和并联踝电机转换库。SDK 安装使用仓库根目录的脚本。

```bash
bash install.sh
bash scripts/setup_mujoco4_dev.sh
./xrobot3 run --interface lo --partymimic S1_mass_240k
```

第二条命令为本地 SDK / DDS 仿真安装 MuJoCo 4 环境，需安装 uv。仅运行机载控制时只需第一条。部署到机器人时，将下面的主机名替换为实际 SSH 目标。

```bash
./xrobot3 deploy --host USER@ROBOT --path Xmimic
./xrobot3 run --host USER@ROBOT --path Xmimic --partymimic S1_mass_240k
```

有线 offboard 模式使用 `./xrobot3 run --interface 网卡名 --partymimic S1_mass_240k`。本地或远程 `run` 均可用 `--motion assets/tienkung3/standing_reach.npz` 替换播放动作。远程相对路径从机载项目目录解析，文件需同时部署。SDK 从 STOP 启动。使用 `ZERO` 或 `FIX` 进入准备姿态，再输入 `INSTANTTRACK`。看到 `IDLE / READY` 后输入 `PLAY`。回放走 SDK 原有的 50 Hz 关节与 IMU 反馈、力矩限制和并联踝转换链路。此发布的验证覆盖 MuJoCo 和软件控制链路，实机运行需现场核对对应硬件配置。

## 资源

- [五套模型和清单](../sdk/policy/partymimic/models)
- [训练机器人 MJCF](../assets/tienkung3/urdf/tiangong3_train.xml) 和 [含地面的仿真场景](../assets/tienkung3/scene.xml)，共同使用 [网格](../assets/tienkung3/meshes)
- [机器人资源许可](../assets/tienkung3/LICENSE-TienKung) 和 [PartyMimic 第三方说明](../sdk/policy/partymimic/THIRD_PARTY_NOTICES.md)

如需从原始检查点重建 ONNX，使用装有 PyTorch 2.9、NumPy 和 onnx 的独立开发环境，运行以下命令。导出前会用随包向量校验 EMA 策略输出。日常仿真和机载推理直接使用已发布的模型。

```bash
python scripts/export_partymimic.py sdk/policy/partymimic/models/S1_mass_240k/ckpt_240000.pt /tmp/partymimic.onnx
```

## 版本验证结果

在 Linux x86-64、Python 3.12、MuJoCo 4.0.1 和 ONNX Runtime 1.23.2 下测试。表中动作完成数按原始参考长度统计，骨盆高度或倾斜误差超过阈值会提前终止。

| 模型 | 示例关节 RMSE | 20 条基准动作完成数 |
| --- | ---: | ---: |
| S1 | 0.54° | 20/20 |
| S1_mass | 0.78° | 20/20 |
| S7 | 0.44° | 18/20 |
| S7_mass | 0.43° | 19/20 |
| S1_mass_240k | 0.88° | 20/20 |

五个策略均通过硬件配置下的离线 FSM 测试。240k 策略另外通过 23 秒的 localhost ROS 2 / DDS 双进程仿真，完成准备、待机、播放示例和返回待机。仿真最低骨盆高度为 0.972 m。SDK 抖动监测记录少量肩关节瞬态告警，实机机械响应尚未验证。
