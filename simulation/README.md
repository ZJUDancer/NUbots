# NUbots 接入 RCSSServerMJ

在 NUbots 根目录执行。适配基线是 NUbots `6892e5aa2` 和同级的
`dancer-rcssservermj` `5fd324f`。参考 B-Human `c7293611` 的
`docs/rcssservermj-integration.md` 和 zl_robocup_brain_demo `42da9a7` 的独立仿真入口。
运行时不需要另外两支球队的程序。

## 构建

需要 Linux x86-64、Docker、可用的 NUbots generic 构建镜像和服务器自己的 Python 环境。
新机器按仓库说明安装 uv、Docker，运行 `./b target generic` 准备镜像。
`simulation/container.sh` 默认使用本机的 `local/nubots-rcss:gpu`（如存在）或
`$USER/nubots:generic`，可用 `NUBOTS_IMAGE` 指定。首次构建会用镜像里的 uv 补齐代码生成所需
Python 包，写入独立的 `build-rcss/python`。使用 `JOBS=4` 可减小编译内存占用。

```bash
simulation/build_sim.sh
```

独立 CMake 树只配置 `simulation/roles/rcss.role`，输出 `build-rcss/bin/rcss`。
启动脚本从构建目录用相对路径 `bin/rcss` 运行，确保加载 `config/bin/rcss/` 覆盖。
服务器默认使用 `../dancer-rcssservermj/.venv/bin/python` 和对应仓库的 src。
其他安装位置用 `RCSSSERVERMJ_REPO` 和 `RCSSSERVERMJ_PYTHON` 指定绝对路径。

## 启动比赛

两个终端各运行一条。先用 See 跑 Middle 3v3。两端都将 3 换为 5 即切到 5v5，
对应规则分别为 `mf_26` 和 `ma_26`。两端省略 `--vision` 时默认 RGB。

```bash
simulation/start_sim_server.sh --players 3 --vision see
simulation/start_sim_game.sh --players 3 --vision see
```

等所有球员输出 `Placement complete` 并核对 home/away，聚焦 MuJoCo 窗口，按 K 左队开球，J 右队开球。
开球后服务器依次发 Ready、Set 和 Playing。Ctrl+C 先停球队，再停服务器。

无窗口 RGB 示例需要 EGL。第三条在球员摆放完成后于新终端执行。

```bash
simulation/start_sim_server.sh --players 3 --vision rgb --no-render
simulation/start_sim_game.sh --players 3 --vision rgb
simulation/start_sim_server.sh --kickoff left
```

仅启动一队可追加 `--only-team a` 或 `--only-team b`。队名默认 NUBlue、NURed，可用
`--team-a`、`--team-b` 修改。数字队号默认 41、42，用 `--team-id-a`、`--team-id-b` 修改。
同机运行时每队独占 UDP 端口 10000 加队号，沿用 RobotCommunication 消息和回环广播。
第一支注册的球队是 home。两队分别启动时以实际注册顺序为准。

服务器 `--host`、`--aport`、`--mport` 默认是 127.0.0.1、60000、60001。
球队用 `--host` 和 `--port` 指定球员端口。开球用服务器的 `--host`、`--mport`。
支持同场两支球队分别选择 See 或 RGB，此时服务器要用 `--vision rgb`。
切换视觉在启动球员时选择，无需重新编译。没有比赛中途热切换。

单人诊断可在新开的 See 场次运行以下命令。

```bash
RCSS_VISION=see simulation/container.sh bash -c 'cd build-rcss && exec bin/rcss --team NUbots --team_id 41 --player_id 2 --vision see'
```

## 推理设备

RGB 和实机角色使用同一个 Yolo 模块和 `booster.onnx`。容器用 `--gpus all`，
需要主机有 NVIDIA 驱动、支持 GPU 的 Docker 运行时，镜像中有 ONNX Runtime 的 TensorRT
和 CUDA 提供程序及其动态库。本机验证使用 RTX 5090、ONNX Runtime 1.24.1、TensorRT 10.14.1、
CUDA 12 和 cuDNN 9。可先用以下命令检查运行环境。

```bash
RCSS_VISION=rgb simulation/container.sh nvidia-smi
RCSS_VISION=rgb simulation/container.sh bash -c 'ldd /usr/local/lib/libonnxruntime_providers_{cuda,tensorrt}.so'
```

检查依赖中没有 `not found`。首名球员会先加载模型，首次启动需要等待 TensorRT 编译，
同场其他球员复用 `build-rcss/trt_cache/`。更换 GPU 型号、模型或 TensorRT 版本后可移走此目录再启动。
在球员日志中核对 `Loading YOLO model` 的设备为 `gpu`、出现 `Model loaded successfully`，
并核对缓存里有 `fp16` 引擎。服务器的 EGL 上下文只用于图像渲染。
若 YOLO 加载或推理报错，RGB 球队启动器会停止并提示查看日志。

启动脚本通过 `ROBOT_HOSTNAME` 选择 `config/rcss-rgb` 或 `config/rcss-see`。
See 不需要客户端 GPU，Yolo 按原生角色机制加载 CPU 模型，但没有 Image 输入，不参与推理。
实机角色通过 Booster 控制器执行运动。仿真沿用 SimK1Walk、SimK1Kick 和 SimK1GetUp
原生的 CPU FP32 设置，三个策略直接输出关节控制量。

## 数据路径和限制

- `module/platform/RCSSServerMJ/src/Protocol.*` 负责 TCP 大端长度分帧和嵌套 S 表达式。
  每个球员独立进程、独立连接，每个反馈周期发送一个以 `(syn)` 结束的动作包。异常包或断线结束会话，
  启动脚本停止其余球员。重新启动需使用空闲的球队和号码。
- `Body.*` 将 22 路 HJ 按名称映射到 RawSensors，转换为弧度和弧度每秒。用 K1 模型的头部外参、
  腿部正运动学、相对 IMU 航向和较低足底的位移估算 Sensors 的 Hcw、Htw、Hrw、vTw。
  里程计没有足底压力反馈，滑步和跌倒会引入误差。没有真值定位模式。
- `Vision.*` 将 See 的球、球员和地标转换成 Balls、Robots、BoundingBoxes。
  点地标的四角射线重合，原生 SRIF 使用中心方向。G 是横梁端点，不能直接充当门柱底点。
  空 See 发布空检测。RGB 模式订阅 RGB8 彩色平面，按采集时间从姿态历史取 Hcw，
  发 Image 给原生 Yolo，忽略同时收到的 See。没有请求深度。
- `Referee.*` 从 GS/TI/RI 构造 GameState。按队名匹配，按当前半场换边，Initial 每半场仅摆放一次。
  绝对位置仅用于摆放确认、受罚时的重摆检测和日志。SRIF 按 NUbots 己方球门在正 x 的约定定位。
- `RCSSServerMJ.cpp` 用 TimeTravel 推进 NUClear 时钟，保留原生模块定时和 Director 仲裁。
  视觉消息只在所选来源有新帧时产生，行为与运动沿用原生定时器。SimK1Walk、SimK1Kick、
  SimK1GetUp 经 Servos 输出 BoosterLowCmd，转换为服务器的角度、角速度、kp、kd、tau。
  若某个周期没有新电机命令，会保持最近一组，连续超过五个周期则报错。
- `simulation/roles/rcss.role` 保留 NUSim 比赛角色的定位、规划、策略和技能。
  同机队友通信使用 RobotCommunication。没有加载硬件 DDS、NUSim 共享内存、真值模块和调试转发。
  首版只覆盖 K1 Middle。未标定步态、重训视觉网络或修改比赛战术。
  实测 Ready 走位中有跌倒和原生起身动作，不能保证每名球员在 Set 前到达目标。

## 检查

构建脚本会执行 Catch2 适配测试。以下命令各自启动临时端口的无窗口服务器和两队，
检查所有球员的摆放、Ready 期间进场、比赛状态顺序、视觉和电机计数、场地定位、至少一人完成球定位，完成后关闭进程。

```bash
python3 simulation/check_match.py --vision see --players 3
python3 simulation/check_match.py --vision see --players 5
python3 simulation/check_match.py --vision rgb --players 3
python3 simulation/check_match.py --vision rgb --players 5
```

日志存放在 `build-rcss/match-*/`。每 100 周期输出累计反馈数、视觉输入数、上次回包为止取得的
新电机命令数和诊断位置 xyz。检查 `Initialised field pose`、`First localised ball`、
`Match ... PLAYING`。启动验收不涵盖定位精度、整场稳定性、进球或比赛成绩。
