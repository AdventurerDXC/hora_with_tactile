# HongKong Hand 的 HORA Stage 2 实物部署

部署器预期在主机上独占控制板的 USB CDC 串口，用纯 Python 完成 17 个关节的遥测解析、PyTorch 推理和绝对位置指令发送。模型及归一化器可在 CPU 上运行。独立包位于 `src/hongkong_deploy/`，可在没有 ROS、Qt 和 Isaac Gym 的环境中运行。旧的仓库入口 `deploy.py` 服务于 Allegro 的 ROS 部署。 [现有 Allegro 部署代码](../hora/algo/deploy/deploy.py)

| 文档 | 用途 |
| --- | --- |
| [USB CDC 协议](usb_protocol.md) | 字节布局、字节序、校验、拆包、遥测与命令队列 |
| [策略输入与动作](policy_io.md) | 17 路关节映射、102 维短观测、Stage 2 历史、检查点与位置命令 |
| [Python 项目架构](architecture.md) | 文件职责、线程边界、控制循环、建议的开发顺序 |
| [台架联调与验收](bringup.md) | 标定、故障注入、上电分阶段放行和记录要求 |

## 已核实的接口

| 边界 | 已核实 |
| --- | --- |
| 主机至控制板 | 一条电机命令 10 字节。位置控制一轮拼接 17 条，合计 170 字节 |
| 控制板至主机 | 电机回包每个 ID 一条 16 字节帧。触觉每个板 ID 一条 79 字节帧，两者共享 RX 字节流 |
| 策略观测 | `obs: [B, 102]`，`proprio_hist: [B, 30, 34]`，实物 `B = 1` |
| 推理中间量与输出 | 历史编码为 8 维，actor 第一层输入为 110 维，动作 `mu: [B, 17]` |
| 关节与周期 | 电机 ID、URDF 和策略关节顺序一致。训练控制周期约 50 ms，原 GUI 位置发送周期也为 50 ms |

本地用三个 `ball_20261223/stage2_nn` 检查点严格加载模型和两套归一化统计，CPU 合成输入均得到有限的 `[1, 17]` 动作。另对照了全部 17 个关节名和 17 组 URDF 范围，并运行了 `PC_monitor` 的 16 项纯协议测试。 [策略加载实现](../hora/algo/padapt/padapt.py#L181) · [策略关节顺序](../hora/tasks/hongkonghand_hora.py#L25) · [协议测试](../docs/PC_monitor/test_motor_protocol.py)

硬件配置引用已核验的 URDF。回包与执行的时序、断连行为和看门狗的验收项见[台架联调与验收](bringup.md)。

## 安装与离线验证

从仓库根目录运行。部署包支持 Python 3.8 及以上，可直接使用现有的 `hora` 环境。以下安装命令复用该环境已安装的构建工具、PyTorch、pySerial 和 PyYAML。在新环境中可用 `python -m pip install ./deploy` 安装依赖。

```bash
conda activate hora
python -m pip install --no-build-isolation --no-deps ./deploy
python -m hongkong_deploy run \
  --policy-config deploy/configs/task_policy.yaml \
  --checkpoint outputs/HongKongHandHora/ball_20261223/stage2_nn/model_best.ckpt
```

上面的 `run` 只校验配置并完成一次 CPU 推理，也会打印 checkpoint 的 SHA-256。部署包也可单独分发，部署时携带策略配置、硬件配置和 checkpoint。需要从源码调试时，可用 `PYTHONPATH=deploy/src python -m hongkong_deploy ...`。

```bash
python -m hongkong_deploy replay capture.bin
python -m hongkong_deploy replay session.jsonl \
  --policy-config deploy/configs/task_policy.yaml --checkpoint model_best.ckpt
```

第一条解析原始 CDC 字节，第二条用已记录的关节角和已提交目标重建历史，并比对原推理动作和仿真限位后的目标。再传 `--hardware hardware.yaml` 可核对实物限位后的候选目标。回放需使用原 checkpoint。记录中断、脱落的 tick 或动作不一致会报错。

## 台架操作

```bash
python -m hongkong_deploy monitor --port /dev/ttyACM0 --seconds 10 --record monitor.jsonl
python -m hongkong_deploy probe-disabled --port /dev/ttyACM0 --execute
python -m hongkong_deploy calibrate-zero --port /dev/ttyACM0 --motor 6 --execute
```

`monitor` 只读。固件若只在收到命令后回包，监控中可能只看到触觉。后两条会向控制板写入，按 [台架步骤](bringup.md) 操作。校零会先对 17 轴发送失能，再对指定轴发送一次校零。零点有效标志应结合物理参考验证。

打开 [hardware.yaml](configs/hardware.yaml)，填写串口、全手共用的跟踪误差上限、母线电压与驱动温度范围、回包最长存活时间。控制板回传与命令若都是同零点、同正方向的关节端度数，将 `joint_degrees_verified` 设为 `true`，部署器会自动换算度和弧度。原配置中的固件验证项保留各自的状态。

关节上下限和最大速度从 `urdf_path` 读取。复制配置或单独分发时，保留 YAML 到 URDF 的相对路径，或改填绝对路径。把选定权重的 SHA-256 填入单独的 [task_policy.yaml](configs/task_policy.yaml)。另见[可选关节覆写和软件默认值](architecture.md#可选参数)。

```bash
python -m hongkong_deploy run --policy-config deploy/configs/task_policy.yaml \
  --hardware deploy/configs/hardware.yaml --checkpoint outputs/HongKongHandHora/ball_20261223/stage2_nn/model_best.ckpt
python -m hongkong_deploy run --policy-config deploy/configs/task_policy.yaml \
  --hardware deploy/configs/hardware.yaml --checkpoint outputs/HongKongHandHora/ball_20261223/stage2_nn/model_best.ckpt \
  --arm --seconds 5 --record run.jsonl
```

`--arm` 需在交互终端运行。每次提示出现后，先确认当前环境中灵巧手有完整运动空间，再输入 `yes`。

1. **进入预抓姿。** 第一次确认后读取 17 个关节角。实测起点须在反馈验收范围内。首条位置目标取实测角在命令范围内的最近点，发送后检查反馈，再从该目标执行按步长和速度限值规划的同步五次轨迹。未指定 `pregrasp_rad` 时使用训练任务的默认球抓姿。预抓姿须在实物与训练限位的交集内。
2. **运行 Stage 2。** 到位并稳定后继续保持预抓姿、检查电机状态，等待第二次确认。第二次输入 `yes` 后才初始化策略历史并开始计时。`--seconds 5` 表示这一阶段运行 5 秒，省略时使用硬件配置的 `max_run_seconds`。
3. **关停。** 到时、在任一阶段按 `Ctrl+C`、拒绝确认或发生通信/控制故障时，停止追加位置指令，串口线程尝试依次发送三条独立的广播 `DISABLE` 后关闭。终端报告主机完整写入的次数。广播没有执行回包，台架须保留独立停机手段及物体承接。

当前硬件配置使用 `policy_feedback_mode: telemetry`。Stage 2 每 50 ms 读取 17 轴最新状态做推理，并在整批位置命令完整写入后提交目标。周期上报的状态帧可用于观测，无需每轮序号回显。反馈超龄、状态异常、跟踪超限或写入失败都会关停。支持稳定序号回显的固件可使用 `echo` 模式，逐轮配对回包后再提交目标。 [默认球抓姿](../hora/tasks/hongkonghand_hora.py#L36) · [台架联调与验收](bringup.md)

`feedback_limit_margin_rad` 只扩大实测反馈的验收范围。例如设为 `0.2 rad` 时，命令范围 `[0.1, 1.5] rad` 对应反馈范围 `[-0.1, 1.7] rad`。省略该项时使用零余量。位置命令继续使用 URDF 与设备配置的工作限位，反馈原始角度也继续用于跟踪误差检查和构造观测。

启动时按 `motor_slot_s` 的间隔逐轴发送失能和使能命令。每批写完后，在 `startup_feedback_timeout_s` 内核对 17 轴的新状态，默认等待至多 300 ms。可用板端周期上报的状态帧确认，无需命令序号回显。缺轴或状态未切换时，报错列出相应电机 ID。

移动到预抓姿和等待第二次确认时，位置指令按 50 ms 周期完整写出，跟踪和到位检查使用最新的 17 轴状态。独立的 `probe-disabled` 保留逐轴序号配对，便于诊断。`echo` 模式的策略回包预算由 `response_timeout_s` 和 50 ms 周期共同约束。诊断时可用 `--record` 查看发出的命令及收到的电机状态。

若提示 `pregrasp did not settle`，终端会打印到位容差、已确认的稳定帧数，以及最后一次校验中超差的关节 ID、名称、实测角、目标角和有符号误差。所有关节在最后一次校验中均处于容差内时，终端也会注明，方便核对稳定帧数。

日志按新文件写入，队列有上限并报告丢弃。CLI 的退出码为 0（正常）、1（校验或运行故障）或 130（被中断）。

### 关节位置 CSV

从仓库根目录运行 `run --arm` 时，每次会话会自动在 `deploy/logs/` 创建一个 `stage2_<UTC 时间戳>.csv`，终端会打印文件路径。每行对应一个成功提交位置目标的 Stage 2 周期，预抓姿阶段不写数据行。`--record` 仍可同时保存 JSONL 诊断日志。

| 列 | 含义 |
| --- | --- |
| `time_s` | 本次位置批次写完的主机单调时间，相对于首条成功提交的策略指令，单位为秒 |
| `joint_feedback_rad` | 该次推理使用的 17 个实测关节角，单位为弧度 |
| `joint_command_rad` | 该次推理产生且经部署限位后下发的 17 个绝对目标，单位为弧度 |

两列关节数据都以 JSON 数组存入单个 CSV 单元格，关节顺序为电机 ID `0–16`，与策略配置一致。反馈是在发出该行指令前取得的控制输入。评估实物跟踪误差时，可以把指令与后续反馈按时间对齐。

绘图脚本使用 Matplotlib，在 CSV 旁生成同名 PNG。即使终端已激活 Conda，也可用以下命令调用系统 Python，避免加载 Conda 的共享库。将示例中的 CSV 路径换成实际日志即可。

```bash
env -u LD_LIBRARY_PATH -u LD_PRELOAD /usr/bin/python3 -I \
  deploy/logs/plot_positions.py deploy/logs/stage2_20261224T140819.169068Z.csv
```

## 开发测试

```bash
PYTHONPATH=deploy/src:. python -m pytest -q deploy/tests
HONGKONG_STAGE2_CHECKPOINT=outputs/HongKongHandHora/ball_20261223/stage2_nn/model_best.ckpt \
  PYTHONPATH=deploy/src:. python -m pytest -q deploy/tests
```

指定 checkpoint 的测试会把部署器与训练版 `ActorCritic` 逐 tick 对照。其余测试通过假串口覆盖协议、时序、标定和目标提交。
