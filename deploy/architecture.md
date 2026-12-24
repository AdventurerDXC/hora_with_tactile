# 纯 Python 部署器的推荐架构

部署器位于 `deploy/src/hongkong_deploy/`，运行依赖包括 PyTorch、pySerial 和 PyYAML。部署包支持 Python 3.8 及以上，可安装到现有的 `hora` 环境并在 CPU 上执行策略。`pyproject.toml` 声明 Python 版本与依赖，安装后可用 `python -m hongkong_deploy` 或同名 CLI 启动。仓库根目录的 `deploy.py` 用于 Allegro 部署。 [现有入口](../deploy.py) · [模型定义](../hora/algo/models/models.py) · [PC_monitor 协议数据类型](../docs/PC_monitor/motor_protocol.py#L29)

```text
deploy/
  README.md
  usb_protocol.md
  policy_io.md
  architecture.md
  bringup.md
  pyproject.toml
  configs/
    task_policy.yaml
    hardware.yaml
  src/hongkong_deploy/
    __init__.py
    __main__.py
    cli.py
    config.py
    protocol.py
    transport.py
    state.py
    joints.py
    observations.py
    policy.py
    commands.py
    safety.py
    runtime.py
    recording.py
  tests/
    test_protocol.py
    test_transport.py
    test_joints.py
    test_policy_io.py
    test_runtime.py
    fixtures/
```

## 源文件职责

| 文件 | 主要职责与接口 |
| --- | --- |
| `__init__.py` | 仅定义包元数据和必要的公开类型。导入时保持端口关闭、延迟加载模型。 |
| `__main__.py` | 调用 `cli.main()`，统一退出码和命令行入口。 |
| `cli.py` | 解析 `replay`、`monitor`、`probe-disabled`、`calibrate-zero`、`run`。接收端口、配置和 checkpoint，安装退出处理，显式启用会运动的操作。 |
| `config.py` | 加载并校验策略配置与每台硬件配置，核对 17 个 ID、关节名、模型尺寸、限位、周期、校准和超时。启动时生成可记录的配置快照。 |
| `protocol.py` | 纯字节处理。实作 CRC、`encode_motor_command()`、混合流 `feed()`，返回有类型的 `MotorResponse` 与 `TactileFrame`。依赖标准库，可以脱离串口做测试。 |
| `transport.py` | 唯一串口所有者。连续读、增量解析、有限发送队列、同类位置轮替换、停止优先级、完整写入或短写事件。记录会话、单调时间、发出序号、待确认请求。 |
| `state.py` | 按 ID 保存主机接收时间、会话、位置、电压、温度和状态。输出冻结的 17 轴快照及年龄、跨轴时间跨度、缺失 ID。触觉进入独立的旁路。 |
| `joints.py` | 提供顺序、默认球抓姿和校准映射。转换 Q15/回传度数到 URDF rad，处理经确认的回绕，转换目标 rad 到命令度数。配置校验确认预抓姿位于实物与训练限位的交集。 |
| `observations.py` | 用 `(q_meas_rad, committed_target_rad)` 构造一帧 34 维，维护长度 30 的原始历史，返回平铺的短观测和长历史；提供 `seed()`、`append()`、`reset()`，可做离线逐 tick 比对。 |
| `policy.py` | 根据匹配的训练配置实例化 `ActorCritic` 和两套 `RunningMeanStd`，严格加载 Stage 2 checkpoint，暴露 `predict(obs, history) -> mu[17]`。启动测一次 CPU 推理，拒绝输入形状错误或输出非有限数。 |
| `commands.py` | 规划预抓姿的五次轨迹，按校准速度和步长选择统一的 50 ms 采样周期数。负责策略动作裁剪、目标积分和 17 项批量编码。 |
| `safety.py` | 管理就绪、显式使能、运行、停止与锁存故障。检查板端状态、快照新鲜度、电压和温度、目标偏差、机械限位、通信异常，安排降级或失能。安全决策独立于 Torch 与日志。 |
| `runtime.py` | 经过第一次确认后读取角度、执行预抓姿轨迹，保持并等待第二次确认。随后初始化历史并运行限时策略。CLI 处理中断，串口线程负责关停。 |
| `recording.py` | 可选 JSONL 记录配置、串口和策略事件。实物部署独立异步记录策略周期的位置反馈与已下发目标到 CSV。两个记录队列有上限，序列化或磁盘拥堵不阻塞控制。 |

训练模型和归一化器的源码本身可只用 Torch。在仓库环境中可直接导入；独立发行时，应把同版本的模型与归一化器显式随包发布，或声明固定版本的本地模块依赖，并通过同输入对照验证。不要在部署进程中导入 `train.py`、Isaac Gym 任务类或旧 ROS 适配器。 [模型定义](../hora/algo/models/models.py) · [归一化定义](../hora/algo/models/running_mean_std.py)

## 配置、运行模式和接口边界

- `task_policy.yaml` 记录任务、模型宽度、历史长度、动作系数、控制周期、训练上下限、关节名和检查点哈希。训练参数不同的模型用不同 profile。
- [hardware.yaml](configs/hardware.yaml) 引用已核验的 URDF，填写设备与固件相关的运行约束。加载器按策略关节名读取 17 路实物上下限和最大速度，策略观测仍使用训练时的上下限。允许按 ID 局部收紧范围或补充坐标转换。 [URDF 关节字段与单位](https://rsync.osuosl.org/pub/ros/ros_wiki_mirror/urdf%282f%29XML%282f%29joint.html)
- `replay` 只读本地文件，`monitor` 只读串口，`probe-disabled` 在明确授权后发送失能查询，`calibrate-zero` 是独立校零流程。`run --arm` 需要交互终端及硬件与模型状态校验，预抓姿运动和策略运动分别获得人工确认。
- 传感器旁路只消费有效的 `TactileFrame`。初版可仅统计数量和延迟，开启原始数据记录也要使用独立的有界队列，避免影响电机遥测。

### 可选参数

默认以 50 ms 为控制周期，每步目标增量取 URDF 速度预算和 `1/24 rad` 的较小值。少数关节需要更紧的约束时，可用 `axes` 只覆写对应 ID。例如：

```yaml
axes:                            # 可选。只列出需要覆写的关节。
  - id: 6                        # 电机 ID，按部署策略的关节顺序。
    max_speed_rad_s: 0.5          # 示例。该轴采用较低的目标速度上限，单位 rad/s。
    max_tracking_rad: 0.05       # 示例。该轴使用独立跟踪误差上限，单位 rad。
```

还可按轴覆写 `working_limits_rad`、`max_step_rad`，或提供五项坐标映射 `rx_scale_rad_per_deg`、`rx_offset_rad`、`tx_scale_deg_per_rad`、`tx_offset_deg`、`rx_turns`。上下限和速度覆写须在 URDF 范围内。未采用标准关节度数换算的轴使用完整的逐轴映射。全手步长也可用顶层 `max_step_rad` 调整。旧的 17 轴完整标定表仍可读取。

常规使用可省略以下软件参数。需要调试时，在 YAML 顶层按实测覆写：

| 参数 | 默认值与含义 |
| --- | --- |
| `motor_slot_s` | 0.003 秒，逐轴命令发送间隔 |
| `policy_feedback_mode` | 省略时用 `echo` 配对序号，当前硬件配置用 `telemetry` 读取最新的 17 轴状态 |
| `response_timeout_s` / `write_timeout_s` | 序号配对回包至多 45 ms，单次串口写入至多 20 ms，自动受回包最长存活时间限制 |
| `startup_feedback_timeout_s` | 0.300 秒，启动失能或使能命令写完后等待 17 轴报告新状态，接受周期遥测 |
| `max_feedback_age_s` / `max_axis_span_s` | 各 0.100 秒，反馈最大年龄和同批 17 轴时间跨度 |
| `max_tick_lateness_s` | 0.010 秒，控制 tick 允许迟到的最大时间 |
| `settle_tolerance_rad` / `settle_frames` | 0.1 rad、连续 3 帧，预抓姿的到位条件 |
| `prepare_timeout_s` | 5 秒，预抓姿移动与到位确认的预算 |

## 两个循环如何协作

```mermaid
flowchart LR
    Board[控制板] <-->|USB CDC| IO[唯一串口线程]
    IO -->|电机遥测| Snapshot[17 轴快照]
    IO -->|触觉帧| Tactile[触觉统计或记录]
    Snapshot --> History[短观测和长历史]
    History --> Policy[Stage 2 推理]
    Policy --> Target[目标积分和限位]
    Target -->|位置批次| IO
    IO -->|完整写入通知| Target
    Target -->|上一已提交目标| History
    Snapshot --> Guard[状态与故障检查]
    Guard -->|阻止策略或请求失能| Target
    Guard -->|停止请求| IO
```

1. I/O 线程独占串口，交替处理有限的 TX 和 RX，向 `state` 发布遥测。高优先级停止请求先于未发出的普通帧。数据发布使用不可变快照或短锁，串口线程内不做推理和重型日志。
2. 控制线程用单调时钟的绝对 deadline 调度 20 Hz。在 tick 开始时选择本轮 17 轴快照，检查新鲜度、状态、时间跨度和上一轮发送结果。`telemetry` 模式读取串口线程接收的最新状态，`echo` 模式使用上一轮匹配到的回包。
3. 用当前快照和上轮已提交目标建立 `frame[t]`，组装模型输入、推理，得到通过几何和速度约束的候选目标。I/O 接收完整批次后分配序号或接受有队列元数据的序号，按 `(session, round_id, motor_id, sequence)` 记录其实际发送与反馈时间。
4. 位置批次完整写入后更新已提交目标，`echo` 模式还要求本轮回包匹配成功。通过电机状态持续检查位置跟踪。遇到短写、观测不足或 `echo` 模式回包超时，停止策略推进。位置命令最多保留一轮待写。
5. 触发控制超时时结束当前会话。退出时将停止请求交给 I/O 线程，取消未发目标，尝试三次广播失能，然后关闭端口和记录器。等待依据串口写超时有界。单次写调用可能跨越期限，因此另有板端和独立防护。 [部署串口线程](src/hongkong_deploy/transport.py)

## 测试文件职责

| 文件 | 验证点 |
| --- | --- |
| `test_protocol.py` | 已知 CRC 和十六进制向量、两类帧交错、任意分块、坏 CRC 和非法 ID、触觉 payload 中的伪电机帧、Q15 正负边界。 |
| `test_transport.py` | 用 FakeSerial 模拟读写、短写、异常和断连，验证队列上限、替换通知、停止顺序、迟到回包和序号回绕后的请求关联。 |
| `test_joints.py` | 从 URDF 与配置核对 17 路命名和限位，验证方向、零点、比例、收发独立映射和已知回绕边界。 |
| `test_policy_io.py` | 校验三帧摊平和 30 帧顺序、归一化、严格加载、推理复现、目标积分与 Q15/度数边界隔离。用相同仿真观测对照模型逐步输出和最终命令 rad。 |
| `test_runtime.py` | 用假时钟验证启动时无写入、快照不完整/过期/超时导致停止推进、重复 tick 不额外积分、故障锁存、重连重新初始化。 |
| `fixtures/` | 保存已知协议向量、脱离硬件可回放的短串口记录及合成张量。按场景注记预期输出与采集版本。 |

建议的交付次序是离线编解码与回放、严格加载模型及输入对照、只读监控、显式失能查询、单轴标定与受限验证，最后接通完整策略。每一步的通过条件见[台架联调与验收](bringup.md)。
