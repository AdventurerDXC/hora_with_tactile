# USB CDC 协议与状态后处理

本文以 `PC_monitor` 的可执行编解码和串口工作线程为依据。偏移均从 0 开始，表中范围包含两端。文中的回包指这套上位机可识别的电机遥测；回包与执行完成是两个事件。 [电机协议](../docs/PC_monitor/motor_protocol.py) · [触觉协议](../docs/PC_monitor/protocol.py)

## 连接和消息方向

GUI 打开同一个 USB CDC 串口收发，配置为 `460800`、8 数据位、无奇偶校验、1 停止位，关闭 `xonxoff`、`rtscts`、`dsrdtr`。参考实现的读取超时是 2 ms，写入超时是 200 ms，每次读取 1 至 4096 字节。部署程序可保留这些参数作为通信起点，控制循环的超时另设，并实测目标平台延迟。串口是字节流，read 返回长度和 USB 传输边界都不能充当协议帧边界。 [串口参数](../docs/PC_monitor/serial_worker.py#L202) · [pySerial API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)

在 Windows 使用已确认的 COM 口，在 Linux 优先使用系统提供的稳定设备路径。端口号由配置显式指定，有多台设备时核验设备身份。联调前关闭对同一端口的 GUI 占用。重连时建立新会话，要求重新收齐电机状态。主机接收时间反映本地解析时间，帧内没有板端采样时间。部署器在启动时用最新状态帧验证失能、使能和预抓姿。Stage 2 的 `telemetry` 模式继续使用最新状态帧，`echo` 模式按已发送轮次匹配序号及时间窗。电机请求跳过周期状态帧使用的序号 `0`。 [GUI 端口枚举与连接](../docs/PC_monitor/main.py#L30) · [回包关联](../docs/PC_monitor/main.py#L750)

| 方向 | 帧头 | 长度 | 内容 |
| --- | --- | ---: | --- |
| 主机 → 控制板 | `A5` | 10 | 单电机命令 |
| 控制板 → 主机 | `5A` | 16 | 单电机遥测 |
| 控制板 → 主机 | `FF 66` | 79 | 单触觉板 ADC |

## 主机至控制板，电机命令帧

数据段等价于 `struct.pack("<BBBBf", 0xA5, id, cmd, seq, value)`，再加小端 16 位 CRC。

| 偏移 | 长度 | 字段 | 类型和约束 |
| --- | ---: | --- | --- |
| 0 | 1 | SOF | `0xA5` |
| 1 | 1 | 电机 ID | `uint8`，`0..16`。`0xFF` 仅允许广播失能 |
| 2 | 1 | 命令 | `uint8`，见下表 |
| 3 | 1 | 序号 | `uint8`，GUI 全局计数，每条命令加一并模 256 |
| 4–7 | 4 | 参数 | 小端 IEEE-754 `float32`，必须有限 |
| 8–9 | 2 | CRC | 小端 `uint16`，覆盖字节 `0..7`，包含帧头 |

| 命令号 | 功能 | GUI 编码参数 |
| --- | --- | --- |
| `2` | `IMPEDANCE_POSITION` | 关节的绝对角度值，GUI 单位为度。直接编码为 float |
| `5` | `CALIBRATE_ZERO` | `0.0`，逐电机，作为独立校零流程 |
| `6` | `ENABLE` | `0.0`，逐电机 |
| `7` | `DISABLE` | `0.0`，逐电机或用 ID `0xFF` 广播 |

编码器接受 `0..7` 的命令号。GUI 对 `0、1、3、4` 没有给出语义，部署器只提供上表明确的操作。位置参数按 GUI 的角度单位编码。GUI 的 ±180°、0.1° 是界面范围和步进。实际机械范围、传动比和板端坐标约定见[策略输入与动作](policy_io.md)。 [命令编码器](../docs/PC_monitor/motor_protocol.py#L67) · [目标滑块](../docs/PC_monitor/motor_control.py#L89) · [逐条位置编码](../docs/PC_monitor/main.py#L720)

## 控制板至主机，电机状态帧

布局等价于 `<BBBHffBH`。末尾 CRC 前的 payload 为 14 字节。

| 偏移 | 长度 | 字段 | 类型和解析 |
| --- | ---: | --- | --- |
| 0 | 1 | SOF | `0x5A` |
| 1 | 1 | 电机 ID | `uint8`，只接受 `0..16` |
| 2 | 1 | 序号 | `uint8`，供请求关联 |
| 3–4 | 2 | 位置 | 线缆为小端 `uint16`，解释为有符号 Q15 |
| 5–8 | 4 | 母线电压 | 小端 `float32`，GUI 显示单位 V，拒绝非有限数 |
| 9–12 | 4 | 温度 | 小端 `float32`，GUI 显示单位 °C，拒绝非有限数 |
| 13 | 1 | 状态位 | `uint8`，原样保留 |
| 14–15 | 2 | CRC | 小端 `uint16`，覆盖字节 `0..13` |

位置先做二补码符号扩展，`s = u if u < 0x8000 else u - 65536`，再得到 `angle_rx_deg = s * 180 / 32768`。因此 `0x4000 → +90°`、`0xC000 → −90°`、`0x8000 → −180°`。这个角度仍在回传坐标系内。该帧没有关节速度、电流、力矩、控制板时间戳、全手采样批次号、目标位置或独立执行成功码。GUI 解析时用 `monotonic()` 添加主机收帧时间。 [电机回包解码](../docs/PC_monitor/motor_protocol.py#L178) · [Q15 转换](../docs/PC_monitor/motor_protocol.py#L29) · [遥测显示](../docs/PC_monitor/motor_control.py#L158)

| 掩码 | 含义 |
| --- | --- |
| `0x01` | `MOTOR_ENABLED` |
| `0x02` | `ZERO_CALIBRATING` |
| `0x04` | `ZERO_VALID` |

其余 bit 的含义需板端确认。`ZERO_VALID` 可能反映已有零点，GUI 在收到校零响应后仍提示“不能确认本次校零成功”。GUI 对任何通过协议校验的遥测更新显示，对注册过回调的请求才按 `(ID, seq)` 和有效期匹配，回调窗口 3 s 是 GUI 的实现参数。部署端应分别维护遥测、请求关联、执行状态，按会话与实际 TX 时间追踪待确认请求，避免序号回绕时占用仍未清理的同一键。写成功、收到 CRC 正确的回包、按要求进入状态和机械到位应分别记录。 [状态位](../docs/PC_monitor/motor_protocol.py#L19) · [GUI 回调](../docs/PC_monitor/main.py#L678) · [校零状态文案](../docs/PC_monitor/motor_control.py#L783)

## 控制板至主机，触觉帧

| 偏移 | 长度 | 字段 | 类型和解析 |
| --- | ---: | --- | --- |
| 0–1 | 2 | SOF | `FF 66` |
| 2 | 1 | 触觉板 ID | `uint8`，GUI 配置 `0..11` |
| 3–4 | 2 | 帧计数器 | 大端 `uint16`，按 65536 回绕 |
| 5–76 | 72 | 36 个 ADC | 线缆顺序，每个大端 `uint16`，GUI 显示为 6×6 |
| 77–78 | 2 | 累加和 | 大端 `uint16`，`sum(frame[:77]) & 0xFFFF` |

触觉板 ID 与电机 ID 是不同命名空间。按帧型分流后只把电机位置送入关节状态。触觉可保留原值、计数器、接收时间及掉帧统计，或在验证完整帧后丢弃。GUI 显示层使用 `clip(adc - offset, 0, 4096)`，这个偏移只用于触觉显示。接收解析器不按触觉板 ID 过滤；GUI 在分发阶段检查配置列表。 [触觉解码](../docs/PC_monitor/protocol.py#L91) · [GUI 配置](../docs/PC_monitor/main.py#L45) · [ADC 显示后处理](../docs/PC_monitor/widgets.py#L201)

## 校验和流拆包

两种电机帧使用 CRC-16/CCITT-FALSE，初值 `0xFFFF`，多项式 `0x1021`，输入输出均不反射，最终异或 `0x0000`。ASCII `123456789` 给出 `0x29B1`。CRC 数值以小端写入电机帧，与触觉的大端累加和分别验证。 [CRC 实现](../docs/PC_monitor/motor_protocol.py#L53)

1. 保留跨 read 的缓冲区。循环搜索候选帧头，单独到达的末尾 `FF` 或 `5A` 先保留。候选有效但长度未到齐时暂留。
2. 遇到 `FF 66` 先按 79 字节及其校验验证。有效时整帧消费，触觉 payload 内的 `5A` 即使组成合法电机帧也属于触觉。`5A` 的候选校验长度、ID、CRC 和浮点有限性。
3. 候选失败时从当前位置推进一个字节重同步，避免跳过紧跟的真帧。无效前缀不进入策略。可沿用源码的“先分出电机，再给触觉解析器”的做法，或用统一解析器直接产出两类对象。
4. 为部署器记录两类有效帧数、各类校验失败、丢弃字节数及部分帧积压；读取分块、缓冲区上限和候选等待策略要测试。断开时清空半帧和会话状态。触觉流繁忙时避免让触觉记录阻塞电机回包发布。 [共享流分流](../docs/PC_monitor/motor_protocol.py#L105) · [触觉重同步](../docs/PC_monitor/protocol.py#L48) · [混合帧测试](../docs/PC_monitor/test_motor_protocol.py#L54)

以下是用原编码器生成的**离线**对照向量。第三行是失能协议向量。

```text
电机 0，命令 2，seq=42，30 度   A5 00 02 2A 00 00 F0 41 17 71
电机 0，seq=42，90 度，24 V，35 °C，status=5
                                  5A 00 2A 00 40 00 00 C0 41 00 00 0C 42 05 BC 4F
广播失能，seq=43                 A5 FF 07 2B 00 00 00 00 12 76
```

## 发送队列与控制流程

- **位置轮次。** GUI 每 50 ms 按 ID 从小到大编码 17 条命令 `2`，拼成 170 字节，一次交给串口工作线程写入。每条有独立 CRC 与序号，批次边界由主机维护，不能据此假设 17 轴同步生效。GUI README 记载 F411 按 2.5 ms 槽轮询驱动板，需以目标固件与实测确认。 [位置批量发送](../docs/PC_monitor/main.py#L720) · [周期配置](../docs/PC_monitor/motor_control.py#L43) · [Windows GUI 原 README](../docs/PC_monitor/README.md)
- **队列。** GUI 串口线程独占读写，队列上限 64；同类未发送的位置轮次保留最新一轮，周期失能查询按电机合并。已进入写入的批次无法撤回。当前 worker 保存 `expected_responses` 元数据，写循环实际只检查写入字节数。普通位置轮次不会等待 17 条 ACK 才发送下一轮。部署器若启用请求关联，应在写出时登记，区分已替换、成功写出和收到回包。短写需要进入故障流程，因为批次可能已有部分命令到达。 [发送队列](../docs/PC_monitor/serial_worker.py#L117) · [串口写循环](../docs/PC_monitor/serial_worker.py#L225)
- **使能和校零。** GUI 逐电机使能或失能，按约 3 ms 的主机槽排队。使能轮后约等 100 ms 再启位置轮次。校零流程先逐电机失能，等约 100 ms 后发送校零；再等约 50 ms 开始逐电机失能轮询，并以约 350 ms 的窗口统计响应。启用控制前清理未写出的周期失能轮询。等待时间和 GUI 内部状态不能替代 17 路板端反馈与校准确认。 [GUI 参数](../docs/PC_monitor/motor_control.py#L43) · [阶段切换](../docs/PC_monitor/motor_control.py#L511) · [失能轮询](../docs/PC_monitor/motor_control.py#L706)
- **停机。** GUI 断开时尝试发一次广播失能。部署器在限时结束、`Ctrl+C` 或故障时取消待发位置，并尝试依次写出三条 `ID=0xFF, CMD=7, value=0.0`，每条独立序号和 CRC。单次写入失败仍继续尝试剩余次数。广播按无回包设计。独立硬件防护及确认要求见[台架联调与验收](bringup.md)。 [GUI 断开](../docs/PC_monitor/main.py#L472) · [部署串口线程](src/hongkong_deploy/transport.py)
