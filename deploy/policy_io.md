# Stage 2 策略输入与位置命令

## 关节顺序和单位

按电机 ID 直接索引 17 维向量，回包到达顺序可以不同。以下顺序与 URDF 的 17 个转动关节和 `HongKongHandHora.JOINT_NAMES` 逐项核对过。仿真内部的 PhysX 重排发生在任务边界，实物侧采用这里的策略顺序。表中上下限是策略用的仿真范围，单位为 rad。硬件工作限位另行标定，即使最终运行范围更窄，观测归一化仍用训练上下限。 [策略关节顺序](../hora/tasks/hongkonghand_hora.py#L25) · [仿真重排](../hora/tasks/hongkonghand_hora.py#L263) · [URDF](../assets/HongKong_Hand/urdf/HongKong_Hand.urdf)

| 电机 ID / 策略索引 | URDF 关节名 | 下限 | 上限 |
| ---: | --- | ---: | ---: |
| 0 | `thumb_cmc_fe_joint` | 0.1 | 1.5 |
| 1 | `thumb_cmc_ro_joint` | 0 | 1.5 |
| 2 | `thumb_mcp_fe_joint` | 0 | 1.5 |
| 3 | `thumb_pip_fe_joint` | 0 | 1.5 |
| 4 | `thumb_dip_fe_joint` | 0 | 1.5 |
| 5 | `index_mcp_aa_joint` | -0.7 | 1.4 |
| 6 | `index_mcp_fe_joint` | 0 | 1.5 |
| 7 | `index_pip_fe_joint` | 0 | 1.5 |
| 8 | `index_dip_fe_joint` | 0 | 1.5 |
| 9 | `middle_mcp_aa_joint` | -0.7 | 0.7 |
| 10 | `middle_mcp_fe_joint` | 0 | 1.5 |
| 11 | `middle_pip_fe_joint` | 0 | 1.5 |
| 12 | `middle_dip_fe_joint` | 0 | 1.5 |
| 13 | `ring_mcp_aa_joint` | -1.2 | 0.5 |
| 14 | `ring_mcp_fe_joint` | 0 | 1.5 |
| 15 | `ring_pip_fe_joint` | 0 | 1.5 |
| 16 | `ring_dip_fe_joint` | 0 | 1.5 |

### 电机角度到 URDF 角度

先按[协议文档](usb_protocol.md)将 Q15 回传变成 `angle_rx_deg`。ID 一致只确定索引。单关节方向、零点、回传角度代表轴端还是关节端、命令端已否应用传动比以及 Q15 回绕均需验证。GUI 将滑块角度值直接写入 `float32`，板端换算无法从此主机源码确定。硬件配置应独立记录两条映射，建议先验证线性模型：

```text
q_meas_rad[i]  = rx_scale_rad_per_deg[i] * unwrap(angle_rx_deg[i]) + rx_offset_rad[i]
cmd_angle_deg[i] = tx_scale_deg_per_rad[i] * q_cmd_rad[i] + tx_offset_deg[i]
```

符号可包含在 scale 内。只有实测收发采用同一机械坐标、同一比例、同一零点时，才取互逆参数。只有收发工况均确认是同向、同零点的关节端度数时，才使用直接的 degree/radian 换算。若有效行程跨越 Q15 边界，应结合物理允许范围和前一有效状态消歧；重连后用已知参考点重建，避免将回绕误判成大幅移动。每台手按 ID 保存经确认的 RX/TX 转换、机械范围、校准版本以及关节名称。

## 每个控制 tick 的观测

控制周期取训练的 `6 × 0.0083333 s ≈ 50 ms`。相同周期也见于 GUI 的位置轮次。收包可连续运行，但每个有效控制 tick 只生成一帧特征。不按单电机回包或触觉帧追加历史。 [训练控制配置](../configs/task/HongKongHandHora.yaml#L18) · [仿真步进和裁剪](../hora/tasks/base/vec_task.py#L251)

1. 取得 17 个校验通过、状态可用且足够新的位置，按 ID 放入同一快照。检查最老样本的年龄、每轴是否已在本会话刷新及此快照的轴间时间跨度，避免新旧数据混用；具体阈值由台架量测确定。触觉帧另分流。电压、温度、状态位、序号和时间戳供监控使用。
2. `q_meas[t]` 是已校准的实测关节角。`q_target[t]` 是形成此观测时上一控制区间实际下发且完成主机侧提交的 17 维绝对关节目标，以 rad 留存。回包并未提供目标，应由部署器维护。待排队、被替换和短写的目标均不能冒充已提交值；若板端应用存在不确定延迟，结合前后回包和台架数据评估整轮同步，参见[部署架构](architecture.md)。
3. 逐关节使用仿真范围 `lo_sim, hi_sim` 计算 `q_scaled = (2*q_meas - hi_sim - lo_sim) / (hi_sim - lo_sim)`。这一步保持训练公式，不在此处再次裁剪到 ±1。将缩放后的 17 个实测位置放在前半段，将 **rad 原值**的 17 个目标放在后半段。两个半段各自都按 ID 0 至 16 排列。仿真训练的测量位置加入了默认 ±0.02 rad 的均匀噪声；部署基线使用实测角度，噪声仿真留作离线对照。 [单帧构造](../hora/tasks/hongkonghand_hora.py#L361) · [噪声和裁剪配置](../configs/task/HongKongHandHora.yaml#L35)
4. 历史从最旧到最新，将当前帧追加到尾部。短观测按「最新三帧中的最旧一帧、次新、最新」依次平铺，不按关节交错重排。短观测先做环境的 `clip(±5)`，长历史保留原始 34 维帧。仿真 reset 把一帧无噪的初始实测位置和初始目标填满历史。实物在已确认的稳定预抓姿初始化或重启时可以同样填满缓冲区。若已执行预备动作并收集足量有效历史，也可用实际序列做对照。 [历史更新](../hora/tasks/hongkonghand_hora.py#L361) · [环境裁剪](../hora/tasks/base/vec_task.py#L278)

```text
frame[t] = concat(q_scaled[t, 0:17], q_target_rad[t, 0:17])  # (34,)
H[t] = [frame[t-29], ..., frame[t]]                          # (30, 34)
obs[t] = clip(H[t][-3:].reshape(102), -5, 5)                 # (102,)
obs_batch    = float32(obs[t][None, :])                     # (1, 102)
history_batch = float32(H[t][None, :, :])                   # (1, 30, 34)
```

采用固定 50 ms 节拍。缺 ID、过期或时间跨度超限时阻止该帧推进策略与目标积分，按故障策略处理。不得用零或触觉值补缺失关节，也不得把任意重复旧帧当成已观测的 20 Hz 历史。

## 检查点及推理顺序

使用同一训练任务的 Stage 2 `.ckpt`，内含 `model`、`running_mean_std`、`sa_mean_std`。Stage 1 的 `best.pth` 提供训练时的教师和策略权重，缺少 Stage 2 的适应器及其归一化状态。部署前记录所选 checkpoint 的哈希、训练配置和评估结果。采用可信的本地 checkpoint，测试环境可用 `torch.load(path, map_location="cpu", weights_only=True)`。模型和两个归一化器都用严格加载，三者调用 `eval()`，在 `torch.inference_mode()` 中使用 `act_inference()`。 [Stage 2 加载与保存](../hora/algo/padapt/padapt.py#L181) · [PyTorch torch.load](https://docs.pytorch.org/docs/stable/generated/torch.load.html)

| 张量或层 | HongKong Hand 配置与本地检查点核对 |
| --- | --- |
| `running_mean_std.running_mean` | `[102]` |
| `sa_mean_std.running_mean` | `[30, 34]`，按时间位置和特征保存统计 |
| `adapt_tconv.channel_transform.0.weight` | `[32, 34]` |
| `adapt_tconv.low_dim_proj.weight` | `[8, 96]`，卷积后 3 个时间位置 |
| `actor_mlp.mlp.0.weight` | `[512, 110]`，输入为 102 维与 8 维隐向量拼接 |
| `mu.weight` | `[17, 128]`，确定性输出为 `[1, 17]` |

分别用短观测和长历史各自的归一化器，`normalize(x) = clip((x - mean) / sqrt(var + 1e-5), -5, 5)`。部署参数与训练 `ActorCritic` 一致，`actions_num=17`、`input_shape=(102,)`、`proprio_hist_shape=(30,34)`、`actor_units=[512,256,128]`、`priv_mlp_units=[256,128,8]`、`priv_info=True`、`proprio_adapt=True`、`priv_info_dim=9`。这保留模型结构和教师分支的权重兼容性。推理字典只提供归一化后的 `obs` 和 `proprio_hist`。历史产生 `tanh(e)` 的 8 维隐向量，模型在内部与短观测拼接。无需提供训练用的 9 维特权信息、物体位姿、12 片触觉或高斯采样噪声。 [归一化逻辑](../hora/algo/models/running_mean_std.py#L54) · [Stage 2 推理](../hora/algo/padapt/padapt.py#L86) · [ActorCritic](../hora/algo/models/models.py#L61)

## 17 维动作变成 17 条命令

```text
a           = clip(mu[0], -1, 1)
q_candidate = q_target[t] + a / 24
q_sim       = clip(q_candidate, lo_sim, hi_sim)
q_cmd       = hardware_guard(q_sim, last_committed_target, measured_state)
value_deg   = joint_rad_to_tx_deg(q_cmd)                     # 按 ID 校准
wire        = concat(encode_motor(id=i, cmd=2, seq=s_i, value=value_deg[i])
                    for i in range(17))                   # 170 字节
```

这是每个 50 ms 控制周期最多约 `0.04167 rad`（`2.39°`）的目标增量。仿真以**上一绝对目标**为积分基准，直接从实测位置重复加增量会改变策略语义。位置目标是绝对角度，wire 参数为小端 `float32`；无需把目标编码为 Q15 或套用 GUI 滑块的 0.1° 舍入。对真实机械施加标定的软限位、速度限制及跟踪偏差约束，保持最后实际下发的受限目标作为下一步积分基准，以免未发出或被裁掉的增量累积。任何无效映射、非有限数、失去状态或不确定的部分写入进入故障流程。 [仿真目标积分](../hora/tasks/hongkonghand_hora.py#L482) · [PC 位置发送](../docs/PC_monitor/main.py#L720)

数值例（仅在收发映射已确认是关节端度数的假设下）：ID 6 的实测 `0.75 rad` 在 `[0, 1.5]` 中缩放后为 `0`。上一已提交目标 `0.8 rad`、输出 `0.6` 时，若限位不触发，新目标是 `0.825 rad`，即约 `47.269°`。下一观测该轴目标字段记 `0.825`，不写角度值 `47.269`。
