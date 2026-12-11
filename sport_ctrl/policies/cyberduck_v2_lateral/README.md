# CyberDuck V2 Lateral

## 任务

`CyberDuckV2-Flat-Lateral`：平地**侧向移动**（左/右）。复用速度任务的环境/ABI，只把 `twist` 指令改成纯横向速度。

## 接口

- actor：225（5 帧历史，每帧 45 维，含 3 维 command）
- critic：52
- 动作：10（8 位置 + 2 踝速度；头颈/嘴保持）
- 控制：50 Hz，回合 20 s
- 契约：`rolling_h5_a10_bounded_v2_vx05`

## 指令

```text
lin_vel_x = 0          （不前后走）
lin_vel_y ∈ ±0.3 m/s   （+y=左，-y=右，机体系）
ang_vel_z = 0          （不主动转向）
```

## 评估（32 env，600 步）

| 指标 | 值 |
|---|---|
| 平均横向速度误差 | 0.022 m/s |
| p95 误差 | 0.112 m/s |
| 左移 / 右移误差 | 0.031 / 0.026 m/s |
| 方向匹配率 | 69.7% |
| 前进残留 | 0.016 m/s |
| 摔倒/终止 | 0 |

## 使用

```bash
uv run --no-sync duck-play CyberDuckV2-Flat-Lateral \
  --agent trained --checkpoint-file deploy/cyberduck_v2_lateral/model.pt \
  --num-envs 1 --viewer native
```

## 目录

```text
model.pt
actor_5999.bin
params/
metrics/lateral_eval.json
videos/lateral_model5999.mp4
manifest.json
README.md
```

## 限制

- `actor_5999.bin` 由同一 `.pt` 导出，供 C++ 轮行服务推理；无需 ONNX 或 PyTorch。
- 实机启用、限速和验收说明见 [轮行控制](../../wheel_run/cpp/README.md#横移策略)。仿真评估未覆盖实机标定。
- 方向匹配率约 70%（含命令斜坡/静止段），稳态跟踪误差约 2 cm/s。
- 横向速度范围 ±0.3 m/s，实机需限速。
