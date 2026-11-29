# CyberDuck V2 Roulade NoPhase Best

## 任务

`CyberDuckV2-Flat-Roulade-Recovery-Speed150-NoPhase`

在 Recovery-Speed150 配方上，**只从 actor 观测里去掉 `progress`/`head_latch`**，critic 仍保留这两维作为训练期特权输入。目标是实机可用的 46 维 actor。

## 接口

- actor：**46**（base_ang_vel 3 + projected_gravity 3 + joint_pos 12 + joint_vel 14 + last_action 14）
- critic：55
- 动作：14（12 位置 + 2 踝速度，mouth 保持）
- 控制：50 Hz，回合 5 s
- 契约：`cyberduck_roulade_nophase_obs46_v1`

## 评估

训练内评估（32 env，play=True）：

- 成功：31/32 = **96.9%**（iter 3250）
- 头触地：100%
- 平均最大翻滚角：368.9°

独立评估（64 env，seed 1，yaw 0）：

- 成功：60/64 = **93.75%**
- 头触地：100%
- 平均最大翻滚角：369.3°

## 漂移（尚未直线化）

固定 yaw 0：

- 最大前进：约 0.344 m
- 最大横向：约 0.698 m（约为前进的 2 倍，向 +y / 左）
- 末朝向：约 70.4°

即当前仍是"向左过肩滚"，不是矢状面前滚。

## 使用

```bash
uv run --no-sync duck-play CyberDuckV2-Flat-Roulade-Recovery-Speed150-NoPhase \
  --agent trained --checkpoint-file deploy/cyberduck_v2_roulade_nophase_best/model.pt \
  --num-envs 1 --viewer native
```

评估：

```bash
uv run --no-sync python -B tests/test_cyberduck_roulade_training.py eval \
  --task CyberDuckV2-Flat-Roulade-Recovery-Speed150-NoPhase \
  --checkpoint deploy/cyberduck_v2_roulade_nophase_best/model.pt \
  --num-envs 32 --steps 260 --seed 0 --yaw-deg 0 \
  --output .artifacts/roulade/nophase_best_eval.json
```

## 目录

```text
model.pt                 # iter 3250 best
params/                  # 训练时 agent/env 快照
metrics/eval_yaw0_64env_seed1.json
metrics/drift_yaw0.json
videos/nophase_best_model3250.mp4
videos/nophase_best_model3250_frames.png
manifest.json
README.md
```

## 限制

- 仿真 `.pt`，不是 ONNX，也未做实机标定。
- 训练在 4000–4500 轮退化并早停；不要使用 3500 之后的检查点。
- 仍向左偏，矢状面直线化尚未完成。
- 部署 runtime 必须把 actor 改成 46 维并删除 `obs[46]/[47]`。
