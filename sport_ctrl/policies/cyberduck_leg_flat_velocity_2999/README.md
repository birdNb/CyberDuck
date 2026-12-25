# CyberDuck_Leg Flat Velocity 2999

## 任务

`CyberDuckLeg-Flat-Velocity`

对应回放视频 `videos/gait_2_4hz_model2999_walk_arrow.mp4` 的平地行走策略。检查点为 `model_2999.pt`，动作尺度 `0.5 rad/action`，目标步频约 2–4 Hz。

## 接口

- actor：**61**
- critic：**76**
- 动作：**14**，全部为位置目标；`mouth_joint` 保持 HOME
- 控制：50 Hz（`dt=0.005`，`decimation=4`），回合 20 s
- 契约：`cyberduck_leg_velocity_obs61_v1`

actor 观测按下面顺序拼接，单位与训练一致：

| 切片 | 项 | 维数 | 含义 |
| --- | --- | --- | --- |
| 0:3 | `base_ang_vel` | 3 | 机体系角速度，rad/s |
| 3:6 | `projected_gravity` | 3 | 机体系重力方向 |
| 6:20 | `joint_pos` | 14 | 相对 HOME 的关节位置，rad |
| 20:34 | `joint_vel` | 14 | 关节速度，rad/s |
| 34:48 | `actions` | 14 | 上一拍原始动作 |
| 48:51 | `command` | 3 | 机体系 `vx, vy, wz`，m/s、m/s、rad/s |
| 51:55 | `head_command` | 4 | 本任务保持 0 |
| 55:61 | `body_command` | 6 | 训练快照范围约 ±0.005 m / ±0.05 rad |

关节与动作顺序：

```text
r_hip_yaw, r_hip_roll, r_hip_pitch, r_calf, r_ankle,
l_hip_yaw, l_hip_roll, l_hip_pitch, l_calf, l_ankle,
neck_pitch, head_pitch, head_yaw, head_roll
```

动作映射：

```text
q_target = HOME + 0.5 * action
```

训练命令范围：`vx∈[-0.4, 0.4]`，`vy∈[-0.3, 0.3]`，`wz∈[-1.0, 1.0]`。机体系 `+X` 为嘴朝前。

## 默认站立姿态

默认站立姿态就是当前 `HOME`，定义在 `src/ht_microduck/robot/cyberduck_leg_constants.py` 的 `HOME_JOINT_POS`。几何根高 `0.1937 m`；PD 受载后任务契约里的站立高度是 `STAND_Z = 0.1910 m`。行走策略的动作相对这套 HOME。嘴保持 `mouth_joint=0`。

单位为 rad，括号内是度：

| 关节 | 右腿 | 左腿 |
| --- | --- | --- |
| 髋 yaw | `0.00`（`0.00°`） | `0.00`（`0.00°`） |
| 髋 roll | `+0.0873`（`+5.00°`） | `-0.0873`（`-5.00°`） |
| 髋 pitch | `+0.85`（`+48.70°`） | `+0.85`（`+48.70°`） |
| 小腿 | `-1.20`（`-68.75°`） | `-1.20`（`-68.75°`） |
| 踝 | `+0.35`（`+20.05°`） | `+0.35`（`+20.05°`） |

| 关节 | 数值 |
| --- | --- |
| 颈 pitch | `-0.18`（`-10.31°`） |
| 头 pitch | `-0.10`（`-5.73°`） |
| 头 yaw / 头 roll / 嘴 | `0.00` |

髋滚转内倾是为了抵消足底约 5° 倾斜，让脚掌贴地。颈、头低头是为了让站立重心前后居中。

按当前 HOME 渲染的视图：

正视：`images/home_front.png`  
侧视：`images/home_side.png`  
斜视：`images/home_iso.png`

![默认站立正视](images/home_front.png)

![默认站立侧视](images/home_side.png)

![默认站立斜视](images/home_iso.png)

检查点内含 actor 观测归一化统计。部署推理必须先按 `actor_state_dict` 里的 `obs_normalizer._mean/_std` 归一化，再送入 MLP。

## 评估

独立评估（32 env，play=True，seed 0，各 10 s）：

固定 `vx=0.30`：

- 实际 `vx` 均值 **0.198 m/s**，MAE **0.107 m/s**
- 摔倒率 **0/32**，坍塌率 **0/32**
- 根高均值 **0.194 m**，最低 **0.186 m**
- 单脚支撑 **0.947**，每只脚步频约 **2.43 Hz**

站立 `vx=0`：

- 实际 `vx` 均值 **-0.006 m/s**
- 摔倒率 **0/32**，坍塌率 **1/32**
- 根高均值 **0.193 m**，最低 **0.138 m**
- 双脚支撑 **0.960**

单环境回放固定 `vx=0.30`、10 s：实际 `vx` 均值 **0.194**，每只脚 **2.4 Hz**，单脚支撑 **0.956**。

速度跟踪仍落后于指令，不能把 0.30 m/s 指令当成已经跟上的实机速度。

## 使用

```bash
uv run --no-sync duck-play CyberDuckLeg-Flat-Velocity \
  --agent trained --checkpoint-file deploy/cyberduck_leg_flat_velocity_2999/model.pt \
  --num-envs 1 --viewer native
```

回放时头顶橙色箭头表示当前平面速度指令：方向为指令方向，长度表示大小；零指令不画箭头。

## 目录

```text
model.pt                 # iter 2999
params/                  # 训练时 agent/env 快照
metrics/eval_vx030_stand_32env_seed0.json
metrics/play_vx030_1env.json
videos/gait_2_4hz_model2999_walk_arrow.mp4
videos/gait_2_4hz_model2999_walk_arrow_frames.png
images/home_front.png
images/home_side.png
images/home_iso.png
manifest.json
README.md
```

## 限制

- 这是仿真 `.pt` 检查点，不是 ONNX，也未做实机标定。
- 执行器按 12 路 HTDW-3532 + 3 路 HD1910 的仿真假设接入，不是已确认的实机电机清单。
- 与 `0.25`、`1.0` 动作尺度，以及坐站任务 `CyberDuckLeg-Flat-SitStand` 的检查点不能混用。
- 站立评估 32 环境中有 1 次根高低于 0.14 m。
- 当前仓库尚未提供正式导出与实机 runtime。
