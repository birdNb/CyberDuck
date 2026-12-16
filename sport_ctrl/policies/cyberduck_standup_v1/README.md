# CyberDuck V2 跌倒自启站立（StandUp）部署包 v1

来源：
- 恢复策略：`CyberDuckStandUpFlat` run `2026-12-16_05-34-06_mujoco`，`model_18000.pt`（v26 漂移细化；单策略 stand=0.92, drift=0.21 m）；
- 站姿策略：`CyberDuckStandFlat` `warmstart_stand_s03/model_1499.pt`（四轮 HOME 站姿策略，实测四轮接触 97.5%、姿态误差 0.028 rad）；
- 两者与一个基于重力观测的倾角门控合并导出为**单个 ONNX**。

## 包内容

| 文件 | 说明 |
|---|---|
| `policy.onnx` + `policy.onnx.data` | 混合策略图：两个 512-256-128 MLP + 倾角门控，输入 `obs[1,59], mode[1,1], streak[1,1]`，输出 `actions[1,14], next_mode, next_streak`；观测归一化已烘进各 actor |
| `contract.json` | 完整部署契约：观测/动作布局、关节顺序、默认位、限位、门控参数、安全建议、评估参考 |
| `cyberduck_standup_policy.py` | 参考部署封装（numpy + onnxruntime）：维护 `mode/streak`、拼装 59 维观测、14 维动作解码、head_roll 保持 HOME；含自测 |
| `README.md` | 本文件 |

自测：`python deploy/cyberduck_standup_v1/cyberduck_standup_policy.py`

## 设计说明（混合策略为什么这样）

- 恢复策略从 v2 起身策略出发（v21–v24 低学习率精调）学会了从任意全翻转倒姿起身、把轮速/漂移/站高/倾角压到很好，但最终停留在“三轮支撑 + 右腿外张”的局部最优（右 hip_yaw/roll 原始动作已饱和，直接改输出会倒）。
- 站姿策略从 HOME 四轮姿态出发，能稳定站成 drive 同款四轮 HOME 姿态（四轮接触 97.5%）。
- 门控用观测里的重力方向估计倾角：当机器人接近直立（倾角 < 0.25 rad 连续 20 帧）切到站姿策略，倾角 > 0.50 rad 切回恢复策略。实测 64 env × 多随机种子全翻转倒姿：**100% 起身并收敛到四轮 HOME 站姿**。

## 评估结果（4 个 reset seed：1/2/777/20261215，各 64 env × 500 步，共 256 个随机全翻转倒姿）

均值：`success=1.00, stand≈0.99, h=0.219 m, tilt≈0.45°, 四轮接触≈0.997, 姿态误差 qe≈0.025 rad（4 个 seed 均 0.025）, 轮速 ws≈0.81 rad/s, 水平速度≈0.026 m/s, 位移漂移 mean≈0.29 m（per-seed 0.26–0.31）/ p95≈0.52 m（0.47–0.60）, falls=0`

说明：
- 起身后与 drive/站姿任务的 HOME 四轮站姿一致，头 `head_roll` 保持 0（不歪）；
- 轮速目标限幅 ±10 rad/s，站立后平均轮速 <1 rad/s；
- **残余限制**：起身过程（翻正阶段）平均会平移约 0.3 m（p95 ~0.7 m），站起后不再移动；如需更小位移可继续加强 `position_drift` 惩罚微调恢复策略。

## 控制契约

- 策略频率 50 Hz（`dt=0.02 s`），内环伺服 ≥200 Hz；训练已建模位置指令 16–30 ms 延迟。
- **输入 `obs` 59 维**：

| 切片 | 内容 |
|---|---|
| 0:3 | `base_ang_vel`：陀螺机体系角速度 rad/s |
| 3:6 | `projected_gravity`：`R_base^T · [0,0,-1]`（也用于门控倾角） |
| 6:18 | `joint_pos(12)`：顺序 `l 腿4, neck_pitch, head_pitch, head_yaw, head_roll, r 腿4`，值 = `encoder_reading − HOME默认位`，保留编码器零位偏置 |
| 18:32 | `joint_vel(14)`：实体顺序 `l 腿4, l_ankle, 头4, r 腿4, r_ankle` |
| 32:46 | `last_action(14)`：上一步原始 14 维动作（含 head_roll 原始通道）；reset 时全 0 |
| 46:49 | `twist`：`[0,0,0]` |
| 49:53 | `head_pose`：`[0,0,0,0]` |
| 53:59 | `body_pose`：`[0,0,0,0,0,0]` |

- **输出 `actions` 14 维 = 官方 CyberDuck 动作顺序**：
  `[l_hip_yaw, l_hip_roll, l_hip_pitch, l_calf, neck_pitch, head_pitch, head_yaw, head_roll, r_hip_yaw, r_hip_roll, r_hip_pitch, r_calf, l_ankle, r_ankle]`
  - 12 个关节位置目标 = `HOME默认位 + 0.5 · a[i]`，clamp 到关节限位；
  - **`head_roll_joint`（i=7）目标强制保持 HOME 0.0**（忽略 a[7] 对目标的作用，但 `last_action` 里仍回填原始 a[7]）；
  - 2 个轮速目标 = `20.0 · a[12/13]` rad/s，**clamp 到 ±10 rad/s**；mouth 保持 0。
- **门控状态**：`mode`（0=恢复策略，1=站姿策略）、`streak`（连续直立帧计数）初始均为 0，由 ONNX 输出的 `next_mode/next_streak` 维护；`tilt = acos(clamp(-gravity_body_z / ||gravity_body||, -1, 1))`；`tilt < 0.25` 时 streak+1，连续 20 帧置 mode=1；`tilt > 0.50` 时 mode 切回 0 并清 streak。

默认 HOME 姿态（rad）：
`l_hip_yaw 0, l_hip_roll 0, l_hip_pitch 1.134464, l_calf -1.151917, l_ankle 0,
neck_pitch -1.521229, head_pitch 1.451416, head_yaw 0, head_roll 0,
r_hip_yaw 0, r_hip_roll 0, r_hip_pitch 1.134464, r_calf -1.151917, r_ankle 0`。

## 上机前检查与安全

1. 首次上机加目标变化率限制；`|ω_ankle| ≤ 10 rad/s`（环境已按此限幅）；倾角 >30° 停止/卸力；
2. 标定踝部 10 rad 实际位移反标 20 rad/s scale 与 47:36 同步带；阶跃响应测伺服 kp/kv；端到端时延对齐 16–30 ms；
3. 观测 `joint_pos` 用 `encoder_reading − HOME默认位`，不要用 CAD 真值补偏置；`head_roll` 目标与观测编码器系一致；
4. **必须保持 `head_roll_joint` 目标 HOME 0**，并用原始 a[7] 回填 `last_action`——否则策略输入分布不匹配；
5. 先低速/保护测试起身，再逐步放开倒地姿态范围。

## 使用示例

```bash
cd deploy/cyberduck_standup_v1
python cyberduck_standup_policy.py          # 自测
```

```python
from cyberduck_standup_policy import CyberDuckStandUpPolicy, projected_gravity_from_quaternion_wxyz

policy = CyberDuckStandUpPolicy("deploy/cyberduck_standup_v1")
policy.reset()
# 50 Hz 循环
out = policy.step(
    ang_vel=gyro_body_rad_s,
    projected_gravity=projected_gravity_from_quaternion_wxyz(imu_quat_wxyz),
    joint_pos=encoder_positions_rad_by_joint_name,
    joint_vel=joint_velocities_rad_s_by_joint_name,
    dt=0.02,
)
# out["joint_position_targets_array"] -> 12 个关节位置目标（head_roll 已保持 0）
# out["wheel_velocity_targets_array"] -> [l_ankle, r_ankle] 速度目标（±10 rad/s 内）
```
