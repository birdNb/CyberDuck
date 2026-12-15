# CyberDuck V2 侧向移动（Side-Step）部署包 v1

来源：UniLab 任务 `CyberDuckSideStepFlat`，run `2026-12-14_08-18-29_mujoco`，
最终 checkpoint `model_28500.pt`（ONNX 与 checkpoint 权重逐项一致，已校验）。

## 包内容

| 文件 | 说明 |
|---|---|
| `policy.onnx` | 策略网络 `[1,59] → [1,10]`，观测归一化已烘进图里（`(obs-mean)/(std+0.01)`） |
| `policy.onnx.data` | ONNX 外部权重数据，**必须与 `policy.onnx` 放在同一目录** |
| `contract.json` | 机器可读契约：观测/动作布局、关节顺序、默认位、限位、时钟、安全建议 |
| `cyberduck_side_step_policy.py` | 参考部署封装（仅依赖 numpy + onnxruntime），含观测拼装、动作解码、自测 |
| `README.md` | 本文件 |

## 已验证的 ONNX 一致性

用参考 Python 手动复算 MLP（含观测归一化）与 `policy.onnx` 在同一随机观测上的输出：
最大绝对误差 `5.96e-7`，确认 ONNX 图与 checkpoint 数值一致、归一化无需外部再做。

自测：`python cyberduck_side_step_policy.py`（需要 numpy、onnxruntime）。

## 任务效果与限制（部署前必读）

最终模型在 16 env × 500 步确定性评估下的侧移表现（指令 `vy_cmd` ∈ [-0.08, 0.08] m/s）：

| 指令 vy (m/s) | +0.02 | +0.04 | +0.08 | -0.02 | -0.04 | -0.08 |
|---|---|---|---|---|---|---|
| 机体系实测 vy (m/s) | +0.085 | +0.084 | +0.118 | -0.141 | -0.143 | -0.165 |

- 方向全部正确、能持续侧移，站直约 100%，倾角 3.4–4.3°，偏航自旋 0.01–0.02 rad/s；
- **速度幅值不随指令线性变化**：策略按方向选择偏好速度，正向慢于反向；不要当作精确速度伺服使用；
- 评估中出现过偶发摔倒（约 1/16 回合）；上机先加保护。

## 控制契约

- 策略频率 50 Hz（`dt=0.02 s`），内环伺服 ≥200 Hz；训练已建模位置指令 16–30 ms 延迟。
- **动作是 10 维**（侧步任务专用，不是官方 14 维）：
  - `a[0:4]` 左腿 `l_hip_yaw, l_hip_roll, l_hip_pitch, l_calf`
  - `a[4:8]` 右腿 `r_hip_yaw, r_hip_roll, r_hip_pitch, r_calf`
  - `a[8]` 左轮 `l_ankle`，`a[9]` 右轮 `r_ankle`
  - 位置目标：`q_target = HOME默认位 + 0.5 * a[i]`，再 clamp 到关节限位；
  - 轮速目标：`ω_target = 20.0 * a[8/9]` rad/s，clamp 到 ±31.4（建议安全限幅 ±20）；
  - **头颈 4 个关节不在动作里**：必须每拍保持 HOME 默认位
    `neck_pitch=-1.521229, head_pitch=1.451416, head_yaw=0, head_roll=0`；
    mouth 保持 0（闭合）。训练时由任务动作项每步把头部写回 HOME，若实机不保持头部会立刻失稳。
- **观测 59 维**（策略无特权信息；critic 的 `base_lin_vel` 不参与部署）：

| 切片 | 内容 |
|---|---|
| 0:3 | `base_ang_vel`：机体 IMU 陀螺 `[wx,wy,wz]` rad/s |
| 3:6 | `projected_gravity`：`R_base^T · [0,0,-1]`（世界重力在 base 系） |
| 6:18 | `joint_pos(12)`：顺序 `l 腿4, neck_pitch, head_pitch, head_yaw, head_roll, r 腿4`，值 = `encoder_reading − HOME默认位`，**保留编码器零位偏置** |
| 18:32 | `joint_vel(14)`：实体顺序 `l 腿4, l_ankle, 头4, r 腿4, r_ankle`，值 = 关节速度 − 0 |
| 32:46 | `last_action(14)`：上一步 10 维动作补零成 14 维，布局 `[l腿4, 头零4, r腿4, l_ankle, r_ankle]`；reset 时全 0 |
| 46:49 | `twist`：`[0.0, vy_cmd, 0.0]`，`vy_cmd ∈ [-0.08, 0.08]` m/s |
| 49:53 | `head_pose`：`[0,0,0,0]` |
| 53:59 | `body_pose`：步态时钟 `[0,0,0,0, sin(phase), cos(phase)]`，频率 1.0 Hz；每拍 `phase += 2π·1.0·dt`，训练时初始相位在 [0, 2π) 随机，部署可从 0 开始 |

默认 HOME 姿态（rad）：
`l_hip_yaw 0, l_hip_roll 0, l_hip_pitch 1.134464, l_calf -1.151917, l_ankle 0,
neck_pitch -1.521229, head_pitch 1.451416, head_yaw 0, head_roll 0,
r_hip_yaw 0, r_hip_roll 0, r_hip_pitch 1.134464, r_calf -1.151917, r_ankle 0`。

## 上机前检查与安全

1. **安全保护**：首次上机限制关节目标变化率、`|ω_ankle| ≤ 20 rad/s`；倾角 >30° 立即停止/卸力；
   策略原始输出无界，必须先 clamp。
2. **标定三件套**：
   - ankle 转 10 rad 量实际地面位移，反标 `wheel_vel` 的 20 rad/s scale 与同步带 47:36（标称 0.0392 m/rad）；
   - 位置舵机阶跃响应 → 对照真实 kp/kv 与库仑摩擦；
   - 策略 tick → 舵机响应端到端时延，应落在 16–30 ms。
3. **编码器零位**：观测里 `joint_pos` 用 `encoder_reading − HOME默认位`，不要把 CAD 真值偏置补掉；
   动作目标在同一编码器系下发。
4. 用零指令/低幅指令先测侧移方向与保护，再给 `±0.08` 内指令。

## 使用示例

```bash
cd deploy/cyberduck_side_step_v1
python cyberduck_side_step_policy.py          # 自测
```

```python
from cyberduck_side_step_policy import CyberDuckSideStepPolicy, projected_gravity_from_quaternion_wxyz

policy = CyberDuckSideStepPolicy("deploy/cyberduck_side_step_v1")
policy.reset(phase=0.0)
# 50 Hz 循环
out = policy.step(
    ang_vel=gyro_body_rad_s,
    projected_gravity=projected_gravity_from_quaternion_wxyz(imu_quat_wxyz),
    joint_pos=encoder_positions_rad_by_joint_name,
    joint_vel=joint_velocities_rad_s_by_joint_name,
    vy_cmd=0.05,
    dt=0.02,
)
# out["leg_position_targets_array"] -> 8 个腿位置伺服目标
# out["wheel_velocity_targets_array"]-> [l_ankle, r_ankle] 速度目标
# out["head_position_targets"]       -> head/neck 保持 HOME 默认位
```
