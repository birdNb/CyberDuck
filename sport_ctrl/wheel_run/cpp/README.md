# 轮行（C++）

站立后用手柄开轮子。电机指令只从本程序的 CAN 线程发出，使用 `motor/cpp` 的经典 CAN 驱动。头部张望、嘴、灯环、音量、倒地起身和前左翻滚用原来的 Python 实现，跟在旁边跑，把关节角交回这条 CAN 线程。

不要和 `sport_ctrl/wheel_run/wheel_drive.py` 同时开。两套程序会抢 `can0`。

## 电池规格

本机使用 **6S 电池包，容量 3400 mAh，最大放电电流 10 A**。标称电压 22.2 V，满电约 25.2 V。10 A 是电池规格，不是轮行程序的限流值，也不是整机实测峰值。当前 CAN 日志记录的是关节力矩和母线电压，不能据此确认整机峰值电流。

## 编译和启动

在仓库根目录：

```bash
cmake -S /home/aidlux/cyberDuck -B /home/aidlux/cyberDuck/build-wheel
cmake --build /home/aidlux/cyberDuck/build-wheel --target wheel_drive
sudo env CYBERDUCK_IMU_BUS=iic0 /home/aidlux/cyberDuck/build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive
```

需要 root，实时线程才能用 `SCHED_FIFO`。`can0` 如果是 DOWN，程序会自己执行 `motor/setup_can0.sh` 把它拉起来。

开机由本目录上一级的 `wheel-drive.service` 拉起，服务选择 IIC0（GPIO44 SDA、GPIO45 SCL）。启动时先重试 `motor/setup_can0.sh`，再运行轮行程序。安装或更新服务见 `sport_ctrl/wheel_run/README_安装说明.txt`。查看和停止：

```bash
systemctl status wheel-drive
journalctl -u wheel-drive -f
sudo systemctl stop wheel-drive
```

自检不碰电机：

```bash
/home/aidlux/cyberDuck/build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive --self-test
```

常用参数：

```bash
sudo /home/aidlux/cyberDuck/build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive --vmax 10 --no-balance
sudo env CYBERDUCK_IMU_BUS=iic0 /home/aidlux/cyberDuck/build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive --swap-wheels
```

`--help` 能列出全部参数。姿态文件默认是 `sport_ctrl/pose_contrl/pose_config.yaml`。

## 怎么开

上电后关节是卸力的。长按 Y 约 1 秒，腿才柔和进 `drive` 姿态。进驾驶后的前 3 秒轮子只保持当前位置，之后才跟摇杆。

再按一次 Ctrl+C 才退出。只按一次会先卸力，停在等待。

## 手柄

和 Python 版同一套北通键位。左摇杆向左时左轮变慢、右轮变快，车向左转。

| 操作 | 作用 |
| --- | --- |
| 左摇杆上下 | 前进 / 后退。松杆和起步都有斜坡 |
| 左摇杆左右 | 行进中差速转弯；只有横向时内侧轮停、外侧轮转 |
| RT + 右摇杆左右 | 横向移动。站稳后先回中，按住 RT 再向左/右拨到 ≥35% 并保持 160 ms |
| 右摇杆上下 | 不按 RT 时升降；按住 RT 时纵轴不生效，斜推也不会触发手动伸缩 |
| LT | 半速变全速。不按约 ±10 rad/s，按住约 ±20 rad/s。侧倾也从半幅变满幅 |
| Y 短按 | 两轮停稳、摇杆回中时开关 Pitch LQR；进入驾驶时默认关 |
| Y 长按 | 卸力等待时，按住约 1 秒再进入轮行 |
| B | 单按先刹停轮子，进入 `unload` 姿态，到位后卸力；过渡中再按一次，立即在当前位置卸力。程序不退出 |
| RB | 开关头部张望。默认关。卸力等待时也能开，腿保持卸力 |
| 右扳机 | 配置了横移模型时专用于横移，不鸭叫。未配置横移模型时保留张嘴和鸭叫 |
| X | 切换灯环灯效 |
| 十字键上下 | 喇叭音量，一格 5% |
| 十字键左右 | 左右侧倾。默认半幅，按住 LT 到满幅。侧出和回中约 24°/s |
| LB | 倒地后才启用起身。推理在 C++ 里一直跑，不带动关节。再按 LB 退出。起身时轮子锁定 |
| A | 前左翻滚。再按 A，或满 5 秒，退出。翻滚时轮子仍跟摇杆 |

摇杆有两根以上同时卡在 ±0.5 附近时，这一帧摇杆和按键都丢掉，只保留 B。

## 横移策略

开机服务用 `--lateral-model` 加载 `sport_ctrl/policies/cyberduck_v2_lateral/actor_5999.bin`。需要有效 IMU、原厂左右轮接线、100 Hz CAN 节拍和新鲜的关节反馈。轮行解锁后，其他运动输入回中、两轮停稳且没有表演动作时才能触发。按住 RT 拨杆后先刹轮，再缓慢过渡到训练站姿；实测到位后开始 50 Hz 推理。未配置模型时，右摇杆横轴保留旧版自转功能。

横移仅执行 8 个腿关节的模型动作，从实测腿角用约 1 秒渐入，腿目标最大变化率 8 rad/s。过渡、执行、回位期间双轮均只发 `0 rad/s`（不卸力），模型的踝部输出只记日志，不下发；动作历史中的双轮动作也置零。两轮反馈仍按每轮 50 Hz 交替查询。锁轮与仿真腿轮联合模式不同。接管期间暂停 Pitch LQR、升降、侧倾、普通轮行和翻滚/起身；头颈仍保持实机外壳姿态，不由策略控制。松开 RT、摇杆回中或反向、B、断连、陈旧策略帧、故障反馈或发送异常仍立即撤销步态。确认停稳、姿态和反馈允许后回到横移前的轮行高度，等摇杆回中再交还控制权；普通轮行的轮速不受影响。

横向速度输入为训练范围 ±0.30 m/s，按训练斜坡 0.05 m/s² 增加。持 RT 并保持同向摇杆可持续运行，不再按仿真 20 s 回合强退；60° 倾角、陀螺和 IMU 时效检查保持有效。加速度连续 120 ms 不在 6–14 m/s² 内才因普通越界退出；≤3 或 ≥23 m/s² 仍立即退出。进出步态仍需直立、停稳；腿力矩为训练的 2 N·m 或配置的更小值，保留防堵转。实机 `0x1F` 和 `0x1C` 使用电机内环，无法照搬仿真 PD，也没有仿真接触传感器参与终止判断。长按 Y 后的 50 Hz 日志新增策略时间戳、IMU、关节观测、横向指令、整形前后动作，可对照同表的实际发送轮速和反馈。首次实机验证使用防跌支撑。

重新导出和离线加载验证（在仓库根目录）：

```bash
python3 sport_ctrl/wheel_run/export_lateral.py --output sport_ctrl/policies/cyberduck_v2_lateral/actor_5999.bin
build-wheel/sport_ctrl/wheel_run/cpp/wheel_drive --self-test --lateral-model sport_ctrl/policies/cyberduck_v2_lateral/actor_5999.bin
```

## Pitch 自平衡

Pitch LQR 用机身俯仰角和角速度反馈，只给 3/8 号髋 Pitch 叠加镜像位置补偿。膝、髋 Roll 和头颈指令不参与平衡。IMU 以陀螺预测姿态，并用重力方向缓慢校正；检测到左右轮共同加速或减速时暂缓加速度校正，避免把纵向加速度当成机身倾斜。横移、翻滚、起身执行时暂停 LQR。

启用后轮速 CAN 指令从 10 Hz 提到 20 Hz。姿态稳定时（当前和 120 ms 预测俯仰均不超过 ±3°，且未触发限速），起步、松杆和换向沿用普通轮行的斜坡与低通（默认 40 rad/s²、40 ms）。超过 3° 后逐步收紧，到 8° 时斜坡上限降到 8 rad/s²；髋补偿饱和或进入保护停车也用保护斜坡。可以显式传 `--balance-accel` 设置更低的全过程上限。已在向前滚动并减速时，当前或预测前倾超过 3° 会额外放缓前进制动，7° 时前进制动限为当时斜坡的 50%。不会主动给正轮速，也不影响保护停车；前倾时正常松杆停车距离可能增加。

提高了 LQR 的俯仰角与角速度权重，髋补偿变化率从 50°/s 提到 65°/s；每侧上限仍为 12°（`--balance-max`），堵转和力矩限制不变。当前或预测俯仰达到 8° 开始限速，达到 22°、IMU 无效或超过 60 ms 未更新时，轮速目标渐回零，不主动卸力，且不自动恢复驱动。停稳后短按 Y 退出；恢复直立、IMU 有效后再短按 Y 开启。

增益按身体周期求解离散 LQR，使用名义小角度模型 `pitch'' = -4 pitch' - 30 u`（`u` 为髋补偿角，弧度）。旧的 `--balance-kp`、`--balance-kd` 不再接受。本机开机服务用默认补偿方向；实测 `--balance-flip` 会在双轮锁零时放大初始后倾，因此不启用。该参数只用于验证不同安装方向，不改变 IMU、轮速方向或保护阈值。复测时先用防跌支撑静止确认前后倾均被拉回，再从 `--vmax 4 --balance-accel 3` 开始，分别验证前进、后退、松杆与换向。离线自检不代表实机不会摔倒。

## 线程

| 线程 | 优先级 | 周期 | 做什么 |
| --- | --- | --- | --- |
| 看门 | 70 | 20 ms | 记录 CAN 和轮速线程心跳异常 |
| CAN | 60 | 100 Hz | 独占 CAN 收发，按预算轮询并判断链路状态 |
| 轮子 | 50 | 100 Hz | 轮速目标、斜坡和低通 |
| 身体 | 40 | 100 Hz | 升降、侧倾、自平衡、站立保持 |
| IMU | 30 | 200 Hz | 读原始角速度和加速度 |
| 手柄 | 20 | 4 ms | 读 `/dev/input/js*` |
| 表演 | 普通 | 20 ms | 跟 Python 伴随程序交换头部和策略角度 |
| 主线程 | 普通 | | 状态切换和日志 |

站立过渡使用五次平滑插值。默认 CAN 线程每 10 ms 计算并下发一次各身体关节的位置目标；到位保持仍是 50 Hz，翻滚和起身推理也保持 50 Hz。驾驶时身体 `0x1F` 每拍最多发 4 路，查询码为 `0x00`（不随位置回包）；状态用独立的 `0x0E` 轮询。常规轮速 `0x1C` 封顶 10 Hz，Pitch LQR 时封顶 20 Hz，状态轮询预算不变；卸力时优先发零轮速和停止指令。

正常驾驶、横移或站立过渡中单按 B 时，轮子只接收零速度指令，不追踪 `unload` 中 1/6 号的多圈角度。两轮停稳后，身体先收髋 Roll，再收其他关节；确认到位才自动卸力。缺少目标、没有确认停车或没到位时，轮速保持为零，需再按 B 直接卸力。已在待机、正在执行起身/翻滚或退出服务时，保持直接卸力行为。

站立过渡和驾驶时，CAN 线程用在线电机的有效位置回包判断链路是否恢复。PCAN-USB 重绑即使使系统的 RX 计数归零，收到新回包也不会误触发卸力。持续掉线或连续 9 秒收不到有效位置回包，仍会进入保护并尝试重连。

关节堵转保护要求位置反馈持续有效、同向误差达到 3° 且连续 0.9 秒未明显移动。误差回到死区、换向、关节移动或位置反馈过期，都会重置这段计时。电压回包不计作位置反馈。

## 伴随程序

`show_bridge.py` 由 `wheel_drive` 自己拉起，一般不用手开。它复用 Python 里的 `HeadLook`、`Mouth`、`LedRing`、`DuckVolume`、`GetupPolicy`、`RouladePolicy`。

舵机走原来的串口，灯环由本程序拉起 `LED_Ring/white_flow.py`，手柄 X 在这里切灯效。开机服务 `led-boot` 保持关闭，运控退出后也不再把它拉起来。灯的 5V 仍由 `led-5v` 供电。叫声走原来的喇叭。头俯仰（11）、脖子（12）和起身/翻滚的腿，角度经 `/tmp/cyberduck-wheel-show.sock` 交给 C++。

脖子和头俯仰用 1 N·m。起身和翻滚的腿用 2 N·m。12 号在 2 N·m 时跟不住。

## 日志

长按 Y 或 `--no-wait-y` 触发轮行后创建 `sport_ctrl/logs/YYYYMMDD_HHMMSS_uuuuuuZ.csv`。文件名取轮行程序启动时间（UTC，含微秒），回到待机时暂停，同一进程再次进入轮行则续写原文件。每秒记录 50 行（20 ms 一行，时间戳精确到毫秒），保留最近 20 个文件，不限制每个文件的行数。字段：

- `cpu_busy_pct` / `cpu_core_peak_pct`：整机 CPU 占用 / 最忙核心占用，按两次采样间的 CPU 时间差计算。
- `gpu_busy_pct`：驱动提供时记录 GPU 占用，读不到则留空。`cpu_max_c`、`gpu_max_c`、`npu_max_c` 分别是对应热区的最高温度（°C）。这些传感器数据每 200 ms 刷新一次，中间的行沿用最近读数；无读数留空。
- `voltage_v` / `battery_pct`：来自 12 号电机的母线电压（V）及估算电量，电压回包约 2 Hz。未收到电压回复或回复超过 2 秒时留空。
- `joint_1_pos_rad` 到 `joint_15_pos_rad`：1–12 为 CAN 编码器角度（1/6 是轮子，保留编码器回绕）；13/14/15 为串口编码器的头部 yaw、roll 和嘴，相对配置零位。对应的 `joint_N_age_ms` 为反馈年龄。没收到反馈时两列均空，超过 300 ms 时只保留年龄。50 Hz 是记录频率，不是各编码器的反馈频率。
- 复盘自平衡可按 `phase` 与 `mono_ns` 对齐 `fwd` / `turn`、规划轮速 `cmd_l/r`、发给 CAN 的 `wheel_l/r_sent_rad_s`（含指令年龄）、轮速实测 `fb_l/r`、`pitch_deg`（低头为正）、`pitch_rate_deg_s`、`pitch_mode`、`pitch_forward_brake_scale` 及髋 3/8 的目标角、实测角和力矩。CAN 发送成功不等于电机执行，需对照反馈。旧 CSV 不会被改写。

按需用 `--diagnostic-logs` 开启驾驶、策略和逐帧 CAN 日志，写到 `sport_ctrl/logs/diagnostics/`，不计入健康日志的 20 条。开机脚本会把旧 `sport_ctrl/wheel_run/logs/` 迁到该诊断目录（目标目录已存在时不覆盖）。

驾驶段文件为 `drive_cpp_年月日_时分秒.csv`。

`lean` 为估计 Pitch（低头为正，°），`hip` 为髋补偿（°）。新增 `pitch_rate_deg_s`、`pitch_speed_scale`、`pitch_mode`（0 关闭/暂停、1 有效、2 IMU 失效锁存、3 倾角超限锁存）、`accel_fusion`（本帧是否用加速度校正）和 `wheel_cmd_accel_rad_s2`（两轮同向的指令加速度）。用这些列比较同一段加减速的估计角、补偿和轮速限制。

开机服务用 `--can-log-id 9` 把 9 号电机的 CAN 报文单独写到 `sport_ctrl/logs/diagnostics/can_id9_*.csv`。从开机扫描就开始记录；卸力待机时每秒一次只读 `0x0E` 状态查询，驾驶时使用原有轮询节拍。日志包含原始报文、位置、速度、力矩、故障码和 `unix_ms`。`TX` 表示报文提交给 CAN 驱动，`RX` 才表示收到电机回包；`TX_FAIL` 和 `io_errno` 表示本机发送失败，区别于电机的 `fault`。有 `TX_QSTAT` 但没有对应 `FB_STAT` 时，不能读出电机故障码。

单电机日志由后台线程写入，每 20 万行换一个文件，保留该电机最近 10 个文件。手动运行可用 `--can-log-id 1–12` 指定电机，`--can-log` 则记录所有电机到 `can_mix_*.csv`（每次运行最多 20 万行）；`--no-can-log` 关闭 CAN 报文记录。

终端大约每 0.5 秒打一行。行尾的 CAN 数字是这一拍的耗时，单位是纳秒，不是微秒。
