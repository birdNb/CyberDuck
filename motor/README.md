# motor

HighTorque 关节电机使用经典 CAN：1 Mbps、29 位扩展帧、最多 8 字节。

## 文件

- `cpp/include/motor/ht_bus.hpp`、`ht_protocol.hpp`：C++ 轮行使用的驱动和报文接口，位于 `motor_can` 库。旧版 `motor::Bus` 仍供 `duck_locomotion` 使用，协议不同。
- `ht_can.py`：经典 CAN 的 Python 电机接口，供测试工具和 Python 控制程序使用。
- `setup_can0.sh`：拉起 `can0`（1 Mbps）。
- `tools/`：扫描、探测、零点、测试和嘴部演示脚本。

## 轮行报文

- 下行仲裁 ID：`0x18000 | id`；上行：`0x10000 | (id << 8)`。
- 关节位置：`1F 00` + 位置、速度限制、力矩上限（小端 `int16`），8 字节。
- 左右轮速度：`1C 00` + 速度（小端 `int16`），4 字节。
- 位置和轮速命令不带回包。状态 `00 0E` 和母线电压 `00 0F` 单独查询；卸力使用 `01 00`。

## 常用命令

命令在 `motor/` 执行。手动访问 `can0` 前先退出轮行控制，避免并行发帧。

```bash
sudo ./setup_can0.sh
python3 tools/scan_motors.py
python3 tools/test_motor.py --scan
python3 tools/mouth_quack.py
```

`tools/` 内脚本会自动把本目录加入 `sys.path`，可在任意目录执行。
