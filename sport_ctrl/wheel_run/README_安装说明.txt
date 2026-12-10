板端轮行服务安装

在仓库根目录执行：

cmake -S . -B build-wheel
cmake --build build-wheel --target wheel_drive
sudo ./sport_ctrl/wheel_run/install-autostart.sh

已有轮行服务时，安装后用 sudo systemctl restart wheel-drive.service 应用配置；
若有手动运行的轮行程序，先退出它，避免两个进程同时控制 can0。

服务从本目录的 wheel-drive-boot.sh 启动，音频安装脚本位于仓库根目录 speaker/。
IMU 接 IIC0：GPIO44（SDA / PIN_3）、GPIO45（SCL / PIN_5）。
启动后默认卸力。用以下命令确认服务路径和 IMU 探测结果：

systemctl show wheel-drive.service -p ExecStart -p Environment
sudo journalctl -u wheel-drive.service -b --no-pager -g IMU
