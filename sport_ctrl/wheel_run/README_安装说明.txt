板端自启动修复（离线拷贝）

【拷到板子上的位置】
把本目录里的文件覆盖到仓库对应路径：

1) deploy/*  →  .../01-software-driver/common/control/cyberduck-v2/deploy/
   - wheel-drive.service
   - wheel-drive-boot.sh
   - install-autostart.sh

2) speaker/* →  .../01-software-driver/common/apps/speaker/
   - audio-boot.service
   - audio-boot.sh
   - install-audio-boot.sh

【在板子上执行】
cd .../01-software-driver/common/control/cyberduck-v2/deploy
chmod +x install-autostart.sh wheel-drive-boot.sh
chmod +x ../../../apps/speaker/install-audio-boot.sh ../../../apps/speaker/audio-boot.sh
sudo ./install-autostart.sh
sudo systemctl status wheel-drive --no-pager
journalctl -u wheel-drive -b --no-pager | tail -n 80

【说明】
- 旧 unit 写死了 /home/aidlux/cyberDuck/control/wheel_run/... 开机找不到脚本
- 新安装脚本会按当前真实路径写入 /etc/systemd/system/wheel-drive.service
