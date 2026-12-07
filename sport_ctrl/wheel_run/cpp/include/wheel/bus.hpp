#pragma once

#include "wheel/math.hpp"

#include <cstdint>
#include <string>

namespace wheel {

struct Feedback {
    int16_t raw_pos = 0;
    float position = 0;
    float velocity = 0;
    float torque = 0;
    float voltage = 0;
    float temperature = 0;
    uint8_t mode = 0;
    uint8_t fault = 0;
    uint64_t t_pos_ns = 0;
    uint64_t t_rx_ns = 0;
};

struct Frame {
    int id = 0;
    uint8_t data[8]{};
    int dlc = 0;
};

struct DecodeResult {
    bool any = false;
    bool position = false;
};

DecodeResult decode_feedback(Feedback& fb, const uint8_t* data, int dlc, uint64_t now_ns);

// 电机总线：经典 CAN（PCAN-USB），29-bit 扩展帧，int16。
// 协议参考 01-software-driver/common/drivers/motor/ht_can.py 与 motor_can_protocol.md：
//   发送 0x18000|id，MIT 0x58000|id；返回 0x10000|(id<<8)
//   帧 = 模式码 + 查询码 + 参数（小端 int16）
//
// 除了协议，这一版还照 ht_can.py 的做法补了三件事：
//   1. CAN 错误帧解析（bus-off / ACK / 丢仲裁 / 收发器错误）；
//   2. 接收活性看门狗：PCAN-USB 会“TX 正常、RX 卡死”，光 down/up 救不回来；
//   3. 自动恢复：重新枚举 USB 设备 + 重建 can0 + 重开 socket，无需人工插拔。
class Bus {
public:
    explicit Bus(const std::string& iface);
    ~Bus();
    Bus(const Bus&) = delete;
    Bus& operator=(const Bus&) = delete;

    bool ok() const { return fd_ >= 0; }
    const std::string& error() const { return error_; }

    bool send(int id, const uint8_t* data, int len);
    bool send_stop(int id);
    bool send_zero(int id);
    // 默认 query=0x00：位置指令不回包。query=0x0E 会让每条 0x1F 都回状态；全关节 50Hz 会把 PCAN-USB 灌爆。
    bool send_position(int id, int16_t raw_pos, float vel_rad_s, float torque_nm, uint8_t query = 0x00);
    bool send_velocity(int id, float vel_rad_s);
    bool send_status(int id);
    bool send_temp(int id);
    bool send_voltage(int id);
    bool send_ping(int id);
    bool send_periodic_off(int id);
    bool poll(Frame& out, int timeout_ms);
    void drain();

    // 诊断/看门狗接口
    uint64_t tx_frames() const { return tx_frames_; }
    uint64_t rx_frames() const { return rx_frames_; }
    uint64_t rx_errors() const { return rx_errors_; }
    uint64_t recover_count() const { return recover_count_; }
    const char* last_error_text() const { return last_error_; }
    // 距离上一帧有效回帧的毫秒数；从未收到时返回 UINT64_MAX
    uint64_t rx_age_ms(uint64_t now_ns) const;
    // 主动做一次链路恢复（重新枚举 USB + 重建 can0 + 重开 socket）
    bool recover();

private:
    bool open_socket();
    void close_socket();
    void note_rx(uint64_t now_ns);
    // 每帧发送前调用：接收长时间无回帧且一直在发，就自动恢复
    void watchdog(uint64_t now_ns);

    std::string iface_;
    std::string error_;
    int fd_ = -1;

    uint64_t tx_frames_ = 0;
    uint64_t rx_frames_ = 0;
    uint64_t rx_errors_ = 0;
    uint64_t recover_count_ = 0;
    uint64_t last_rx_ns_ = 0;
    uint64_t last_recover_ns_ = 0;
    uint64_t tx_since_rx_ = 0;
    char last_error_[96] = {0};
};

}  // namespace wheel
