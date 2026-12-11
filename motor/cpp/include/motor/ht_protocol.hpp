#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace motor::ht {

constexpr double kTwoPi = 6.283185307179586;
constexpr uint32_t kCommandTitle = 0x18000u;
constexpr uint32_t kReplyTitle = 0x10000u;
constexpr uint32_t kReplyMotorMask = 0x7F00u;
constexpr int kMaxPayload = 8;

constexpr bool valid_motor_id(int id) { return id >= 1 && id <= 127; }
constexpr uint32_t command_arbitration_id(int id) {
    return valid_motor_id(id) ? kCommandTitle | static_cast<uint32_t>(id) : 0;
}
constexpr int reply_motor_id(uint32_t arb) {
    return (arb & ~kReplyMotorMask) == kReplyTitle ? static_cast<int>((arb >> 8) & 0x7F) : 0;
}

inline int16_t clip_i16(double value) {
    if (std::isnan(value)) return 0;
    return static_cast<int16_t>(std::clamp(value, -32700.0, 32700.0));
}
inline int16_t pos_to_int(double rad) { return clip_i16(rad / kTwoPi * 10000.0); }
inline int16_t vel_to_int(double rad_s) { return clip_i16(rad_s / kTwoPi * 4000.0); }
inline int16_t tqe_to_int(double nm) { return clip_i16(nm * 100.0); }
inline double pos_from_int(int16_t raw) { return raw * kTwoPi / 10000.0; }
inline double vel_from_int(int16_t raw) { return raw * kTwoPi / 4000.0; }
inline double tqe_from_int(int16_t raw) { return raw / 100.0; }

struct Payload {
    uint8_t data[kMaxPayload]{};
    int dlc = 0;
};

// 运动指令不触发回包；反馈按独立的查询预算调度。
Payload position_command(int16_t raw_pos, double vel_rad_s, double torque_nm);
Payload velocity_command(double vel_rad_s);
constexpr Payload stop_command() { return {{0x01, 0x00}, 2}; }
constexpr Payload status_query() { return {{0x00, 0x0E}, 2}; }
constexpr Payload voltage_query() { return {{0x00, 0x0F}, 2}; }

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
    uint64_t t_voltage_ns = 0;
};

struct DecodeResult {
    bool any = false;
    bool position = false;
};

DecodeResult decode_feedback(Feedback& fb, const uint8_t* data, int dlc, uint64_t now_ns);

}  // namespace motor::ht
