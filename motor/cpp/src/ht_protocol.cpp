#include "motor/ht_protocol.hpp"

namespace motor::ht {
namespace {

int16_t read_i16(const uint8_t* p) {
    const int value = p[0] | (p[1] << 8);
    return static_cast<int16_t>(value < 0x8000 ? value : value - 0x10000);
}

void write_i16(uint8_t* p, int16_t value) {
    const auto bits = static_cast<uint16_t>(value);
    p[0] = static_cast<uint8_t>(bits);
    p[1] = static_cast<uint8_t>(bits >> 8);
}

}  // namespace

Payload position_command(int16_t raw_pos, double vel_rad_s, double torque_nm) {
    if (!std::isfinite(vel_rad_s) || !std::isfinite(torque_nm)) return {};
    Payload p{{0x1F, 0x00}, 8};
    write_i16(p.data + 2, raw_pos);
    write_i16(p.data + 4, vel_to_int(vel_rad_s));
    write_i16(p.data + 6, tqe_to_int(torque_nm));
    return p;
}

Payload velocity_command(double vel_rad_s) {
    if (!std::isfinite(vel_rad_s)) return {};
    Payload p{{0x1C, 0x00}, 4};
    write_i16(p.data + 2, vel_to_int(vel_rad_s));
    return p;
}

DecodeResult decode_feedback(Feedback& fb, const uint8_t* data, int dlc, uint64_t now_ns) {
    if (!data || dlc < 1 || dlc > kMaxPayload) return {};
    switch (data[0]) {
        case 0x0E:
            if (dlc != 8) return {};
            fb.fault = data[1];
            fb.raw_pos = read_i16(data + 2);
            fb.position = static_cast<float>(pos_from_int(fb.raw_pos));
            fb.velocity = static_cast<float>(vel_from_int(read_i16(data + 4)));
            fb.torque = static_cast<float>(tqe_from_int(read_i16(data + 6)));
            fb.t_pos_ns = fb.t_rx_ns = now_ns;
            return {true, true};
        case 0x0F:
            if (dlc < 3) return {};
            fb.voltage = static_cast<float>(read_i16(data + 1)) * 0.1f;
            fb.t_voltage_ns = now_ns;
            break;
        case 0x0D: {
            if (dlc < 5) return {};
            fb.mode = data[1];
            fb.fault = data[2];
            float voltage = static_cast<float>(read_i16(data + 3)) * 0.1f;
            if (voltage > 5.f) {
                fb.voltage = voltage;
                fb.t_voltage_ns = now_ns;
            }
            break;
        }
        case 0x03:
        case 0x04:
        case 0x05:
        case 0x07:
            break;
        default:
            return {};
    }
    fb.t_rx_ns = now_ns;
    return {true, false};
}

}  // namespace motor::ht
