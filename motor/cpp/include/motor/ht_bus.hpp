#pragma once

#include "motor/ht_protocol.hpp"

#include <string>

namespace motor::ht {

struct Frame : Payload {
    int id = 0;
};

struct Trace {
    void (*tx)(int id, const uint8_t* data, int dlc) = nullptr;
    void (*rx)(int id, uint32_t arb, const uint8_t* data, int dlc) = nullptr;
    void (*tx_error)(int id, const uint8_t* data, int dlc, int error) = nullptr;
};

// SocketCAN transport for the HighTorque int16 protocol on classical CAN.
// The caller owns the send schedule. Use one thread per bus.
class Bus {
public:
    Bus(const std::string& iface, Trace trace = {}, const std::string& setup_script = {});
    ~Bus();
    Bus(const Bus&) = delete;
    Bus& operator=(const Bus&) = delete;

    bool ok() const { return fd_ >= 0; }
    const std::string& error() const { return error_; }
    bool send_stop(int id);
    bool send_position(int id, int16_t raw_pos, float vel_rad_s, float torque_nm);
    bool send_velocity(int id, float vel_rad_s);
    bool send_status(int id);
    bool send_voltage(int id);
    bool poll(Frame& out, int timeout_ms);
    void drain();

private:
    bool open_socket();
    void close_socket();
    bool send(int id, const Payload& payload);
    void watchdog(uint64_t now_ns);

    std::string iface_;
    Trace trace_;
    std::string setup_script_;
    std::string pcan_device_;
    std::string error_;
    int fd_ = -1;
};

}  // namespace motor::ht
