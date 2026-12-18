#pragma once

#include <optional>
#include <string>

namespace wheel {

struct Args {
    std::string config = "/home/aidlux/cyberDuck/sport_ctrl/pose_contrl/pose_config.yaml";
    std::string iface = "can0";
    std::string pose = "drive";
    std::string lateral_model;
    std::string lateral_right_clip;
    float vmax = 20.f;
    float turn = 12.f;
    float spin = 8.f;
    float accel = 40.f;
    float smooth = 0.04f;
    float torque = 2.f;
    float hip_torque = 2.f;
    float wheel_torque = 3.f;
    float height_rate = 0.15f;
    std::optional<float> balance_accel;  // 未指定时，直立稳定区沿用普通轮行的 accel。
    float balance_max = 12.f;
    bool balance_flip = false;
    bool no_balance = false;
    bool no_wait_y = false;
    bool swap_wheels = false;
    bool diagnostic_logs = false;
    bool can_log = false;
    int can_log_id = 0;
    int wheel_hz = 100;
    int body_hz = 100;
};

int run(const Args& args);
int self_test(const std::string& config_path, const std::string& lateral_model);

}  // namespace wheel
