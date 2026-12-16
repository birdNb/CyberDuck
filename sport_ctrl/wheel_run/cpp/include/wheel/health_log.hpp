#pragma once

#include "wheel/lateral.hpp"

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace wheel {

struct TimedValue {
    float value = 0.f;
    uint64_t stamp_ns = 0;
};

struct LateralLogSample {
    uint64_t stamp_ns = 0;
    const char* mode = "";
    LateralSense sense;
    float accel = 0.f, command_y = 0.f, authority = 0.f;
    std::optional<LateralAction> requested, applied;  // 训练坐标；实际发送轮速另有列。
    std::optional<std::array<float, 8>> target_rad, sent_rad;  // 电机坐标：策略目标、实际下发。
};

struct MotionLogSample {
    uint64_t now_ns = 0;
    const char* phase = "";
    std::optional<float> voltage;
    std::array<TimedValue, 15> joint_pos{};  // 逻辑 ID 1–15，实测角，rad。
    std::array<TimedValue, 2> wheel_sent{};  // 左、右；前进为正，rad/s。
    LateralLogSample lateral;
    std::array<std::optional<float>, 2> wheel_fb{}, hip_target{}, hip_torque{};  // 髋：3、8。
    float fwd = 0.f, turn = 0.f, cmd_l = 0.f, cmd_r = 0.f, cmd_accel = 0.f;
    std::optional<float> pitch_deg, pitch_rate_deg_s, hip_deg, speed_scale, forward_brake_scale;
    unsigned pitch_mode = 0, tx_fail = 0;
    bool balance = false, accel_fusion = false, hip_frozen = false;
};

// 采集与落盘在普通优先级线程中进行，不占用 CAN 的实时节拍。
class HealthLog {
public:
    using MotionReader = std::function<MotionLogSample()>;

    HealthLog(const std::string& directory, std::chrono::system_clock::time_point started, MotionReader motion);
    ~HealthLog();
    HealthLog(const HealthLog&) = delete;
    HealthLog& operator=(const HealthLog&) = delete;

    void set_active(bool active);

private:
    void run(const std::string& path, const MotionReader& motion);
    std::mutex mutex_;
    std::condition_variable wake_;
    bool active_ = false;
    bool stop_ = false;
    std::thread thread_;
};

int health_log_self_test();

}  // namespace wheel
