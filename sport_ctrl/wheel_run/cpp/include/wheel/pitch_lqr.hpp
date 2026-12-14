#pragma once

#include <cstdint>

namespace wheel {

constexpr uint64_t kPitchFreshNs = 60000000ull;
constexpr float kPitchSpeedSmoothS = 0.02f;
constexpr float kPitchGuardAccel = 8.f;
constexpr uint64_t wheel_cmd_period_ns(bool balanced) { return balanced ? 50000000ull : 100000000ull; }

struct PitchImu {
    float gyro[3]{};
    float grav[3]{0, 0, -1};
    float accel_m_s2 = 0;
    uint64_t stamp_ns = 0;  // 上一帧成功读取的时间；单次失败不会改动这帧。
    bool ok = false;       // 本次读取是否成功，保留给动作策略。
};

struct PitchEstimate {
    float pitch = 0;       // rad，低头为正
    float rate = 0;        // rad/s
    bool valid = false;
    bool using_accel = false;
    bool upright = false;
};

class PitchObserver {
public:
    PitchEstimate update(const PitchImu& imu, uint64_t now, float wheel_accel);

private:
    uint64_t prev_ns_ = 0;
    uint64_t accel_hold_until_ns_ = 0;
    float gravity_[3]{0, 0, -1};
    PitchEstimate estimate_{};
};

struct PitchLqr {
    double k_angle = 0;
    double k_rate = 0;
    bool valid = false;

    static PitchLqr design(double dt);
    float command(float pitch, float rate, bool flip) const;
};

enum class PitchMode : uint8_t { Off, Active, ImuLost, TiltStop };

struct PitchDriveGuard {
    PitchMode mode = PitchMode::Off;
    float update(bool enabled, const PitchEstimate& tilt);
};

struct PitchWheelProfile {
    float accel = 0.f;
    float smooth = 0.f;
    bool limit_output = false;
};

float pitch_hip_step(float current, float target, float max_angle, float dt, bool torque_limited);
float pitch_wheel_response_scale(const PitchEstimate& tilt);
PitchWheelProfile pitch_wheel_profile(float drive_accel, float balance_cap, float drive_smooth, float response_scale);
float pitch_forward_brake_scale(const PitchEstimate& tilt);
float pitch_wheel_accel_limit(float limit, float speed, float target, float forward_brake_scale);
bool pitch_can_arm(const PitchEstimate& tilt);
const char* pitch_mode_text(PitchMode mode);
int pitch_self_test();

}  // namespace wheel
