#include "wheel/pitch_lqr.hpp"

#include "wheel/math.hpp"

#include <algorithm>
#include <cmath>

namespace wheel {
namespace {

constexpr float kG = 9.80665f;
constexpr float kAccelTolerance = 0.60f;  // m/s²；模长判据不能独自识别水平加速。
constexpr uint64_t kAccelHoldNs = 250000000ull;  // 覆盖轮速发令与追速滞后。
constexpr float kWheelAccelGate = 0.6f;  // rad/s²，左右同向分量。
constexpr float kFullResponsePitchDeg = 3.f;
constexpr float kSoftPitchDeg = 8.f;
constexpr float kStopPitchDeg = 22.f;
constexpr float kPredictS = 0.12f;

float predicted_pitch(const PitchEstimate& tilt) { return tilt.pitch + kPredictS * tilt.rate; }

float pitch_risk(const PitchEstimate& tilt) {
    return std::max(std::fabs(tilt.pitch), std::fabs(predicted_pitch(tilt)));
}

bool finite3(const float v[3]) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

void normalize(float v[3]) {
    const float norm = std::hypot(v[0], v[1], v[2]);
    for (int i = 0; i < 3; ++i) v[i] /= norm;  // 调用方保证向量非零。
}

}  // namespace

PitchEstimate PitchObserver::update(const PitchImu& imu, uint64_t now, float wheel_accel) {
    if (std::fabs(wheel_accel) > kWheelAccelGate) accel_hold_until_ns_ = now + kAccelHoldNs;
    if (!imu.stamp_ns || imu.stamp_ns > now || now - imu.stamp_ns > kPitchFreshNs ||
        !finite3(imu.gyro) || !finite3(imu.grav) || !std::isfinite(imu.accel_m_s2) || imu.accel_m_s2 <= 0.01f) {
        prev_ns_ = 0;
        estimate_ = {};
        return estimate_;
    }
    if (imu.stamp_ns == prev_ns_) return estimate_;  // 身体线程可能多次取到同一份快照。

    const bool gravity_ok = now >= accel_hold_until_ns_ && std::fabs(imu.accel_m_s2 - kG) < kAccelTolerance &&
                            std::hypot(imu.grav[0], imu.grav[1], imu.grav[2]) > 0.9f;
    const auto& w = imu.gyro;
    if (!prev_ns_ || imu.stamp_ns < prev_ns_ || imu.stamp_ns - prev_ns_ > kPitchFreshNs) {
        prev_ns_ = 0;
        estimate_ = {};
        if (!gravity_ok || std::hypot(w[0], w[1], w[2]) > deg2rad(15.f)) return estimate_;
        std::copy_n(imu.grav, 3, gravity_);
        normalize(gravity_);
        estimate_.using_accel = true;
    } else {
        const float dt = static_cast<float>(imu.stamp_ns - prev_ns_) * 1e-9f;
        const auto [x, y, z] = gravity_;
        // 机体系重力变化 d(g)/dt = -ω × g；侧倾时也保持 Pitch 符号一致。
        gravity_[0] += dt * (w[2] * y - w[1] * z);
        gravity_[1] += dt * (w[0] * z - w[2] * x);
        gravity_[2] += dt * (w[1] * x - w[0] * y);
        normalize(gravity_);
        estimate_.using_accel = gravity_ok;
        if (gravity_ok) {
            // 即使轮速已稳定，也只让加速度慢速、限幅地校正漂移。
            const float dot = gravity_[0] * imu.grav[0] + gravity_[1] * imu.grav[1] + gravity_[2] * imu.grav[2];
            const float err = std::acos(std::clamp(dot, -1.f, 1.f));
            const float gain = dt / (0.8f + dt) * (err > deg2rad(3.f) ? deg2rad(3.f) / err : 1.f);
            for (int i = 0; i < 3; ++i) gravity_[i] += gain * (imu.grav[i] - gravity_[i]);
            normalize(gravity_);
        }
    }
    prev_ns_ = imu.stamp_ns;
    const auto [x, y, z] = gravity_;
    const float transverse = std::hypot(y, z);
    estimate_.pitch = std::atan2(x, transverse);
    estimate_.rate = transverse > 1e-4f ? (w[2] * y - w[1] * z) / transverse : 0.f;
    estimate_.valid = true;
    estimate_.upright = z < -0.5f;
    return estimate_;
}

PitchLqr PitchLqr::design(double dt) {
    if (!(dt >= 0.001 && dt <= 0.1)) return {};
    // 名义小角度模型：pitch'' = -4 pitch' - 30 u；u 为两髋镜像位置补偿（rad）。
    // 摄动、摩擦与位置内环都未辨识；参数不是实机测量值。按实际身体周期做 ZOH 离散化。
    constexpr double damping = 4., authority = 30.;
    constexpr double q_angle = 24., q_rate = 1.2, r = 8.;
    const double a = std::exp(-damping * dt), h = -std::expm1(-damping * dt) / damping;
    const double b0 = -authority * (dt - h) / damping, b1 = -authority * h;
    double p00 = q_angle, p01 = 0, p11 = q_rate;
    for (int i = 0; i < 4096; ++i) {
        const double pb0 = p00 * b0 + p01 * b1, pb1 = p01 * b0 + p11 * b1;
        const double s = r + b0 * pb0 + b1 * pb1;
        const double btpa1 = h * pb0 + a * pb1;
        const double n00 = q_angle + p00 - pb0 * pb0 / s;
        const double n01 = h * p00 + a * p01 - pb0 * btpa1 / s;
        const double n11 = q_rate + h * h * p00 + 2. * h * a * p01 + a * a * p11 - btpa1 * btpa1 / s;
        if (std::max({std::fabs(n00 - p00), std::fabs(n01 - p01), std::fabs(n11 - p11)}) < 1e-8) {
            const double k0 = pb0 / s, k1 = btpa1 / s;  // u = -Kx
            const double trace = 1. - b0 * k0 + a - b1 * k1;
            const double det = (1. - b0 * k0) * (a - b1 * k1) - (h - b0 * k1) * (-b1 * k0);
            const bool stable = std::fabs(det) < 1. && 1. + det > std::fabs(trace);
            return {-k0, -k1, stable && k0 < 0. && k1 < 0.};
        }
        p00 = n00;
        p01 = n01;
        p11 = n11;
    }
    return {};
}

float PitchLqr::command(float pitch, float rate, bool flip) const {
    return valid ? static_cast<float>((flip ? -1. : 1.) * (k_angle * pitch + k_rate * rate)) : 0.f;
}

float PitchDriveGuard::update(bool enabled, const PitchEstimate& tilt) {
    if (!enabled) {
        mode = PitchMode::Off;
        return 1.f;
    }
    if (mode == PitchMode::ImuLost || mode == PitchMode::TiltStop) return 0.f;
    if (!tilt.valid) {
        mode = PitchMode::ImuLost;
        return 0.f;
    }
    const float risk = pitch_risk(tilt);
    if (!tilt.upright || risk >= deg2rad(kStopPitchDeg)) {
        mode = PitchMode::TiltStop;
        return 0.f;
    }
    mode = PitchMode::Active;
    return std::clamp((kStopPitchDeg - rad2deg(risk)) / (kStopPitchDeg - kSoftPitchDeg), 0.f, 1.f);
}

float pitch_hip_step(float current, float target, float max_angle, float dt, bool torque_limited) {
    target = std::clamp(target, -max_angle, max_angle);
    // 不继续加深已有的同向补偿，但必须可以回零或向相反方向纠偏。
    if (torque_limited && current * target > 0.f && std::fabs(target) > std::fabs(current)) return current;
    return ramp(current, target, deg2rad(65.f), dt);
}

float pitch_wheel_response_scale(const PitchEstimate& tilt) {
    if (!tilt.valid || !tilt.upright) return 0.f;
    return std::clamp((kSoftPitchDeg - rad2deg(pitch_risk(tilt))) /
                          (kSoftPitchDeg - kFullResponsePitchDeg),
                      0.f, 1.f);
}

PitchWheelProfile pitch_wheel_profile(float drive_accel, float balance_cap, float drive_smooth, float response_scale) {
    const float cap = std::min(drive_accel, balance_cap);
    const float guarded_cap = std::min(cap, kPitchGuardAccel);
    const bool cautious = response_scale < 1.f;
    const bool capped = cap < drive_accel;
    const float guard_smooth = std::min(drive_smooth, kPitchSpeedSmoothS);
    const float smooth = capped ? guard_smooth
                                : cautious ? guard_smooth + (drive_smooth - guard_smooth) * response_scale
                                           : drive_smooth;
    return {cautious ? guarded_cap + (cap - guarded_cap) * response_scale : cap,
            smooth, cautious || capped};
}

float pitch_forward_brake_scale(const PitchEstimate& tilt) {
    // 前进制动时重心继续前移。只降低已有正轮速的减速率，不主动驱轮或改变保护停车。
    if (!tilt.valid || !tilt.upright) return 1.f;
    const float forward_risk = rad2deg(std::max(tilt.pitch, predicted_pitch(tilt)));
    return 1.f - 0.5f * std::clamp((forward_risk - kFullResponsePitchDeg) / 4.f, 0.f, 1.f);
}

float pitch_wheel_accel_limit(float limit, float speed, float target, float forward_brake_scale) {
    return speed > 0.f && target < speed ? limit * forward_brake_scale : limit;
}

bool pitch_can_arm(const PitchEstimate& tilt) {
    return tilt.valid && tilt.upright && std::fabs(tilt.pitch) < deg2rad(kSoftPitchDeg) &&
           std::fabs(tilt.rate) < deg2rad(15.f);
}

const char* pitch_mode_text(PitchMode mode) {
    switch (mode) {
    case PitchMode::Active: return "Pitch LQR";
    case PitchMode::ImuLost: return "IMU 数据不可用，轮速渐停";
    case PitchMode::TiltStop: return "Pitch 超限，轮速渐停";
    default: return "平衡关";
    }
}

}  // namespace wheel
