#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace wheel {

constexpr float kLateralCenter = 0.12f;
constexpr float kLateralStart = 0.35f;
constexpr float kLateralHold = 0.20f;  // 退出阈值低于触发阈值，避免手柄波动反复切换。
constexpr float kLateralSpeed = 0.30f;  // 横向指令在训练范围内。
constexpr float kLateralAccel = 0.05f;  // 与训练时的横向指令斜坡一致。
constexpr float kLateralWheelScale = 10.f;
constexpr float kLateralWheelMax = 20.f;
constexpr float kLateralEffort = 2.f;
constexpr float kLateralLegSpeed = 8.f;
constexpr uint64_t kLateralBlendNs = 1000000000;
constexpr uint64_t kLateralAccelTripNs = 120000000;
constexpr uint64_t kLateralFrameNs = 20000000;
constexpr uint64_t kLateralDeadlineNs = 75000000;

// 训练顺序，不使用普通轮行的符号/可交换轮号。
constexpr std::array<int, 14> kLateralId{5, 4, 3, 2, 10, 9, 8, 7, 12, 11, 13, 14, 1, 6};
constexpr std::array<float, 14> kLateralSign{1, -1, -1, 1, -1, 1, 1, -1, 1, 1, 1, 1, -1, 1};
constexpr std::array<float, 8> kLateralHome{0, 0, .49f, -.444f, 0, 0, .49f, -.444f};
constexpr std::array<float, 8> kLateralScale{.1f, .1f, .2f, .2f, .1f, .1f, .2f, .2f};
constexpr std::array<float, 8> kLateralJointLimit{.436f, .384f, 1.571f, 1.571f, .436f, .384f, 1.571f, 1.571f};

constexpr float lateral_leg_observation(int i, float measured) {
    return measured * kLateralSign[i] - kLateralHome[i];
}

constexpr float lateral_leg_target(int i, float action) {
    const float limit = kLateralJointLimit[i];
    const float target = kLateralHome[i] + kLateralScale[i] * std::clamp(action, -1.f, 1.f);
    return std::clamp(target, -limit, limit) * kLateralSign[i];
}

// 仅用于记录策略原本请求的轮速；横移 CAN 路径不接收该值。
constexpr float lateral_wheel_request(int i, float action) {
    return std::clamp(kLateralWheelScale * action, -kLateralWheelMax, kLateralWheelMax) * kLateralSign[i + 12];
}

inline bool lateral_tilt_allowed(float gz, float gxy, bool running) {
    // 仿真 bad_orientation：机体重力方向夹角不超过 60°。进出步态仍要求站稳。
    return std::isfinite(gz) && std::isfinite(gxy) && (running ? gz <= -.5f : gz < -.85f && gxy < .35f);
}

inline int lateral_direction(float axis) {
    return axis <= -kLateralStart ? 1 : (axis >= kLateralStart ? -1 : 0);  // 手柄左为负，机体 +Y 为左。
}

inline bool lateral_rt(bool digital, bool seen, float axis, bool previous) {
    // 扳机原始范围 [-1,1]，约 35% 按下、20% 松开。未见轴事件前不认模拟量。
    return digital || (seen && std::isfinite(axis) && axis >= (previous ? -.60f : -.30f));
}

inline float manual_height_axis(float axis, bool side_mode) { return side_mode ? 0.f : axis; }

inline bool lateral_packet_valid(uint64_t stamp, uint64_t now, uint32_t edge, uint32_t current_edge, bool stopping) {
    return !stopping && stamp != 0 && now >= stamp && now - stamp <= kLateralDeadlineNs && edge == current_edge;
}

inline bool lateral_stick_held(int direction, float axis, bool side_mode, bool pad_ok) {
    return pad_ok && side_mode && direction != 0 && -direction * axis >= kLateralHold;
}

inline bool lateral_policy_allowed(bool valid, bool held, bool hold_lost, bool tx_failed) {
    return valid && held && !hold_lost && !tx_failed;
}

class LateralGate {
public:
    int step(uint64_t now, float axis, bool eligible, bool side_mode);
    void reset() { *this = {}; }

private:
    bool centered_ = false;
    int direction_ = 0;
    uint64_t since_ = 0;
};

struct LateralSense {
    std::array<float, 3> gyro{}, gravity{};
    std::array<float, 12> relative_pos{};  // 腿以训练 HOME 为零位；头颈以当前外壳保持位近似。
    std::array<float, 14> joint_vel{};
};

using LateralObs = std::array<float, 225>;
using LateralAction = std::array<float, 10>;

struct LateralMotion {
    void reset(const std::array<float, 8>& measured);
    LateralAction step(const LateralAction& requested, uint64_t elapsed_ns);

    std::array<float, 8> leg{}, start{};
    float authority = 0.f;
};

inline bool lateral_accel_quiet(float magnitude) { return magnitude > 6.f && magnitude < 14.f; }

enum class LateralAccelEvent { Ok, Sustained, Impact };
struct LateralAccelGuard {
    LateralAccelEvent step(float magnitude, uint64_t now);
    uint64_t transient_since = 0;
};

class LateralActor {
public:
    bool load(const std::string& path);
    bool ready() const { return !weights_.empty(); }
    bool infer(const LateralObs& obs, LateralAction& action) const;
    void reset() { count_ = 0; previous_ = {}; }
    LateralObs observe(const LateralSense& sense, float command_y);
    bool step(const LateralSense& sense, float command_y, LateralAction& action);
    void remember_applied(const LateralAction& action) { previous_ = action; }

private:
    std::vector<float> weights_;
    std::array<std::array<float, 45>, 5> history_{};
    LateralAction previous_{};
    unsigned count_ = 0;
};

int lateral_self_test(const std::string& path);

}  // namespace wheel
