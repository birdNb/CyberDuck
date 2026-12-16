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
constexpr float kLateralSpeed = 0.08f;  // 侧移契约的横向指令范围。
constexpr float kLateralAccel = 0.08f;
constexpr float kLateralPosScale = 0.5f;
constexpr float kLateralWheelScale = 20.f;
constexpr float kLateralWheelMax = 10.f;  // 先用契约建议值的一半试侧移。
constexpr float kLateralWheelAccel = 80.f;
constexpr float kLateralEffort = 4.f;       // 8 个腿关节。0x1F 不发 Kp，力矩上限是能加的刚度。
constexpr float kLateralHeadEffort = 2.f;
constexpr float kLateralLegSpeed = 8.f;
constexpr float kLateralApproachSpeed = 0.8f;
constexpr uint64_t kLateralBlendNs = 200000000;
constexpr uint64_t kLateralAccelTripNs = 120000000;
constexpr uint64_t kLateralFrameNs = 20000000;
constexpr uint64_t kLateralDeadlineNs = 75000000;
constexpr float kLateralTiltCos = 0.8660254f;  // cos(30°)，契约要求超过 30° 停止。

// 实体顺序：左腿 4、左轮、头颈 4、右腿 4、右轮。仿真角 = 符号 × 电机角。
constexpr std::array<int, 14> kLateralId{10, 9, 8, 7, 6, 12, 11, 13, 14, 5, 4, 3, 2, 1};
// 12 号脖子的实机方向与侧移训练表相反，和起身策略一样取 -1。11 号头俯仰保持 +1。
constexpr std::array<float, 14> kLateralSign{-1, 1, 1, -1, 1, -1, 1, 1, 1, 1, -1, -1, 1, -1};
constexpr std::array<float, 14> kLateralHome{
    0, 0, 1.134464f, -1.151917f, 0, -1.521229f, 1.451416f, 0, 0, 0, 0, 1.134464f, -1.151917f, 0};
constexpr std::array<int, 12> kLateralPosEntity{0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12};
constexpr std::array<int, 8> kLateralLegEntity{0, 1, 2, 3, 9, 10, 11, 12};
constexpr std::array<int, 10> kLateralActionId{10, 9, 8, 7, 5, 4, 3, 2, 6, 1};
constexpr std::array<float, 8> kLateralLegLimit{.436f, .384f, 1.571f, 1.571f, .436f, .384f, 1.571f, 1.571f};
constexpr int kLateralLeftWheel = 4;
constexpr int kLateralRightWheel = 13;
constexpr int kLateralNeck = 5;
constexpr int kLateralHeadPitch = 6;

constexpr float lateral_leg_target(int action, float raw) {
    const int entity = kLateralLegEntity[action];
    const float limit = kLateralLegLimit[action];
    const float sim = std::clamp(kLateralHome[entity] + kLateralPosScale * raw, -limit, limit);
    return sim * kLateralSign[entity];
}

constexpr float lateral_wheel_motor(int wheel, float raw) {
    const int entity = wheel == 0 ? kLateralLeftWheel : kLateralRightWheel;
    const float sim = std::clamp(kLateralWheelScale * raw, -kLateralWheelMax, kLateralWheelMax);
    return sim * kLateralSign[entity];
}

constexpr float lateral_wheel_action(int wheel, float motor_vel) {
    const int entity = wheel == 0 ? kLateralLeftWheel : kLateralRightWheel;
    return motor_vel * kLateralSign[entity] / kLateralWheelScale;
}

constexpr float lateral_fixed_motor(int entity) { return kLateralHome[entity] * kLateralSign[entity]; }

inline bool lateral_tilt_allowed(float gz, float gxy, bool running) {
    // 运行中按契约 30°；进出步态仍要求更直立。
    return std::isfinite(gz) && std::isfinite(gxy) &&
           (running ? gz <= -kLateralTiltCos && gxy <= .5f : gz < -.85f && gxy < .35f);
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
    std::array<float, 12> relative_pos{};  // 位置观测顺序，值为仿真角减 HOME。
    std::array<float, 14> joint_vel{};     // 实体顺序的仿真角速度。
};

using LateralObs = std::array<float, 59>;
using LateralAction = std::array<float, 10>;

struct LateralMotion {
    void reset(const std::array<float, 8>& measured);
    void step(const LateralAction& requested, uint64_t elapsed_ns);

    std::array<float, 8> leg{}, start{};
    std::array<float, 2> wheel{};  // 电机坐标：CAN 6 左、CAN 1 右。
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
    void reset() { phase_ = 0.f; previous_ = {}; }
    LateralObs observe(const LateralSense& sense, float command_y) const;
    bool step(const LateralSense& sense, float command_y, LateralAction& action);
    void remember_wheels(float left_motor, float right_motor) {
        previous_[8] = lateral_wheel_action(0, left_motor);
        previous_[9] = lateral_wheel_action(1, right_motor);
    }

private:
    std::vector<float> weights_;
    LateralAction previous_{};
    float phase_ = 0.f;
};

int lateral_self_test(const std::string& path);

}  // namespace wheel
