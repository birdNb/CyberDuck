#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace wheel {

constexpr float kLateralCenter = 0.12f;
constexpr float kLateralStart = 0.35f;
constexpr float kLateralHold = 0.20f;  // 退出阈值低于触发阈值，避免手柄波动反复切换。
constexpr float kLateralSpeed = 0.15f;  // 训练范围 ±0.30 m/s，首次实机部署减半。
constexpr uint64_t kLateralFrameNs = 20000000;
constexpr uint64_t kLateralDeadlineNs = 75000000;

// 训练顺序，不使用普通轮行的符号/可交换轮号。
constexpr std::array<int, 14> kLateralId{5, 4, 3, 2, 10, 9, 8, 7, 12, 11, 13, 14, 1, 6};
constexpr std::array<float, 14> kLateralSign{1, -1, -1, 1, -1, 1, 1, -1, 1, 1, 1, 1, -1, 1};
constexpr std::array<float, 12> kLateralHome{0, 0, .49f, -.444f, 0, 0, .49f, -.444f, -.36f, .405f, 0, .011f};
constexpr std::array<float, 8> kLateralScale{.1f, .1f, .2f, .2f, .1f, .1f, .2f, .2f};
constexpr float lateral_home_motor(int i) { return kLateralHome[i] * kLateralSign[i]; }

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
    std::array<float, 12> relative_pos{};  // 仿真关节角减 HOME，含保持的头部。
    std::array<float, 14> joint_vel{};
};

using LateralObs = std::array<float, 225>;
using LateralAction = std::array<float, 10>;

class LateralActor {
public:
    bool load(const std::string& path);
    bool ready() const { return !weights_.empty(); }
    bool infer(const LateralObs& obs, LateralAction& action) const;
    void reset() { count_ = 0; previous_ = {}; }
    LateralObs observe(const LateralSense& sense, float command_y);
    bool step(const LateralSense& sense, float command_y, LateralAction& action);

private:
    std::vector<float> weights_;
    std::array<std::array<float, 45>, 5> history_{};
    LateralAction previous_{};
    unsigned count_ = 0;
};

int lateral_self_test(const std::string& path);

}  // namespace wheel
