#pragma once

#include <array>
#include <string>
#include <vector>

namespace wheel {

// 右移示教片段：CSV 为孪生 URDF 弧度，采样后转成轮行电机坐标。
constexpr float kSideClipBlendInS = 1.0f;
constexpr float kSideClipBlendOutS = 1.2f;
constexpr float kSideClipWheelFadeS = 0.45f;
constexpr float kSideClipLegSpeed = 2.5f;
constexpr const char* kSideClipDefaultPath =
    "/home/aidlux/cyberDuck/sport_ctrl/pose_contrl/play_twin/csv_file/vy_n004_joints.csv";

struct SideClipSample {
    std::array<float, 8> leg{};  // 与 LateralFrame.pos 同序：10,9,8,7,5,4,3,2
    float neck = 0.f;
    float head_pitch = 0.f;
    float wheel_left = 0.f;   // CAN 6 电机 rad/s
    float wheel_right = 0.f;  // CAN 1 电机 rad/s
};

class SideClip {
public:
    bool load(const std::string& path);
    bool ready() const { return frames_.size() >= 2; }
    float duration() const { return duration_; }
    const std::string& path() const { return path_; }
    const std::string& reason() const { return reason_; }
    SideClipSample first() const;
    SideClipSample sample(float t_s) const;

private:
    struct Frame {
        float t = 0.f;
        std::array<float, 8> leg{};
        float neck = 0.f;
        float head_pitch = 0.f;
        float ankle_r = 0.f;  // URDF，用来差分轮速
        float ankle_l = 0.f;
    };

    std::string path_;
    std::string reason_;
    std::vector<Frame> frames_;
    float duration_ = 0.f;
};

int side_clip_self_test(const std::string& path);

}  // namespace wheel
