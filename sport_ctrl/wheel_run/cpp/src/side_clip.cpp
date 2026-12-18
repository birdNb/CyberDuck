#include "wheel/side_clip.hpp"

#include "wheel/lateral.hpp"
#include "wheel/math.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace wheel {
namespace {

// 与 play_twin/twin_sign.yaml 一致：motor = sign * urdf。本片段已在实机按这套符号播过。
constexpr float kTwinSign[13] = {0, 1, 1, -1, 1, -1, 1, -1, 1, 1, -1, 1, 1};
// 轮速沿用横移实机方向：左轮 CAN6 与 URDF 同号，右轮 CAN1 取反。
constexpr float kWheelVelSignLeft = 1.f;
constexpr float kWheelVelSignRight = -1.f;

// LateralFrame.pos 顺序对应的 CAN ID。
constexpr int kLegId[8] = {10, 9, 8, 7, 5, 4, 3, 2};

bool parse_row(const std::string& line, float& t, std::array<float, 16>& urdf) {
    std::stringstream ss(line);
    std::string cell;
    if (!std::getline(ss, cell, ',')) return false;
    try {
        t = std::stof(cell);
    } catch (...) {
        return false;
    }
    for (int id = 1; id <= 15; ++id) {
        if (!std::getline(ss, cell, ',')) return false;
        try {
            urdf[id] = std::stof(cell);
        } catch (...) {
            return false;
        }
        if (!std::isfinite(urdf[id])) return false;
    }
    return std::isfinite(t);
}

}  // namespace

bool SideClip::load(const std::string& path) {
    frames_.clear();
    duration_ = 0.f;
    path_ = path;
    reason_.clear();
    std::ifstream in(path);
    if (!in) {
        reason_ = "打不开片段 " + path;
        return false;
    }
    std::string line;
    if (!std::getline(in, line)) {
        reason_ = "片段是空的";
        return false;
    }
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        float t = 0.f;
        std::array<float, 16> urdf{};
        if (!parse_row(line, t, urdf)) {
            reason_ = "片段行列损坏";
            frames_.clear();
            return false;
        }
        Frame frame;
        frame.t = t;
        frame.ankle_r = urdf[1];
        frame.ankle_l = urdf[6];
        for (int i = 0; i < 8; ++i) {
            const int id = kLegId[i];
            frame.leg[i] = kTwinSign[id] * urdf[id];
        }
        frame.head_pitch = kTwinSign[11] * urdf[11];
        frame.neck = kTwinSign[12] * urdf[12];
        if (!frames_.empty() && t + 1e-4f < frames_.back().t) {
            reason_ = "片段时间轴不是递增的";
            frames_.clear();
            return false;
        }
        frames_.push_back(frame);
    }
    if (frames_.size() < 2) {
        reason_ = "片段帧数不够";
        return false;
    }
    duration_ = frames_.back().t - frames_.front().t;
    if (duration_ < 0.2f) {
        reason_ = "片段太短";
        frames_.clear();
        return false;
    }
    return true;
}

SideClipSample SideClip::first() const { return sample(0.f); }

SideClipSample SideClip::sample(float t_s) const {
    SideClipSample out;
    if (frames_.empty()) return out;
    const float t0 = frames_.front().t;
    const float t = std::clamp(t_s + t0, frames_.front().t, frames_.back().t);
    size_t i = 0;
    while (i + 1 < frames_.size() && frames_[i + 1].t < t) ++i;
    const Frame& a = frames_[i];
    const Frame& b = frames_[std::min(i + 1, frames_.size() - 1)];
    const float span = b.t - a.t;
    const float u = span > 1e-6f ? std::clamp((t - a.t) / span, 0.f, 1.f) : 0.f;
    for (int k = 0; k < 8; ++k) out.leg[k] = a.leg[k] + (b.leg[k] - a.leg[k]) * u;
    out.neck = a.neck + (b.neck - a.neck) * u;
    out.head_pitch = a.head_pitch + (b.head_pitch - a.head_pitch) * u;
    const float dt = span > 1e-4f ? span : 0.02f;
    out.wheel_left = kWheelVelSignLeft * (b.ankle_l - a.ankle_l) / dt;
    out.wheel_right = kWheelVelSignRight * (b.ankle_r - a.ankle_r) / dt;
    out.wheel_left = std::clamp(out.wheel_left, -kLateralWheelMax, kLateralWheelMax);
    out.wheel_right = std::clamp(out.wheel_right, -kLateralWheelMax, kLateralWheelMax);
    return out;
}

int side_clip_self_test(const std::string& path) {
    int failed = 0;
    auto check = [&](bool ok, const char* text) {
        if (!ok) {
            ++failed;
            std::fprintf(stderr, "右移片段自检失败：%s\n", text);
        }
    };
    SideClip clip;
    check(clip.load(path), clip.reason().c_str());
    if (!clip.ready()) return failed ? failed : 1;
    const auto first = clip.first();
    const auto last = clip.sample(clip.duration());
    check(clip.duration() > 3.5f && clip.duration() < 4.5f, "片段时长约 4 秒");
    check(std::fabs(first.leg[7] - (-1.066068f)) < 1e-3f, "2 号起点按孪生符号");
    check(std::fabs(first.leg[6] - (-1.129951f)) < 1e-3f, "3 号起点按孪生符号取反");
    check(std::fabs(first.neck - 1.521229f) < 1e-4f && std::fabs(first.head_pitch - 1.451416f) < 1e-4f,
          "头颈与当前右移片段一致");
    check(std::fabs(last.leg[7] - (-1.571f)) < 1e-3f, "2 号终点");
    const auto mid = clip.sample(0.5f * clip.duration());
    check(std::isfinite(mid.wheel_left) && std::isfinite(mid.wheel_right), "轮速可差分");
    check(std::fabs(pose_angle(0.f, 1.f, 0.f)) < 1e-6f && std::fabs(pose_angle(0.f, 1.f, 1.f) - 1.f) < 1e-6f,
          "起停缓冲端点");
    return failed;
}

}  // namespace wheel
