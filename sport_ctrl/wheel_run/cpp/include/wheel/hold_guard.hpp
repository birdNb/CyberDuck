#pragma once

#include "wheel/math.hpp"

namespace wheel {

constexpr float kHoldDeadbandRad = static_cast<float>(3.0 * kTwoPi / 360.0);
constexpr float kStallEpsRad = static_cast<float>(0.5 * kTwoPi / 360.0);
constexpr uint64_t kStallNs = 900000000ull;
constexpr uint64_t kPositionFreshNs = 300000000ull;

enum class HoldResult { NoPosition, WithinDeadband, Tracking, Stalled };

struct HoldGuard {
    uint64_t stall_since_ns = 0;

    HoldResult update(float target, float position, uint64_t position_ns, uint64_t now_ns) {
        if (position_ns == 0 || position_ns > now_ns || now_ns - position_ns >= kPositionFreshNs) {
            *this = {};
            return HoldResult::NoPosition;
        }

        const float err = target - position;
        if (std::fabs(err) < kHoldDeadbandRad) {
            *this = {};
            return HoldResult::WithinDeadband;
        }

        const int direction = err > 0.f ? 1 : -1;
        if (direction != direction_ || now_ns - last_check_ns_ >= kPositionFreshNs ||
            position_ns < last_position_ns_ || position_ns - last_position_ns_ >= kPositionFreshNs ||
            std::fabs(position - reference_position_) > kStallEpsRad) {
            direction_ = direction;
            reference_position_ = position;
            out_of_band_since_ns_ = now_ns;
            stall_since_ns = 0;
        }
        last_check_ns_ = now_ns;
        last_position_ns_ = position_ns;
        if (now_ns - out_of_band_since_ns_ < kStallNs) return HoldResult::Tracking;

        if (stall_since_ns == 0) stall_since_ns = now_ns;
        return HoldResult::Stalled;
    }

private:
    uint64_t last_check_ns_ = 0;
    uint64_t last_position_ns_ = 0;
    uint64_t out_of_band_since_ns_ = 0;
    float reference_position_ = 0.f;
    int direction_ = 0;
};

}  // namespace wheel
