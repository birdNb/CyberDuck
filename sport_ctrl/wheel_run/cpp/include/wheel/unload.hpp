#pragma once

#include "wheel/math.hpp"

namespace wheel {

constexpr uint32_t kUnloadWheelMask = (1u << 1) | (1u << 6);
constexpr uint32_t kUnloadRollMask = (1u << 4) | (1u << 9);
constexpr uint64_t kUnloadFreshNs = 300000000ull;

enum class BAction { None, GoToUnload, StopNow };

constexpr BAction unload_b_action(uint32_t previous, uint32_t current, bool can_start_unload) {
    const uint32_t presses = current - previous;  // 允许无符号计数器回绕
    if (!presses) return BAction::None;
    return presses == 1 && can_start_unload ? BAction::GoToUnload : BAction::StopNow;
}

constexpr uint32_t unload_body_mask(uint32_t mask) { return mask & ~kUnloadWheelMask; }

inline bool unload_feedback_fresh(const motor::ht::Feedback& fb, uint64_t now, uint64_t after) {
    return fb.t_pos_ns != 0 && fb.t_pos_ns >= after && fb.t_pos_ns <= now &&
           now - fb.t_pos_ns <= kUnloadFreshNs && std::isfinite(fb.position) && std::isfinite(fb.velocity);
}

inline bool unload_joint_arrived(const motor::ht::Feedback& fb, int id, float target_deg,
                                 uint64_t now, uint64_t after) {
    const float tolerance_deg = id == 7 ? 5.f : 3.f;  // 与旧卸力流程一样，给左膝保留机械余量
    return unload_feedback_fresh(fb, now, after) && std::fabs(fb.velocity) < 0.3f &&
           std::fabs(fb.position - deg2rad(target_deg)) <= deg2rad(tolerance_deg);
}

}  // namespace wheel
