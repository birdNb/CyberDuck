#include "wheel/lateral.hpp"

#include "wheel/math.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace wheel {
namespace {

constexpr int kDims[] = {59, 512, 256, 128, 10};
constexpr size_t kWeights = 59 * 2 + 512 * 59 + 512 + 256 * 512 + 256 + 128 * 256 + 128 + 10 * 128 + 10;

bool finite(float x) { return std::isfinite(x); }

}  // namespace

void LateralMotion::reset(const std::array<float, 8>& measured) {
    start = leg = measured;
    wheel = {};
    authority = 0.f;
}

void LateralMotion::step(const LateralAction& requested, uint64_t elapsed_ns) {
    constexpr float dt = static_cast<float>(kLateralFrameNs) * 1e-9f;
    authority = smootherstep(static_cast<float>(elapsed_ns) / static_cast<float>(kLateralBlendNs));
    for (int i = 0; i < 8; ++i) {
        const float target = pose_angle(start[i], lateral_leg_target(i, requested[i]), authority);
        leg[i] = ramp(leg[i], target, kLateralLegSpeed, dt);
    }
    for (int i = 0; i < 2; ++i) {
        const float target = authority * lateral_wheel_motor(i, requested[8 + i]);
        const bool reversing = wheel[i] * target < 0.f;
        wheel[i] = ramp(wheel[i], reversing ? 0.f : target, kLateralWheelAccel, dt);
    }
}

LateralAccelEvent LateralAccelGuard::step(float magnitude, uint64_t now) {
    // IMU 有效性另行检查；极端冲击/近失重仍立即终止，普通越界需要持续。
    if (!finite(magnitude) || magnitude <= 3.f || magnitude >= 23.f) return LateralAccelEvent::Impact;
    if (lateral_accel_quiet(magnitude)) {
        transient_since = 0;
        return LateralAccelEvent::Ok;
    }
    if (!transient_since || now < transient_since) transient_since = now;
    return now - transient_since >= kLateralAccelTripNs ? LateralAccelEvent::Sustained : LateralAccelEvent::Ok;
}

int LateralGate::step(uint64_t now, float axis, bool eligible, bool side_mode) {
    if (!eligible || !finite(axis)) {
        reset();
        return 0;
    }
    if (std::fabs(axis) <= kLateralCenter) {
        centered_ = true;
        direction_ = 0;
        return 0;
    }
    if (!side_mode) {
        reset();  // 非横移模式下歪着摇杆，不能靠单按 RT 启动。
        return 0;
    }
    const int dir = lateral_direction(axis);
    if (!centered_ || !dir) {
        direction_ = 0;
        return 0;
    }
    if (dir != direction_) {
        direction_ = dir;
        since_ = now;
    }
    if (now - since_ < 160000000) return 0;
    reset();
    return dir;
}

bool LateralActor::load(const std::string& path) {
    weights_.clear();
    reset();
    std::ifstream in(path, std::ios::binary);
    char magic[4]{};
    if (!in.read(magic, sizeof(magic)) || std::string(magic, sizeof(magic)) != "STS1") return false;
    std::vector<float> data(kWeights);
    if (!in.read(reinterpret_cast<char*>(data.data()), data.size() * sizeof(float)) ||
        in.peek() != std::char_traits<char>::eof() || !std::all_of(data.begin(), data.end(), finite) ||
        std::any_of(data.begin() + 59, data.begin() + 118, [](float denom) { return denom <= 0.f; }))
        return false;
    weights_.swap(data);
    return true;
}

bool LateralActor::infer(const LateralObs& obs, LateralAction& action) const {
    if (!ready() || !std::all_of(obs.begin(), obs.end(), finite)) return false;
    std::array<float, 512> first, second;
    const float* p = weights_.data();
    for (int i = 0; i < 59; ++i) first[i] = (obs[i] - p[i]) / p[59 + i];
    p += 118;
    float* src = first.data();
    float* dst = second.data();
    for (int layer = 0; layer < 4; ++layer) {
        const int ni = kDims[layer], no = kDims[layer + 1];
        const float* bias = p + ni * no;
        for (int i = 0; i < no; ++i) {
            const float* row = p + i * ni;
            float sum = bias[i];
            for (int j = 0; j < ni; ++j) sum += row[j] * src[j];
            if (!finite(sum)) return false;
            dst[i] = layer != 3 && sum < 0.f ? std::expm1(sum) : sum;
        }
        p = bias + no;
        std::swap(src, dst);
    }
    std::copy_n(src, action.size(), action.begin());
    return true;
}

LateralObs LateralActor::observe(const LateralSense& sense, float command_y) const {
    LateralObs obs{};
    std::copy(sense.gyro.begin(), sense.gyro.end(), obs.begin());
    std::copy(sense.gravity.begin(), sense.gravity.end(), obs.begin() + 3);
    std::copy(sense.relative_pos.begin(), sense.relative_pos.end(), obs.begin() + 6);
    std::copy(sense.joint_vel.begin(), sense.joint_vel.end(), obs.begin() + 18);
    // 契约的 14 维历史：[左腿 4，头颈补零 4，右腿 4，左轮，右轮]。
    std::copy_n(previous_.begin(), 4, obs.begin() + 32);
    std::copy_n(previous_.begin() + 4, 4, obs.begin() + 40);
    obs[44] = previous_[8];
    obs[45] = previous_[9];
    obs[47] = std::clamp(command_y, -kLateralSpeed, kLateralSpeed);
    obs[57] = std::sin(phase_);
    obs[58] = std::cos(phase_);
    return obs;
}

bool LateralActor::step(const LateralSense& sense, float command_y, LateralAction& action) {
    if (!infer(observe(sense, command_y), action)) return false;
    previous_ = action;
    constexpr float kTurn = 2.f * 3.14159265f * static_cast<float>(kLateralFrameNs) * 1e-9f;
    phase_ = std::fmod(phase_ + kTurn, 2.f * 3.14159265f);
    return true;
}

int lateral_self_test(const std::string& path) {
    int failed = 0;
    auto check = [&](bool test, const char* text) {
        if (!test) {
            ++failed;
            std::fprintf(stderr, "横移自检失败：%s\n", text);
        }
    };
    LateralGate gate;
    auto at = [&](uint64_t ms, float axis, bool ok = true, bool rt = true) {
        return gate.step(ms * 1000000, axis, ok, rt);
    };
    check(at(1, 0, true, false) == 0 && at(200, -1, true, false) == 0 &&
          at(400, -1) == 0 && at(420, 0) == 0 && at(440, -.34f) == 0 &&
          at(800, -.34f) == 0 && at(820, -.50f) == 0 &&
          at(979, -.50f) == 0 && at(980, -.50f) == 1, "按住 RT、回中后拨杆触发，左推为 +Y");
    check(at(1000, 1) == 0 && at(1200, 1) == 0 && at(1220, 0) == 0 && at(1240, 1) == 0 &&
          at(1260, 1, false) == 0 && at(1500, 1) == 0 && at(1520, 0) == 0 &&
          at(1540, 1) == 0 && at(1700, 1) == -1, "断连/失能及退出后不自动重启，右推为 -Y");
    check(lateral_stick_held(1, -.21f, true, true) && !lateral_stick_held(1, -.19f, true, true) &&
          !lateral_stick_held(1, 1, true, true) && !lateral_stick_held(1, -1, false, true) &&
          !lateral_stick_held(1, -1, true, false) && !lateral_stick_held(0, 0, true, true),
          "松 RT、松杆、换向、断连与回程均不再执行步态关节动作");
    check(!lateral_rt(false, false, 1.f, false) && lateral_rt(true, false, -1.f, false) &&
          lateral_rt(false, true, -.25f, false) && !lateral_rt(false, true, -.4f, false) &&
          lateral_rt(false, true, -.4f, true) && !lateral_rt(false, true, -.7f, true) &&
          manual_height_axis(.8f, true) == 0.f && manual_height_axis(.8f, false) == .8f,
          "模拟/数字 RT 判定与升降输入互斥");
    check(lateral_packet_valid(10, 10 + kLateralDeadlineNs, 8, 8, false) &&
          !lateral_packet_valid(10, 11 + kLateralDeadlineNs, 8, 8, false) &&
          !lateral_packet_valid(10, 11, 8, 9, false) && !lateral_packet_valid(10, 11, 8, 8, true),
          "过期、B 边沿和停止状态撤销旧帧");
    check(lateral_policy_allowed(true, true, false, false) &&
          !lateral_policy_allowed(false, true, false, false) &&
          !lateral_policy_allowed(true, false, false, false) &&
          !lateral_policy_allowed(true, true, true, false) &&
          !lateral_policy_allowed(true, true, false, true), "轮腿共用策略许可，退出时禁止非零轮速");
    check(lateral_tilt_allowed(-.936f, .34f, true) && !lateral_tilt_allowed(-.936f, .36f, false) &&
          lateral_tilt_allowed(-.8661f, .5f, true) && !lateral_tilt_allowed(-.85f, .4f, true) &&
          !lateral_tilt_allowed(NAN, .2f, true), "运行采用契约 30° 倾角阈值，进出仍需较直立");
    constexpr std::array<float, 8> motor_home{0, 0, 1.134464f, 1.151917f, 0, 0, -1.134464f, -1.151917f};
    for (int i = 0; i < 8; ++i) {
        const int entity = kLateralLegEntity[i];
        const float goal = lateral_leg_target(i, .2f);
        const float relative = goal * kLateralSign[entity] - kLateralHome[entity];
        check(std::fabs(lateral_leg_target(i, 0.f) - motor_home[i]) < 1e-5f &&
              std::fabs(relative - .1f) < 1e-5f &&
              std::fabs(lateral_leg_target(i, 9.f)) <= kLateralLegLimit[i] + 1e-5f,
              "腿目标使用新 HOME、0.5 缩放、限位和实机镜像");
    }
    check(kLateralId[kLateralNeck] == 12 &&
              std::fabs(lateral_fixed_motor(kLateralNeck) - 1.521229f) < 1e-5f &&
              std::fabs(lateral_fixed_motor(kLateralHeadPitch) - 1.451416f) < 1e-5f,
          "12 号脖子反向后默认位为正角度，11 号头俯仰保持原方向");
    check(kLateralId[kLateralLeftWheel] == 6 && kLateralId[kLateralRightWheel] == 1 &&
          lateral_wheel_motor(0, .5f) == 10.f && lateral_wheel_motor(1, .5f) == -10.f &&
          lateral_wheel_motor(0, 3.f) == 10.f && lateral_wheel_motor(1, -3.f) == 10.f,
          "双轮按 20 倍缩放、±10 rad/s 和 CAN 6/1 方向下发");
    LateralAccelGuard guard;
    constexpr uint64_t ms = 1000000;
    auto accel_at = [&](float a, uint64_t t) { return guard.step(a, t * ms); };
    check(accel_at(4.88f, 20) == LateralAccelEvent::Ok &&
          accel_at(9.8f, 40) == LateralAccelEvent::Ok &&
          accel_at(15.49f, 60) == LateralAccelEvent::Ok &&
          accel_at(17.39f, 179) == LateralAccelEvent::Ok &&
          accel_at(17.39f, 180) == LateralAccelEvent::Sustained &&
          accel_at(9.8f, 200) == LateralAccelEvent::Ok &&
          accel_at(20.90f, 220) == LateralAccelEvent::Ok &&
          accel_at(24.f, 240) == LateralAccelEvent::Impact &&
          accel_at(2.f, 260) == LateralAccelEvent::Impact,
          "历史加速度尖峰不立即退出，持续越界、极端冲击与近失重仍中断");
    LateralMotion motion;
    auto measured = motor_home;
    measured[1] += .02f;
    motion.reset(measured);
    LateralAction kick{};
    kick[1] = 1.f;
    kick[8] = 1.f;
    kick[9] = -1.f;
    motion.step(kick, 0);
    check(motion.leg == measured && motion.wheel[0] == 0.f && motion.wheel[1] == 0.f,
          "从实测腿角和零轮速无跳变接管");
    bool wheels_bounded = true;
    for (uint64_t t = kLateralFrameNs; t <= 2 * kLateralBlendNs; t += kLateralFrameNs) {
        const auto previous = motion.wheel;
        motion.step(kick, t);
        for (int i = 0; i < 2; ++i) {
            wheels_bounded &= std::fabs(motion.wheel[i]) <= kLateralWheelMax + 1e-3f;
            wheels_bounded &= std::fabs(motion.wheel[i] - previous[i]) <= kLateralWheelAccel * .02f + 1e-3f;
        }
    }
    check(wheels_bounded && motion.authority == 1.f &&
              std::fabs(motion.leg[1] - lateral_leg_target(1, 1.f)) < 1e-4f &&
              std::fabs(motion.wheel[0] - 10.f) < 1e-2f && std::fabs(motion.wheel[1] - 10.f) < 1e-2f,
          "渐入后执行腿目标，轮速限加速且不超过 ±10 rad/s");
    LateralActor actor;
    LateralSense sense;
    sense.gyro[0] = 1;
    sense.gravity[2] = -1;
    sense.relative_pos[0] = 2;
    sense.joint_vel[13] = 3;
    auto obs = actor.observe(sense, -.15f);
    check(obs.size() == 59 && obs[0] == 1 && obs[5] == -1 && obs[6] == 2 && obs[31] == 3 &&
          obs[32] == 0 && obs[47] == -kLateralSpeed && obs[57] == 0 && obs[58] == 1,
          "59 维观测、指令限幅、零相位时钟和空动作历史");
    if (!path.empty()) {
        check(actor.load(path), "部署权重可加载");
        LateralAction action{};
        sense = {};
        sense.gravity[2] = -1.f;
        obs = actor.observe(sense, .05f);
        constexpr LateralAction ref{.2318099f, -.0248081f, .2775018f, -.2376950f, -.0338764f,
                                     -.0733216f, -.0891877f, .1396078f, .2084849f, -.1410386f};
        const auto close = [](const auto& a, const auto& b) {
            return std::equal(a.begin(), a.end(), b.begin(), [](float x, float y) { return std::fabs(x - y) < .002f; });
        };
        check(actor.infer(obs, action) && close(action, ref), "C++ 输出与 ONNX 首帧基准一致");
        actor.reset();
        LateralAction other{};
        check(actor.step(sense, .05f, action) && actor.infer(actor.observe(sense, -.05f), other) &&
              action != other && std::fabs(actor.observe(sense, .05f)[32] - action[0]) < 1e-6f &&
              actor.observe(sense, .05f)[57] > .1f,
              "腿部原始动作回填，时钟每拍前进");
        actor.remember_wheels(lateral_wheel_motor(0, action[8]), lateral_wheel_motor(1, action[9]));
        const auto remembered = actor.observe(sense, .05f);
        check(std::fabs(remembered[44] - lateral_wheel_action(0, lateral_wheel_motor(0, action[8]))) < 1e-5f &&
              std::fabs(remembered[45] - lateral_wheel_action(1, lateral_wheel_motor(1, action[9]))) < 1e-5f,
              "下一拍记录实际下发的轮速，不是零");
    }
    return failed;
}

}  // namespace wheel
