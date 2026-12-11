#include "wheel/lateral.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace wheel {
namespace {

constexpr int kDims[] = {225, 512, 256, 128, 10};
constexpr size_t kWeights = 450 + 512 * 226 + 256 * 513 + 128 * 257 + 10 * 129;

bool finite(float x) { return std::isfinite(x); }

}  // namespace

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
    if (!in.read(magic, sizeof(magic)) || std::string(magic, sizeof(magic)) != "LAT1") return false;
    std::vector<float> data(kWeights);
    if (!in.read(reinterpret_cast<char*>(data.data()), data.size() * sizeof(float)) ||
        in.peek() != std::char_traits<char>::eof() || !std::all_of(data.begin(), data.end(), finite) ||
        std::any_of(data.begin() + 225, data.begin() + 450, [](float std) { return std < 0.f; }))
        return false;
    weights_.swap(data);
    return true;
}

bool LateralActor::infer(const LateralObs& obs, LateralAction& action) const {
    if (!ready() || !std::all_of(obs.begin(), obs.end(), finite)) return false;
    std::array<float, 512> first, second;
    const float* p = weights_.data();
    for (int i = 0; i < 225; ++i) first[i] = (obs[i] - p[i]) / (p[225 + i] + .01f);
    p += 450;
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

LateralObs LateralActor::observe(const LateralSense& sense, float command_y) {
    std::array<float, 45> frame{};
    std::copy(sense.gyro.begin(), sense.gyro.end(), frame.begin());
    std::copy(sense.gravity.begin(), sense.gravity.end(), frame.begin() + 3);
    std::copy(sense.relative_pos.begin(), sense.relative_pos.end(), frame.begin() + 6);
    std::copy(sense.joint_vel.begin(), sense.joint_vel.end(), frame.begin() + 18);
    std::copy(previous_.begin(), previous_.end(), frame.begin() + 32);
    frame[43] = command_y;
    // MJLab 先对每个观测项展开旧→新的五帧，再拼接不同项。首帧填满历史。
    if (!count_) history_.fill(frame);
    else {
        std::move(history_.begin() + 1, history_.end(), history_.begin());
        history_.back() = frame;
    }
    count_ = 1;
    LateralObs obs{};
    int start = 0, dest = 0;
    for (const int width : {3, 3, 12, 14, 10, 3}) {
        for (const auto& past : history_) {
            std::copy_n(past.begin() + start, width, obs.begin() + dest);
            dest += width;
        }
        start += width;
    }
    return obs;
}

bool LateralActor::step(const LateralSense& sense, float command_y, LateralAction& action) {
    if (!infer(observe(sense, command_y), action)) return false;
    for (int i = 0; i < 10; ++i) {
        const float limit = i < 8 ? 1.f : 2.f;
        action[i] = std::clamp(action[i], -limit, limit);
    }
    previous_ = action;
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
    LateralActor actor;
    LateralSense sense;
    sense.gyro[0] = 1;
    sense.gravity[2] = -1;
    sense.relative_pos[0] = 2;
    sense.joint_vel[13] = 3;
    auto obs = actor.observe(sense, -.15f);
    check(obs[0] == 1 && obs[12] == 1 && obs[17] == -1 && obs[30] == 2 && obs[159] == 3 &&
          obs[160] == 0 && obs[210] == 0 && obs[211] == -.15f && obs[223] == -.15f && obs[224] == 0,
          "225 维分项展开、首帧回填、左右踝及纯横向命令");
    sense.gyro[0] = 5;
    obs = actor.observe(sense, .15f);
    check(obs[0] == 1 && obs[12] == 5 && obs[220] == -.15f && obs[223] == .15f, "历史从旧到新");
    if (!path.empty()) {
        check(actor.load(path), "部署权重可加载");
        LateralAction action_left{}, action_right{};
        sense = {};
        sense.gravity[2] = -1.f;
        auto in_left = actor.observe(sense, .15f);
        actor.reset();
        auto in_right = actor.observe(sense, -.15f);
        check(actor.infer(in_left, action_left) && actor.infer(in_right, action_right) &&
              action_left != action_right, "同一实机观测下左右命令都能推理且动作不同");
        // 对 model_5999.pt 直接计算的独立 NumPy 参考（归一化 + ELU，未裁剪）。
        constexpr LateralAction left_ref{-.4212163f, 85.737900f, -1.1235597f, .6566860f, -.0731552f,
                                         -77.167870f, .3631587f, -1.9297974f, .1866231f, .5697393f};
        constexpr LateralAction right_ref{-.3945718f, 46.863083f, -.2862168f, -.4931364f, .3543665f,
                                          -54.415836f, -.0874163f, .0794758f, -.2520055f, -1.5096793f};
        const auto close = [](const auto& a, const auto& b) {
            return std::equal(a.begin(), a.end(), b.begin(), [](float x, float y) { return std::fabs(x - y) < .002f; });
        };
        check(close(action_left, left_ref) && close(action_right, right_ref), "C++ 输出与 NumPy 原检查点基准一致");
        actor.reset();
        check(actor.step(sense, .15f, action_left) && action_left[1] == 1.f && action_left[5] == -1.f &&
              actor.observe(sense, .15f)[201] == 1.f, "腿动作按训练裁剪，并回填上拍裁剪值");
    }
    return failed;
}

}  // namespace wheel
