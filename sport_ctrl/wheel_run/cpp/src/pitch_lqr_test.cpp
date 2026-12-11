#include "wheel/pitch_lqr.hpp"

#include "wheel/math.hpp"

#include <cmath>
#include <cstdio>

namespace wheel {
namespace {

PitchImu sample(uint64_t ms, float pitch = 0.f, float rate = 0.f, float accel = 0.f) {
    constexpr float g = 9.80665f;
    PitchImu imu;
    imu.stamp_ns = ms * 1000000ull;
    imu.ok = true;
    imu.gyro[1] = rate;
    const float x = g * std::sin(pitch) - accel * std::cos(pitch);
    const float z = -g * std::cos(pitch) - accel * std::sin(pitch);
    imu.accel_m_s2 = std::hypot(x, z);
    imu.grav[0] = x / imu.accel_m_s2;
    imu.grav[2] = z / imu.accel_m_s2;
    return imu;
}

}  // namespace

int pitch_self_test() {
    int fail = 0;
    auto expect = [&](bool ok, const char* name) {
        if (!ok) {
            std::fprintf(stderr, "自检失败: Pitch LQR %s\n", name);
            ++fail;
        }
    };
    const auto lqr = PitchLqr::design(0.01);
    expect(lqr.valid && PitchLqr::design(0.002).valid && PitchLqr::design(0.05).valid &&
               !PitchLqr::design(0.).valid,
           "支持的最小/默认/最大身体周期内求解稳定增益");
    const float u = lqr.command(deg2rad(5.f), deg2rad(10.f), false);
    expect(u > 0.f && lqr.command(deg2rad(-5.f), deg2rad(-10.f), false) == -u &&
               lqr.command(deg2rad(5.f), deg2rad(10.f), true) == -u,
           "前后倾符号镜像，且支持安装方向翻转");

    PitchObserver obs;
    auto imu = sample(100);
    auto tilt = obs.update(imu, imu.stamp_ns, 0.f);
    expect(pitch_can_arm(tilt), "有效直立样本可启用");
    bool no_fake_pitch = true;
    for (uint64_t ms = 110; ms <= 610; ms += 10) {
        imu = sample(ms, 0.f, 0.f, ms <= 350 ? 1.6f : -1.6f);
        tilt = obs.update(imu, imu.stamp_ns, ms <= 350 ? 8.f : -8.f);
        no_fake_pitch &= tilt.valid && !tilt.using_accel && std::fabs(rad2deg(tilt.pitch)) < 0.1f;
    }
    expect(no_fake_pitch, "前后加速度模长接近 g 时也不能误判为前后倾");
    imu = sample(620, deg2rad(0.6f), deg2rad(60.f));
    tilt = obs.update(imu, imu.stamp_ns, 0.f);
    const auto same_stamp = obs.update(imu, imu.stamp_ns + 5000000ull, 0.f);
    imu.ok = false;
    expect(std::fabs(rad2deg(tilt.pitch) - 0.6f) < 0.02f && tilt.rate > 1.f && tilt.pitch == same_stamp.pitch &&
               obs.update(imu, imu.stamp_ns + kPitchFreshNs, 0.f).valid &&
               !obs.update(imu, imu.stamp_ns + kPitchFreshNs + 1, 0.f).valid,
           "真实俯仰跟踪、同一帧不重复积分、短暂丢帧与超时分开处理");
    imu = sample(900);
    expect(obs.update(imu, imu.stamp_ns, 0.f).using_accel, "减速结束后恢复重力校正");
    obs = {};
    imu = sample(1000);
    imu.accel_m_s2 = 0.f;
    expect(!obs.update(imu, imu.stamp_ns, 0.f).valid, "零加速度不能初始化");

    PitchDriveGuard guard;
    tilt = {deg2rad(4.f), 0.f, true, true, true};
    expect(guard.update(true, tilt) == 1.f && guard.mode == PitchMode::Active, "正常直立不限速");
    tilt.pitch = deg2rad(-12.f);
    expect(guard.update(true, tilt) < 1.f && guard.mode == PitchMode::Active, "后倾开始限速");
    tilt.rate = deg2rad(-90.f);
    expect(guard.update(true, tilt) == 0.f && guard.mode == PitchMode::TiltStop,
           "继续快速后倾时提前停车");
    tilt = {0.f, 0.f, true, true, true};
    expect(guard.update(true, tilt) == 0.f, "超限后恢复直立也不能自行恢复驱动");
    guard.update(false, tilt);
    expect(guard.update(true, {}) == 0.f && guard.mode == PitchMode::ImuLost &&
               guard.update(true, tilt) == 0.f,
           "IMU 超时后的停车锁存");
    expect(pitch_hip_step(0.1f, 0.5f, 0.2f, 0.01f, true) == 0.1f &&
               pitch_hip_step(0.1f, -0.5f, 0.2f, 0.01f, true) < 0.1f &&
               pitch_hip_step(0.f, 0.5f, 0.2f, 1.f, false) == 0.2f,
           "髋力矩饱和时允许卸力/反向，角度和变化率受限");

    for (float sign : {-1.f, 1.f}) {
        WheelRamp wheel;
        bool rate_ok = true;
        bool braking = true;
        for (int i = 0; i < 200; ++i) {
            const float prev = wheel.speed;
            wheel.update(i < 40 ? sign * 10.f : 0.f, 8.f, 0.04f, 0.01f, true);
            rate_ok &= std::fabs(wheel.speed - prev) <= 0.08001f;
            if (i >= 40) braking &= std::fabs(wheel.speed) <= std::fabs(prev);
        }
        expect(rate_ok && braking && wheel.speed == 0.f, "正/反向加速后立即收到停车请求，减速不反冲");
    }

    // 离线回归：名义 Pitch 模型叠加轮速 10 Hz 保持、追速滞后和起步/制动扰动；不是实机辨识。
    auto simulated_peak = [&](bool closed_loop) {
        constexpr float dt = 0.01f;
        WheelRamp planner;
        PitchObserver observer;
        PitchDriveGuard governor;
        float actual = 0.f, sent = 0.f, angle = 0.f, rate = 0.f, hip = 0.f, peak = 0.f;
        float scale = 1.f;
        int cnt = 0;
        for (float target : {6.f, 0.f, -6.f, 0.f, 0.f}) {
            for (int i = 0; i < 150; ++i, ++cnt) {
                const float prev = planner.speed;
                planner.update(target * scale, 8.f, 0.04f, dt, true);
                if (cnt % 10 == 0) sent = planner.speed;
                const float next = lowpass(actual, sent, 0.05f, dt);
                const float accel = (next - actual) / dt;
                actual = next;
                const auto raw = sample(100 + cnt * 10, angle, rate, accel * 0.05f);
                const auto state = observer.update(raw, raw.stamp_ns, std::max(std::fabs(accel),
                                                                              std::fabs((planner.speed - prev) / dt)));
                if (closed_loop) {
                    scale = governor.update(true, state);
                    hip = pitch_hip_step(hip, lqr.command(state.pitch, state.rate, false), deg2rad(12.f), dt, false);
                }
                rate += (-4.f * rate - 30.f * hip - 0.5f * accel) * dt;
                angle += rate * dt;
                peak = std::max(peak, std::fabs(angle));
            }
        }
        return peak;
    };
    const float closed_peak = simulated_peak(true);
    expect(closed_peak < deg2rad(8.f) && closed_peak < 0.6f * simulated_peak(false),
           "名义仿真起步/制动/倒车峰值下降，且未触发软限速");
    return fail;
}

}  // namespace wheel
