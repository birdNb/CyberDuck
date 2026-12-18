#include "wheel/can_link_watch.hpp"
#include "wheel/config.hpp"
#include "wheel/health_log.hpp"
#include "wheel/hold_guard.hpp"
#include "wheel/lateral.hpp"
#include "wheel/side_clip.hpp"
#include "wheel/math.hpp"
#include "wheel/pitch_lqr.hpp"
#include "wheel/plant.hpp"
#include "wheel/unload.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <optional>
#include <string>

namespace {

void usage() {
    std::cout
        << "用法: wheel_drive [选项]\n"
        << "  站立后手柄轮行。CAN 线程独占总线并先发两轮，轮子和腿在各自的实时线程里。\n"
        << "  --config 文件       姿态配置，默认 pose_config.yaml\n"
        << "  --iface can0\n"
        << "  --pose drive\n"
        << "  --vmax 20           按住 LT 的全速 rad/s，不按只有一半\n"
        << "  --turn 12          左摇杆转弯上限，同样按 LT 才到全额\n"
        << "  --spin 8           未配置横移时的右摇杆自转上限\n"
        << "  --lateral-model 文件 保留兼容，平移策略已关闭，传入后忽略\n"
        << "  --lateral-right-clip 文件 右移播放的孪生 CSV，默认 vy_n004_joints.csv\n"
        << "  --accel 40          轮速斜坡 rad/s^2\n"
        << "  --speed-smooth 0.04 轮速低通时间常数秒\n"
        << "  --tqe 2             腿的力矩上限 N·m\n"
        << "  --hip-tqe 2         自平衡时髋 pitch 力矩上限\n"
        << "  --wheel-tqe 3       轮子追速力矩上限\n"
        << "  --height-rate 0.15  升降全行程速率 1/s\n"
        << "  --wheel-hz 100      轮子和 CAN 节拍；轮速指令常规 10 Hz、自平衡 20 Hz\n"
        << "  --body-hz 100       腿、侧倾、平衡节拍\n"
        << "  --no-balance        不打开 IMU\n"
        << "  --balance-accel N   Pitch LQR 轮速斜坡上限 rad/s^2，默认沿用 --accel，姿态风险时自动收紧\n"
        << "  --balance-max 12    每侧髋 Pitch 补偿角度上限\n"
        << "  --balance-flip      平衡方向反了时翻转\n"
        << "  --swap-wheels       交换左右轮角色\n"
        << "  --no-wait-y         扫描后立刻进入姿态\n"
        << "  --diagnostic-logs   开启驾驶、策略和逐帧 CAN 日志（默认关）\n"
        << "  --can-log           单独开启逐帧 CAN 日志\n"
        << "  --can-log-id 9      单独滚动记录指定电机的 CAN 报文（ID 1–12）\n"
        << "  --no-can-log        关闭报文记录\n"
        << "  --self-test         检查 CAN 报文、摇杆、姿态、Pitch LQR 和健康日志，不打开电机\n";
}

bool take_float(int& i, int argc, char** argv, float& dst) {
    if (i + 1 >= argc) return false;
    const char* option = argv[i];
    const char* value = argv[++i];
    char* end = nullptr;
    dst = std::strtof(value, &end);
    if (end != value && *end == '\0' && std::isfinite(dst)) return true;
    std::cerr << "无效的数值: " << option << ' ' << value << "\n";
    return false;
}

bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }

}  // namespace

namespace wheel {

int self_test(const std::string& config_path, const std::string& lateral_model) {
    int fail = 0;
    auto expect = [&](bool ok, const char* name) {
        if (ok) return;
        std::cerr << "自检失败: " << name << "\n";
        ++fail;
    };
    expect(pos_to_int(0) == 0, "位置零点");
    expect(tqe_to_int(1.0) == 100, "1 N·m");
    expect(vel_to_int(0) == 0, "速度零点");
    namespace ht = motor::ht;
    auto matches = [](const ht::Payload& packet, const auto& bytes) {
        return packet.dlc == sizeof(bytes) && std::equal(packet.data, packet.data + packet.dlc, bytes);
    };
    const uint8_t expected_pos[] = {0x1F, 0x00, 0x3C, 0xF6, 0xA0, 0x0F, 0xC8, 0x00};
    const uint8_t expected_vel[] = {0x1C, 0x00, 0x60, 0xF0};
    const uint8_t expected_zero_vel[] = {0x1C, 0x00, 0x00, 0x00};
    const uint8_t expected_stop[] = {0x01, 0x00};
    const uint8_t expected_query[] = {0x00, 0x0E};
    const uint8_t expected_voltage[] = {0x00, 0x0F};
    expect(matches(ht::position_command(-2500, ht::kTwoPi, 2.0), expected_pos), "位速矩报文");
    expect(matches(ht::velocity_command(-ht::kTwoPi), expected_vel), "负轮速报文");
    expect(matches(ht::velocity_command(0.f), expected_zero_vel), "零轮速报文不同于卸力");
    expect(matches(ht::stop_command(), expected_stop), "停止报文");
    expect(matches(ht::status_query(), expected_query), "状态查询报文");
    expect(matches(ht::voltage_query(), expected_voltage), "电压查询报文");
    expect(ht::command_arbitration_id(6) == 0x18006 && ht::command_arbitration_id(128) == 0 &&
               ht::reply_motor_id(0x10C00) == 12 && ht::reply_motor_id(0x18006) == 0,
           "经典 CAN 仲裁 ID");
    expect(ht::velocity_command(std::numeric_limits<double>::quiet_NaN()).dlc == 0, "拒绝非有限轮速");
    const uint8_t status_reply[] = {0x0E, 0x04, 0x3C, 0xF6, 0x60, 0xF0, 0x06, 0xFF};
    const uint8_t voltage_reply[] = {0x0F, 0xD8, 0x00, 0x80, 0x01, 0x00, 0x00};
    ht::Feedback feedback;
    const auto status = ht::decode_feedback(feedback, status_reply, sizeof(status_reply), 10);
    expect(status.position && feedback.raw_pos == -2500 && near(feedback.velocity, -ht::kTwoPi) &&
               near(feedback.torque, -2.5f) && feedback.fault == 4 && feedback.t_pos_ns == 10,
           "电机状态回包解码");
    const auto volts = ht::decode_feedback(feedback, voltage_reply, sizeof(voltage_reply), 20);
    expect(volts.any && !volts.position && near(feedback.voltage, 21.6f) &&
               feedback.t_voltage_ns == 20 && feedback.t_rx_ns == 20 && feedback.t_pos_ns == 10,
           "母线电压回包不刷新位置");
    ht::decode_feedback(feedback, status_reply, sizeof(status_reply), 25);
    expect(feedback.t_voltage_ns == 20, "状态回包不刷新电压");
    expect(!ht::decode_feedback(feedback, status_reply, 7, 30).any && feedback.t_rx_ns == 25 &&
               feedback.t_voltage_ns == 20,
           "截断回包不刷新反馈");
    const auto ms_ns = [](uint64_t ms) { return ms * 1000000ull; };
    CanLinkWatch link;
    auto check_link = [&](uint64_t ms, bool up, bool watch = true) {
        return link.check(ms_ns(ms), watch, [up] { return up; });
    };
    // 实机：位置回包空窗约 5.52s，USB 重绑后回包已恢复，但旧包计数仍比重绑前低。
    link.observe_position(ms_ns(1000));
    bool no_false_release = check_link(1000, true) == CanLinkFault::None;
    no_false_release &= check_link(6000, false) == CanLinkFault::None;
    no_false_release &= check_link(6350, true) == CanLinkFault::None;
    for (uint64_t ms = 6520; ms <= 11000; ms += 10) {
        link.observe_position(ms_ns(ms));
        no_false_release &= check_link(ms, true) == CanLinkFault::None;
    }
    expect(no_false_release, "PCAN 重绑后位置回包恢复，不二次重连或卸力");
    expect(check_link(19999, true) == CanLinkFault::None &&
               check_link(20000, true) == CanLinkFault::NoMotorFeedback,
           "再次持续丢失位置回包才触发保护");
    link = {};
    expect(check_link(1000, false) == CanLinkFault::None &&
               check_link(1999, false) == CanLinkFault::None &&
               check_link(2000, false) == CanLinkFault::InterfaceDown,
           "接口持续掉线仍触发保护");
    link = {};
    link.observe_position(ms_ns(1000));
    expect(check_link(20000, true, false) == CanLinkFault::None &&
               check_link(30000, true) == CanLinkFault::None &&
               check_link(39000, true) == CanLinkFault::NoMotorFeedback,
           "待机不计入位置回包超时");
    HoldGuard guard;
    auto hold_at = [&](uint64_t ms, float target_deg, float pos_deg = 0.f) {
        const uint64_t ns = ms * 1000000ull;
        return guard.update(deg2rad(target_deg), deg2rad(pos_deg), ns, ns);
    };
    expect(hold_at(1000, 2.9f) == HoldResult::WithinDeadband &&
               hold_at(5000, 3.1f) == HoldResult::Tracking &&
               hold_at(5100, 2.9f) == HoldResult::WithinDeadband,
           "静止后短暂跨越 3 度不降扭");
    bool tracking = true;
    for (uint64_t ms = 6000; ms < 6900; ms += 100) {
        tracking &= hold_at(ms, 6.f) == HoldResult::Tracking;
    }
    expect(tracking && hold_at(6900, 6.f) == HoldResult::Stalled, "持续偏差且 0.9 秒未移动才降扭");
    expect(hold_at(7000, 6.f, 0.6f) == HoldResult::Tracking &&
               hold_at(7100, -6.f, 0.6f) == HoldResult::Tracking,
           "关节移动或偏差换向后重新计时");
    expect(guard.update(deg2rad(-6.f), 0.f, 7100000000ull, 7400000000ull) == HoldResult::NoPosition &&
               hold_at(7500, -6.f) == HoldResult::Tracking,
           "过期位置反馈不能触发堵转");
    tracking = true;
    for (uint64_t ms = 7600; ms <= 8200; ms += 100) {
        tracking &= hold_at(ms, -6.f) == HoldResult::Tracking;
    }
    tracking &= guard.update(deg2rad(-6.f), 0.f, 8200000000ull, 8399000000ull) == HoldResult::Tracking;
    expect(tracking && hold_at(8500, -6.f) == HoldResult::Tracking, "采样曾中断则以新样本重新计时");
    expect(near(deadzone(0.12f), 0.f) && near(deadzone(1.f), 1.f), "死区");
    expect(near(smootherstep(0.f), 0.f) && near(smootherstep(1.f), 1.f) && near(smootherstep(0.5f), 0.5f),
           "平滑插值");
    // 一秒的过渡每 10 ms 取一点，不跳过中间帧，也不越过端点。
    auto angle_at = [](uint64_t ns) { return pose_angle(20.f, -80.f, pose_fraction(ns, 1.0)); };
    bool monotonic = true;
    for (uint64_t ns = 10000000ull; ns <= 1000000000ull; ns += 10000000ull) {
        monotonic &= angle_at(ns) < angle_at(ns - 10000000ull);
    }
    expect(monotonic && angle_at(0) == 20.f && near(angle_at(500000000ull), -30.f) &&
               angle_at(1000000000ull) == -80.f && angle_at(1010000000ull) == -80.f,
           "100 Hz 单调插值与精确端点");
    expect(std::fabs(angle_at(10000000ull) - angle_at(0)) < 0.01f &&
               std::fabs(angle_at(1000000000ull) - angle_at(990000000ull)) < 0.01f,
           "100 Hz 起止速度平滑");
    expect(near(ramp(0.f, 10.f, 25.f, 0.2f), 5.f), "斜坡");
    expect(lowpass(0.05f, 0.f, 0.04f, 0.2f) == 0.f, "低通回零");
    auto fwd = wheel_targets(1.f, 0.f, 0.f, 10.f, 6.f, 4.f);
    expect(near(fwd.left, 10.f) && near(fwd.right, 10.f), "直行");
    auto pivot = wheel_targets(0.f, 1.f, 0.f, 10.f, 6.f, 4.f);
    expect(near(pivot.left, 0.f) && near(pivot.right, 6.f), "单轮转弯");
    auto half = wheel_targets(1.f, 0.f, 0.f, 5.f, 3.f, 2.f);
    expect(near(half.left, 5.f) && near(half.right, 5.f), "半速");
    expect(sticks_bogus(0.5f, -0.5f, 0.1f) && !sticks_bogus(0.2f, 0.f, 0.f), "错误手柄");
    Chase chase = wheel_chase(32000, 1.f);
    expect(chase.raw == static_cast<int16_t>(-31636), "追速回绕");
    expect(wheel_chase(1000, 0.f).raw == 1000, "零速保持当前角");
    expect(wheel_sign(1) == 1.f && wheel_sign(6) == -1.f, "轮子方向");
    expect(unload_b_action(8, 8, true) == BAction::None &&
               unload_b_action(8, 9, true) == BAction::GoToUnload &&
               unload_b_action(9, 10, false) == BAction::StopNow &&
               unload_b_action(8, 10, true) == BAction::StopNow &&
               unload_b_action(UINT32_MAX, 0, true) == BAction::GoToUnload,
           "单按进入卸力姿态，过渡中第二次或同拍双按直接卸力");
    expect(unload_body_mask(kUnloadWheelMask | kUnloadRollMask) == kUnloadRollMask,
           "卸力姿态忽略两轮绝对角度，保留髋 Roll");
    motor::ht::Feedback parked;
    parked.t_pos_ns = ms_ns(1000);
    parked.position = deg2rad(94.f);
    expect(unload_joint_arrived(parked, 11, 92.f, ms_ns(1100), ms_ns(990)) &&
               !unload_joint_arrived(parked, 11, 92.f, ms_ns(1100), ms_ns(1001)) &&
               !unload_joint_arrived(parked, 11, 92.f, ms_ns(1301), ms_ns(990)) &&
               !unload_joint_arrived(parked, 11, 90.f, ms_ns(1100), ms_ns(990)) &&
               unload_joint_arrived(parked, 7, 90.f, ms_ns(1100), ms_ns(990)),
           "按新鲜位置反馈确认到位，左膝保留 5 度余量");
    parked.velocity = 0.4f;
    expect(!unload_joint_arrived(parked, 11, 94.f, ms_ns(1100), ms_ns(990)), "运动中的关节不能判定到位");

    YamlCfg cfg;
    std::string err;
    expect(load_yaml(config_path, cfg, err), err.c_str());
    auto drive = cfg.poses.find("drive");
    auto ext = cfg.poses.find("extended");
    auto lean = cfg.poses.find("lean_right");
    expect(drive != cfg.poses.end() && drive->second.has(1), "drive 姿态");
    if (drive != cfg.poses.end()) expect(near(drive->second.deg[1], -32.83f), "drive 1 号角度");
    expect(ext != cfg.poses.end() && ext->second.has(2) && near(ext->second.deg[2], 0.f), "伸直姿态");
    expect(lean != cfg.poses.end() && lean->second.has(4) && near(lean->second.deg[4], 20.f), "右侧倾");
    fail += pitch_self_test();
    fail += lateral_self_test(lateral_model);
    fail += side_clip_self_test(kSideClipDefaultPath);
    fail += health_log_self_test();
    if (fail) {
        std::cerr << "自检未通过，" << fail << " 项\n";
        return 1;
    }
    std::cout << "轮行自检通过\n";
    return 0;
}

}  // namespace wheel

int main(int argc, char** argv) {
    wheel::Args args;
    bool test = false;
    std::optional<bool> can_log_override;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else if (a == "--self-test") {
            test = true;
        } else if (a == "--config" && i + 1 < argc) {
            args.config = argv[++i];
        } else if (a == "--iface" && i + 1 < argc) {
            args.iface = argv[++i];
        } else if (a == "--pose" && i + 1 < argc) {
            args.pose = argv[++i];
        } else if (a == "--lateral-model" && i + 1 < argc) {
            args.lateral_model = argv[++i];
        } else if (a == "--lateral-right-clip" && i + 1 < argc) {
            args.lateral_right_clip = argv[++i];
        } else if (a == "--vmax" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.vmax)) return 2;
        } else if (a == "--turn" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.turn)) return 2;
        } else if (a == "--spin" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.spin)) return 2;
        } else if (a == "--accel" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.accel)) return 2;
        } else if (a == "--speed-smooth" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.smooth)) return 2;
        } else if (a == "--tqe" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.torque)) return 2;
        } else if (a == "--hip-tqe" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.hip_torque)) return 2;
        } else if (a == "--wheel-tqe" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.wheel_torque)) return 2;
        } else if (a == "--height-rate" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.height_rate)) return 2;
        } else if (a == "--balance-accel" && i + 1 < argc) {
            float cap = 0.f;
            if (!take_float(i, argc, argv, cap)) return 2;
            args.balance_accel = cap;
        } else if (a == "--balance-max" && i + 1 < argc) {
            if (!take_float(i, argc, argv, args.balance_max)) return 2;
        } else if (a == "--wheel-hz" && i + 1 < argc) {
            args.wheel_hz = std::atoi(argv[++i]);
        } else if (a == "--body-hz" && i + 1 < argc) {
            args.body_hz = std::atoi(argv[++i]);
        } else if (a == "--no-balance") {
            args.no_balance = true;
        } else if (a == "--balance-flip") {
            args.balance_flip = true;
        } else if (a == "--swap-wheels") {
            args.swap_wheels = true;
        } else if (a == "--no-wait-y") {
            args.no_wait_y = true;
        } else if (a == "--diagnostic-logs") {
            args.diagnostic_logs = true;
        } else if (a == "--can-log") {
            can_log_override = true;
        } else if (a == "--can-log-id" && i + 1 < argc) {
            const char* text = argv[++i];
            char* end = nullptr;
            const long id = std::strtol(text, &end, 10);
            if (end == text || *end != '\0' || id < 1 || id > 12) {
                std::cerr << "--can-log-id 需要 1–12 的电机 ID\n";
                return 2;
            }
            args.can_log_id = static_cast<int>(id);
        } else if (a == "--no-can-log") {
            can_log_override = false;
        } else {
            std::cerr << "不认识的参数: " << a << "\n";
            usage();
            return 2;
        }
    }
    if (args.vmax <= 0.f || args.vmax > 50.f || args.turn < 0.f || args.spin < 0.f || args.accel <= 0.f ||
        args.smooth < 0.f || args.height_rate < 0.f || args.wheel_hz < 50 || args.wheel_hz > 500 ||
        args.body_hz < 20 || args.body_hz > 500 || args.torque <= 0.f || args.hip_torque <= 0.f ||
        args.wheel_torque <= 0.f || (args.balance_accel && *args.balance_accel <= 0.f) ||
        args.balance_max <= 0.f || args.balance_max > 40.f) {
        std::cerr << "速度、力矩、平衡限幅或节拍超出允许范围\n";
        return 2;
    }
    args.can_log = can_log_override.value_or(args.diagnostic_logs || args.can_log_id != 0);
    if (test) return wheel::self_test(args.config, args.lateral_model);
    return wheel::run(args);
}
