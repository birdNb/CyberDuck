#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "wheel/getup.hpp"
#include "wheel/plant.hpp"
#include "wheel/roll.hpp"

#include "imu/lsm6.hpp"
#include "motor/ht_bus.hpp"
#include "wheel/can_link_watch.hpp"
#include "wheel/can_log.hpp"
#include "wheel/config.hpp"
#include "wheel/health_log.hpp"
#include "wheel/hold_guard.hpp"
#include "wheel/lateral.hpp"
#include "wheel/side_clip.hpp"
#include "wheel/log_paths.hpp"
#include "wheel/log_prune.hpp"
#include "wheel/math.hpp"
#include "wheel/pitch_lqr.hpp"
#include "wheel/policy_log.hpp"
#include "wheel/unload.hpp"

#include <linux/gpio.h>
#include <linux/input-event-codes.h>
#include <linux/joystick.h>

#include <pthread.h>
#include <sched.h>
#include <poll.h>
#include <spawn.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>

#include <csignal>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

extern char** environ;

namespace wheel {

int bring_up_can(const std::string& iface, const std::string& config);
std::string setup_script_path(const std::string& config);

namespace {

using motor::ht::Bus;
using motor::ht::DecodeResult;
using motor::ht::Feedback;
using motor::ht::Frame;

std::unique_ptr<Bus> open_motor_bus(const Args& args) {
    return std::make_unique<Bus>(args.iface, motor::ht::Trace{can_log_tx, can_log_rx, can_log_tx_error},
                                 setup_script_path(args.config));
}

volatile std::sig_atomic_t g_sig = 0;
void on_signal(int) { g_sig = static_cast<std::sig_atomic_t>(g_sig + 1); }

enum Phase : uint32_t { PhBoot, PhWait, PhSlew, PhSettle, PhDrive, PhLateral, PhUnload, PhStop, PhExit };

struct Slot {
    uint8_t kind = 0;  // 1 = 关节位置 0x1F，2 = 轮子速度 0x1C
    uint8_t use_raw = 0;
    uint8_t zero = 0;
    int16_t raw = 0;
    float pos = 0;
    float vel = 0;
    float tq = 0;
    bool pitch_lqr = false;
};

struct ShowCmd {
    uint64_t t_ns = 0;
    uint32_t epoch = 0;
    bool neck = false;
    float n11 = 0;
    float n12 = 0;
    float nvel = 1.2f;
    float ntq = 2.f;
    bool lock_wheels = false;
    bool head_busy = false;
    bool has_servo = false;
    float servo_yaw = 0;
    float servo_roll = 0;
    std::array<TimedValue, 3> servo_log_pos{};  // 逻辑 ID 13、14、15，独立于策略的 F 帧。
    uint16_t mask = 0;
    float deg[16]{};
    float vel[16]{};
    float tq[16]{};
};

struct PadSnap {
    float axis[8]{};
    float fwd = 0;
    float turn = 0;
    float spin = 0;
    float height = 0;
    int gear = 0;
    bool lt = false;
    bool side_mode = false;  // RT 专用于右移时，右摇杆纵轴不传给升降。
    bool connected = false;
    bool bogus = false;
    bool xbox = false;
    bool y_held = false;
    bool lb_held = false;
    bool m1_held = false;  // 北通左手下方指键 M1：按住开激光
    uint32_t edge_b = 0;
    uint32_t edge_y = 0;
    uint32_t edge_clip = 0;  // RT + 方向键右的按下沿，松开后也保留。
    char path[64]{};
};

struct LateralFrame {
    uint64_t stamp = 0;
    uint32_t b_edge = 0;
    int direction = 0;  // 0 is recovery; a nonzero direction still requires RT and the same stick direction.
    bool running = false;
    bool send_pos = false;
    bool clip = false;  // 右移片段：触发后播完，不要求一直按住方向键。
    std::array<float, 8> pos{};
    float neck = 0.f;
    float head_pitch = 0.f;
    float wheel_left = 0.f;   // CAN 6，电机 rad/s。
    float wheel_right = 0.f;  // CAN 1，电机 rad/s。
    LateralLogSample log;
};

struct LateralRun {
    enum Mode { Approach, Run, Clip, Recover } mode = Approach;
    uint64_t started = 0;
    uint64_t brake_after = 0;
    uint64_t stable_since = 0;
    uint64_t next_report = 0;
    std::array<float, 8> return_pos{};
    std::array<float, 4> held_head{};
    float command_y = 0.f;
    bool clip = false;  // 右移播示教片段，左移仍走策略。
    uint64_t clip_t0 = 0;
    uint64_t blend_t0 = 0;
    float blend_s = kSideClipBlendOutS;
    std::array<float, 8> blend_from{};
    float blend_neck0 = 0.f;
    float blend_head0 = 0.f;
    LateralMotion motion;
    LateralAccelGuard accel_guard;
    LateralFrame frame{};
};

// 激光 GPIO_106（原风扇脚）。默认灭，按住 M1 才拉高。
struct LaserGpio {
    int chip = -1;
    int line = -1;
    bool on = false;
    bool ok = false;

    bool open_line(const char* chip_path = "/dev/gpiochip4", unsigned offset = 106) {
        close_line();
        // 释放内核 gpio-fan，避免占脚
        int unbind = ::open("/sys/bus/platform/drivers/gpio-fan/unbind", O_WRONLY | O_CLOEXEC);
        if (unbind >= 0) {
            (void)::write(unbind, "soc@0:gpio-fan", 14);
            ::close(unbind);
        }
        chip = ::open(chip_path, O_RDONLY | O_CLOEXEC);
        if (chip < 0) {
            std::fprintf(stderr, "激光：打开 %s 失败: %s\n", chip_path, std::strerror(errno));
            return false;
        }
        gpiohandle_request req{};
        req.lineoffsets[0] = static_cast<int>(offset);
        req.flags = GPIOHANDLE_REQUEST_OUTPUT;
        req.default_values[0] = 0;
        req.lines = 1;
        std::snprintf(req.consumer_label, sizeof(req.consumer_label), "cyberduck-laser");
        if (::ioctl(chip, GPIO_GET_LINEHANDLE_IOCTL, &req) < 0) {
            std::fprintf(stderr, "激光：申请 GPIO_%u 失败: %s\n", offset, std::strerror(errno));
            ::close(chip);
            chip = -1;
            return false;
        }
        line = req.fd;
        ::close(chip);
        chip = -1;
        ok = true;
        on = false;
        std::printf("激光：GPIO_%u 已就绪，默认关闭；按住手柄 M1 开启。\n", offset);
        return true;
    }

    void set(bool enable) {
        if (!ok || line < 0 || enable == on) return;
        gpiohandle_data data{};
        data.values[0] = enable ? 1 : 0;
        if (::ioctl(line, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0) {
            std::fprintf(stderr, "激光：设置失败: %s\n", std::strerror(errno));
            return;
        }
        on = enable;
    }

    void close_line() {
        if (line >= 0) {
            gpiohandle_data data{};
            data.values[0] = 0;
            (void)::ioctl(line, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data);
            ::close(line);
            line = -1;
        }
        if (chip >= 0) {
            ::close(chip);
            chip = -1;
        }
        ok = false;
        on = false;
    }

    ~LaserGpio() { close_line(); }
};

int laser_btn_index() {
    // 北通 A2P3A：js 按钮 15 对应多余键（KEY_YELLOW），实机为左手下方指键 M1。
    const char* env = std::getenv("WHEEL_LASER_BTN");
    if (env && *env) {
        int v = std::atoi(env);
        if (v >= 0 && v < 16) return v;
    }
    return 15;
}

struct ImuSnap : PitchImu {
    float projected[3]{0, 0, -1};
};

struct Job {
    uint64_t t0_ns = 0;
    double duration = 1;
    float start_deg[16]{};
    float goal_deg[16]{};
    uint16_t mask = 0;
    float torque = 2;
    float vel = 1.5f;
};

struct PiMutex {
    pthread_mutex_t mu;
    PiMutex() {
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);
        pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
        if (pthread_mutex_init(&mu, &attr) != 0) pthread_mutex_init(&mu, nullptr);
        pthread_mutexattr_destroy(&attr);
    }
    ~PiMutex() { pthread_mutex_destroy(&mu); }
    void lock() { pthread_mutex_lock(&mu); }
    void unlock() { pthread_mutex_unlock(&mu); }
};

struct Lock {
    PiMutex& m;
    explicit Lock(PiMutex& x) : m(x) { m.lock(); }
    ~Lock() { m.unlock(); }
};

struct State {
    Args args;
    YamlCfg cfg;
    Pose stand;
    Pose extended;
    Pose lean_l;
    Pose lean_r;
    Pose unload;
    int left_id = 6;
    int right_id = 1;
    uint32_t online = 0;
    bool lift_ok = false;
    float slew_vel = 1.5f;
    uint64_t can_period_ns = 10000000;
    uint64_t body_period_ns = 10000000;

    std::unique_ptr<Bus> bus;
    std::unique_ptr<imu::Lsm6> imu;

    PiMutex mu_cmd;
    PiMutex mu_fb;
    PiMutex mu_pad;
    PiMutex mu_imu;
    PiMutex mu_job;
    PiMutex mu_show;
    ShowCmd show;
    Getup getup;
    GetupGoal getup_goal;
    bool getup_lb = false;
    uint64_t getup_prev_ns = 0;
    std::atomic<uint8_t> getup_on{0};
    Roll roll;
    RollGoal roll_goal;
    bool roll_chord = false;
    uint64_t roll_prev_ns = 0;
    std::atomic<uint8_t> roll_on{0};
    LateralActor lateral;
    SideClip side_clip;
    LateralGate lateral_gate;
    uint32_t clip_edge_seen = 0;  // 已处理的 RT + 方向键右按下沿。
    LateralRun lateral_run;  // Only the 50 Hz policy loop mutates this.
    LateralFrame lateral_frame;  // Published to CAN under mu_cmd.
    std::atomic<bool> lateral_tx_failed{false};
    std::atomic<bool> lateral_hold_lost{false};
    Slot slot[16]{};
    Feedback fb[16]{};
    std::array<TimedValue, 2> wheel_sent{};  // mu_fb，左/右，前进为正。
    PadSnap pad{};
    ImuSnap imu_snap{};
    Job job{};

    std::atomic<uint32_t> phase{PhBoot};
    std::atomic<uint32_t> unload_b_edge{0};
    std::atomic<uint64_t> unload_brake_ns{0};
    std::atomic<uint32_t> show_epoch{1};
    std::atomic<uint8_t> estop{0};
    std::atomic<uint8_t> balance_on{0};
    std::atomic<uint8_t> torque_off{0};
    std::atomic<bool> stop_sent{false};
    uint64_t link_quiet_until_ns = 0;  // 只由 CAN 线程访问。
    std::atomic<uint32_t> sample_mask{0};
    std::atomic<uint32_t> sample_gen{0};
    std::atomic<uint64_t> can_hb_ns{0};
    std::atomic<uint64_t> wheel_hb_ns{0};
    std::atomic<uint64_t> drive_t0_ns{0};
    std::atomic<uint64_t> cmd_ready_ns{0};
    std::atomic<uint32_t> tx_fail{0};
    std::atomic<uint32_t> late_can{0};
    std::atomic<uint32_t> late_wheel{0};
    std::atomic<uint32_t> late_body{0};
    std::atomic<uint32_t> can_us{0};
    std::atomic<uint32_t> wheel_us{0};
    std::atomic<uint32_t> cmd_l_bits{0};
    std::atomic<uint32_t> cmd_r_bits{0};
    std::atomic<uint32_t> height_bits{0};
    std::atomic<uint32_t> roll_bits{0};
    std::atomic<uint32_t> lean_bits{0};
    std::atomic<uint32_t> hip_bits{0};
    std::atomic<uint32_t> pitch_rate_bits{0};
    std::atomic<uint32_t> pitch_speed_bits{0};
    std::atomic<uint32_t> pitch_response_bits{0};
    std::atomic<uint32_t> pitch_brake_bits{0};
    std::atomic<uint32_t> wheel_accel_bits{0};
    std::atomic<bool> pitch_ready{false};
    std::atomic<bool> pitch_valid{false};
    std::atomic<bool> pitch_accel_used{false};
    std::atomic<PitchMode> pitch_mode{PitchMode::Off};
    std::atomic<uint64_t> pitch_hb_ns{0};
    std::atomic<uint32_t> bus_v_bits{0};     // 12 号 0x0F 母线电压
    std::atomic<uint32_t> batt_pct_bits{0};  // 19.2~25.2V → 0~100%
    std::atomic<int> hip_frozen{0};
    std::atomic<int> lean_dir{0};
    std::atomic<int> fifo_can{0};
    std::atomic<int> fifo_wheel{0};
    std::atomic<int> fifo_body{0};
    std::atomic<int> fifo_imu{0};
    std::atomic<int> fifo_pad{0};
    std::atomic<int> fifo_wd{0};

    LaserGpio laser;
    int laser_btn = 15;
    std::atomic<uint8_t> laser_want{0};
};

uint64_t mono_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

double mono_s() { return static_cast<double>(mono_ns()) * 1e-9; }

bool age_exceeds(uint64_t now, uint64_t stamp, uint64_t limit_ns) {
    return stamp != 0 && now >= stamp && now - stamp > limit_ns;
}

bool iface_up(const std::string& iface) {
    std::string path = "/sys/class/net/" + iface + "/flags";
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    unsigned flags = 0;
    int n = std::fscanf(f, "%x", &flags);
    std::fclose(f);
    return n == 1 && (flags & 1u) != 0;
}

void add_ns(timespec& t, uint64_t ns) {
    t.tv_sec += static_cast<time_t>(ns / 1000000000ull);
    t.tv_nsec += static_cast<long>(ns % 1000000000ull);
    if (t.tv_nsec >= 1000000000L) {
        t.tv_nsec -= 1000000000L;
        t.tv_sec += 1;
    }
}

void pace(timespec& next, uint64_t period_ns, std::atomic<uint32_t>* late) {
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
    add_ns(next, period_ns);
    uint64_t now = mono_ns();
    uint64_t nxt = static_cast<uint64_t>(next.tv_sec) * 1000000000ull + static_cast<uint64_t>(next.tv_nsec);
    if (now > nxt) {
        if (late) late->fetch_add(1, std::memory_order_relaxed);
        if (now > nxt + period_ns) {
            clock_gettime(CLOCK_MONOTONIC, &next);
            add_ns(next, period_ns);
        }
    }
}

bool set_fifo(int prio) {
    int maxp = sched_get_priority_max(SCHED_FIFO);
    int minp = sched_get_priority_min(SCHED_FIFO);
    if (maxp > 0 && prio > maxp) prio = maxp;
    if (minp > 0 && prio < minp) prio = minp;
    sched_param sp{};
    sp.sched_priority = prio;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) return true;
    int policy = 0;
    if (pthread_getschedparam(pthread_self(), &policy, &sp) == 0 && policy == SCHED_FIFO) return true;
    return false;
}

void store_f(std::atomic<uint32_t>& dst, float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    dst.store(u, std::memory_order_relaxed);
}

float load_f(const std::atomic<uint32_t>& src) {
    uint32_t u = src.load(std::memory_order_relaxed);
    float v = 0;
    std::memcpy(&v, &u, sizeof(v));
    return v;
}

bool is_wheel(int id) { return id == 1 || id == 6; }
bool is_lift(int id) { return id == 2 || id == 3 || id == 7 || id == 8; }
uint32_t bit(int id) { return 1u << id; }

std::string mask_text(uint32_t mask) {
    std::string s;
    for (int id = 1; id <= 15; ++id) {
        if (!(mask & bit(id))) continue;
        if (!s.empty()) s += ",";
        s += std::to_string(id);
    }
    return s.empty() ? "无" : s;
}

PadSnap copy_pad(State* s) {
    Lock lk(s->mu_pad);
    return s->pad;
}

Feedback copy_fb(State* s, int id) {
    Lock lk(s->mu_fb);
    if (id < 0 || id >= 16) return {};
    return s->fb[id];
}

ImuSnap copy_imu(State* s) {
    Lock lk(s->mu_imu);
    return s->imu_snap;
}

ShowCmd copy_show(State* s) {
    Lock lk(s->mu_show);
    return s->show;
}

bool show_live(const State* s, const ShowCmd& cmd) {
    return cmd.epoch == s->show_epoch.load() && cmd.t_ns != 0 && !age_exceeds(mono_ns(), cmd.t_ns, 300000000ull);
}

bool is_wheel(int id);
uint32_t bit(int id);

void put_deg(State* s, int id, float deg, float vel, float tq) {
    if (id < 1 || id > 15 || !(s->online & bit(id)) || is_wheel(id)) return;
    Slot sl;
    sl.kind = 1;
    sl.pos = deg2rad(deg);
    sl.vel = vel;
    sl.tq = tq;
    s->slot[id] = sl;
}

bool start_thread(pthread_t& thread, void* (*fn)(void*), void* arg, const char* name) {
    int rc = pthread_create(&thread, nullptr, fn, arg);
    if (rc != 0) return false;
    pthread_setname_np(thread, name);
    return true;
}

bool hard_stop(State* s) {
    if (g_sig < 2) return false;
    s->estop.store(1);
    s->phase.store(PhStop);
    timespec ts{0, 80000000};
    nanosleep(&ts, nullptr);
    return true;
}

bool wait_for(State* s, double seconds) {
    double end = mono_s() + seconds;
    while (mono_s() < end) {
        if (hard_stop(s)) return false;
        timespec ts{0, 20000000};
        nanosleep(&ts, nullptr);
    }
    return true;
}

void ingest(State* s, CanLinkWatch& link_watch) {
    if (!s->bus) return;
    for (int n = 0; n < 48; ++n) {
        Frame frame;
        if (!s->bus->poll(frame, 0)) return;
        if (frame.id <= 0 || frame.id >= 16) continue;
        DecodeResult dec;
        const uint64_t now = mono_ns();
        {
            Lock lk(s->mu_fb);
            dec = decode_feedback(s->fb[frame.id], frame.data, frame.dlc, now);
        }
        if (dec.position) {
            const uint32_t motor = bit(frame.id);
            if (s->online & motor) link_watch.observe_position(now);
            // 采样期间按有效位置回包销掉该电机，丢一帧还能继续查。
            if (s->sample_mask.load() & motor) s->sample_mask.fetch_and(~motor);
        }
    }
}

bool pose_interrupted(State* s, uint32_t phase, uint32_t b_edge) {
    return g_sig != 0 || s->phase.load() != phase || copy_pad(s).edge_b != b_edge;
}

bool wait_pose(State* s, uint32_t phase, uint32_t b_edge, double seconds) {
    const double end = mono_s() + seconds;
    while (mono_s() < end) {
        if (pose_interrupted(s, phase, b_edge)) return false;
        const timespec ts{0, 10000000};
        nanosleep(&ts, nullptr);
    }
    return !pose_interrupted(s, phase, b_edge);
}

bool sample_motors(State* s, uint32_t mask, int timeout_ms, uint32_t b_edge, uint32_t phase = PhWait) {
    mask &= s->online;
    if (mask == 0) return true;
    s->sample_mask.store(0);
    s->sample_gen.fetch_add(1);
    s->sample_mask.store(mask);
    double end = mono_s() + timeout_ms / 1000.0;
    while (s->sample_mask.load() != 0) {
        if (pose_interrupted(s, phase, b_edge)) {
            s->sample_mask.store(0);
            return false;
        }
        if (mono_s() >= end) break;
        timespec ts{0, 10000000};
        nanosleep(&ts, nullptr);
    }
    uint32_t left = s->sample_mask.load();
    // 超时必须清掉，否则 CAN 线程会一直按 mask 狂发 0x0E，把 PCAN-USB 灌死。
    s->sample_mask.store(0);
    if (left) std::fprintf(stderr, "这些关节没有读到角度: %s\n", mask_text(left).c_str());
    return left == 0;
}

void* pad_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    s->fifo_pad.store(set_fifo(20) ? 1 : -1);
    int fd = -1;
    bool xbox = false;
    float axis[8]{};
    bool seen[8]{};
    bool buttons[16]{};
    int spin_axis = 2, height_axis = 3, lt_axis = 5, rt_axis = 4;
    bool last_rt = false;
    const bool side_configured = !s->args.lateral_right_clip.empty();
    uint32_t edge_b = 0;
    uint32_t edge_y = 0;
    uint32_t edge_clip = 0;
    bool last_clip_chord = false;
    bool clip_chord_armed = false;
    char path[64]{};
    double next_open = 0;
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, 4000000);
    const int laser_btn = s->laser_btn;
    bool last_m1 = false;
    auto publish = [&](bool connected) {
        float fwd = connected ? axis[1] : 0.f;
        float turn = connected ? axis[0] : 0.f;
        float spin = connected ? axis[spin_axis] : 0.f;
        float height = connected ? -axis[height_axis] : 0.f;
        bool lt = connected && ((!xbox && buttons[6]) || (seen[lt_axis] && axis[lt_axis] > 0.3f));
        bool bogus = connected && sticks_bogus(fwd, turn, spin);
        last_rt = connected && !bogus && lateral_rt(!xbox && buttons[9], seen[rt_axis], axis[rt_axis], last_rt);
        bool m1 = connected && laser_btn >= 0 && laser_btn < 16 && buttons[laser_btn];
        PadSnap snap;
        std::memcpy(snap.axis, axis, sizeof(axis));
        snap.connected = connected;
        snap.xbox = xbox;
        snap.bogus = bogus;
        snap.side_mode = side_configured && last_rt;
        snap.y_held = connected && buttons[xbox ? 3 : 4];
        snap.lb_held = connected && buttons[xbox ? 4 : 6];
        snap.m1_held = m1;
        snap.edge_b = edge_b;
        snap.edge_y = edge_y;
        const bool clip_chord = connected && !bogus && snap.side_mode && axis[6] >= 0.5f;
        if (!clip_chord) clip_chord_armed = connected && !bogus;
        else if (clip_chord_armed && !last_clip_chord) ++edge_clip;
        last_clip_chord = clip_chord;
        snap.edge_clip = edge_clip;
        std::snprintf(snap.path, sizeof(snap.path), "%s", path);
        if (bogus || !connected) {
            snap.fwd = snap.turn = snap.spin = snap.height = 0;
            snap.gear = 0;
            snap.lt = false;
            snap.m1_held = false;
            m1 = false;
        } else {
            snap.fwd = fwd;
            snap.turn = turn;
            snap.spin = spin;
            snap.height = manual_height_axis(height, snap.side_mode);
            snap.lt = lt;
            snap.gear = lt ? 1 : 0;
        }
        {
            Lock lk(s->mu_pad);
            s->pad = snap;
        }
        s->laser_want.store(m1 ? 1 : 0);
        s->laser.set(m1);
        if (m1 != last_m1) {
            last_m1 = m1;
            std::printf("%s\n", m1 ? "M1：激光开" : "M1：激光关");
        }
        uint32_t ph = s->phase.load();
        bool live = ph == PhDrive || ph == PhLateral || ph == PhSlew || ph == PhSettle;
        if (connected && buttons[1] && live) s->estop.store(1);
    };
    auto drop = [&]() {
        if (fd >= 0) ::close(fd);
        fd = -1;
        std::memset(buttons, 0, sizeof(buttons));
        std::memset(seen, 0, sizeof(seen));
        std::memset(axis, 0, sizeof(axis));
        last_clip_chord = false;
        clip_chord_armed = false;
        path[0] = 0;
        publish(false);
    };
    while (s->phase.load() != PhExit) {
        if (fd < 0 && mono_s() >= next_open) {
            next_open = mono_s() + 1.0;
            const char* paths[] = {"/dev/input/js0", "/dev/input/js1", "/dev/input/js2", "/dev/input/js3"};
            for (const char* p : paths) {
                int opened = ::open(p, O_RDONLY | O_NONBLOCK);
                if (opened < 0) continue;
                fd = opened;
                std::snprintf(path, sizeof(path), "%s", p);
                const char* base = std::strrchr(path, '/');
                base = base ? base + 1 : path;
                std::string name_path = std::string("/sys/class/input/") + base + "/device/name";
                xbox = false;
                if (FILE* f = std::fopen(name_path.c_str(), "r")) {
                    char name[128]{};
                    if (std::fgets(name, sizeof(name), f)) {
                        for (char* c = name; *c; ++c)
                            if (*c >= 'A' && *c <= 'Z') *c = static_cast<char>(*c - 'A' + 'a');
                        xbox = std::strstr(name, "xbox") || std::strstr(name, "x-box");
                    }
                    std::fclose(f);
                }
                std::memset(buttons, 0, sizeof(buttons));
                std::memset(seen, 0, sizeof(seen));
                std::memset(axis, 0, sizeof(axis));
                std::array<uint8_t, ABS_CNT> codes{};
                codes.fill(0xff);
                ::ioctl(fd, JSIOCGAXMAP, codes.data());
                const auto axis_for = [&](uint8_t code, int fallback) {
                    constexpr int count = 8;  // PadSnap only stores the first eight joystick axes.
                    const auto pos = std::find(codes.begin(), codes.begin() + count, code);
                    return pos == codes.begin() + count ? fallback : static_cast<int>(pos - codes.begin());
                };
                spin_axis = axis_for(xbox ? ABS_RX : ABS_Z, xbox ? 3 : 2);
                height_axis = axis_for(xbox ? ABS_RY : ABS_RZ, xbox ? 4 : 3);
                lt_axis = axis_for(xbox ? ABS_Z : ABS_BRAKE, xbox ? 2 : 5);
                rt_axis = axis_for(xbox ? ABS_RZ : ABS_GAS, xbox ? 5 : 4);
                axis[lt_axis] = axis[rt_axis] = -1.f;
                break;
            }
        }
        if (fd >= 0) {
            while (true) {
                js_event ev{};
                ssize_t n = ::read(fd, &ev, sizeof(ev));
                if (n == static_cast<ssize_t>(sizeof(ev))) {
                    bool init = ev.type & JS_EVENT_INIT;
                    uint8_t kind = ev.type & ~JS_EVENT_INIT;
                    if (kind == JS_EVENT_AXIS && ev.number < 8) {
                        axis[ev.number] = std::clamp(ev.value / 32767.f, -1.f, 1.f);
                        seen[ev.number] = true;
                    } else if (kind == JS_EVENT_BUTTON && ev.number < 16) {
                        const bool was_down = buttons[ev.number];
                        buttons[ev.number] = ev.value != 0;
                        if (!init && ev.value == 1) {
                            bool bogus = sticks_bogus(axis[1], axis[0], axis[spin_axis]);
                            if (ev.number == 1 && !was_down) edge_b++;
                            if (!bogus && ((xbox && ev.number == 3) || (!xbox && ev.number == 4))) edge_y++;
                        }
                    }
                    continue;
                }
                if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
                drop();
                next_open = mono_s() + 0.5;
                break;
            }
        }
        publish(fd >= 0);
        pace(next, 4000000, nullptr);
    }
    if (fd >= 0) ::close(fd);
    return nullptr;
}

void* imu_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    s->fifo_imu.store(set_fifo(30) ? 1 : -1);
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, 5000000);
    while (s->phase.load() != PhExit) {
        if (s->imu) {
            auto sample = s->imu->read_raw();
            const auto projected = s->imu->project_gravity(sample);
            const uint64_t stamp = mono_ns();
            Lock lk(s->mu_imu);
            if (sample.ok) {
                std::memcpy(s->imu_snap.gyro, sample.gyro, sizeof(sample.gyro));
                std::memcpy(s->imu_snap.grav, sample.gravity, sizeof(sample.gravity));
                std::memcpy(s->imu_snap.projected, projected.gravity, sizeof(projected.gravity));
                s->imu_snap.accel_m_s2 = sample.accel_m_s2;
                s->imu_snap.stamp_ns = stamp;
                s->imu_snap.ok = true;
            } else {
                s->imu_snap.ok = false;
            }
        }
        pace(next, 5000000, nullptr);
    }
    return nullptr;
}

void publish_idle_body(State* s) {
    Lock lk(s->mu_cmd);
    for (int id = 1; id <= 15; ++id) {
        if (is_wheel(id)) continue;
        s->slot[id] = {};
    }
}

void* body_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    const PitchLqr lqr = PitchLqr::design(s->body_period_ns * 1e-9);
    if (lqr.valid) {
        std::printf("Pitch LQR：角度增益 %.3f，角速度增益 %.3f s。\n", lqr.k_angle, lqr.k_rate);
    } else {
        std::fprintf(stderr, "Pitch LQR 增益求解失败，自平衡不可启用。\n");
    }
    s->fifo_body.store(set_fifo(40) ? 1 : -1);
    PitchObserver observer;
    PitchDriveGuard guard;
    float hip = 0;
    float height_u = 0;
    float roll_u = 0;
    float prev_wheel_speed = 0;
    uint64_t prev_wheel_sample = 0;
    bool holding = false;
    uint64_t prev = mono_ns();
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, s->body_period_ns);
    while (s->phase.load() != PhExit) {
        uint64_t now = mono_ns();
        float dt = std::clamp(static_cast<float>(now - prev) * 1e-9f, 0.001f, 0.05f);
        prev = now;
        uint32_t ph = s->phase.load();
        if (ph != PhDrive) {
            observer = {};
            guard = {};
            hip = 0;
            prev_wheel_sample = 0;
            s->pitch_ready.store(false);
            s->pitch_mode.store(PitchMode::Off);
            s->pitch_hb_ns.store(0);
            s->hip_frozen.store(0);
        }
        if (ph == PhWait || ph == PhStop || ph == PhBoot) {
            if (holding) publish_idle_body(s);
            holding = false;
            if (ph == PhWait) {
                height_u = 0;
                roll_u = 0;
            }
        } else if (ph == PhSettle) {
            // CAN 线程直接执行过渡；为接下来的驾驶准备稳定的终点指令。
            holding = true;
            Job job;
            {
                Lock lk(s->mu_job);
                job = s->job;
            }
            Lock lk(s->mu_cmd);
            for (int id = 1; id <= 15; ++id) {
                if (!(job.mask & bit(id)) || is_wheel(id)) continue;
                Slot sl;
                sl.kind = 1;
                sl.pos = deg2rad(job.goal_deg[id]);
                sl.vel = job.vel;
                sl.tq = job.torque;
                s->slot[id] = sl;
            }
        } else if (ph == PhDrive) {
            holding = true;
            PadSnap pad = copy_pad(s);
            ImuSnap imu = copy_imu(s);
            const bool skill = s->getup_on.load() || s->roll_on.load();
            if (skill) observer = {};
            const auto fl = copy_fb(s, s->left_id), fr = copy_fb(s, s->right_id);
            const uint64_t sense_ns = mono_ns();  // 快照可能刚在本拍开始后刷新。
            const uint64_t pair_ns = std::min(fl.t_pos_ns, fr.t_pos_ns);
            float wheel_accel = std::fabs(load_f(s->wheel_accel_bits));
            if (pair_ns > prev_wheel_sample && !age_exceeds(sense_ns, pair_ns, 200000000ull)) {
                const float speed = 0.5f * (fl.velocity * wheel_sign(s->left_id) +
                                            fr.velocity * wheel_sign(s->right_id));
                const uint64_t gap = pair_ns - prev_wheel_sample;
                if (prev_wheel_sample && gap >= 40000000ull && gap <= 200000000ull) {
                    wheel_accel = std::max(wheel_accel, std::fabs(speed - prev_wheel_speed) / (gap * 1e-9f));
                }
                prev_wheel_speed = speed;
                prev_wheel_sample = pair_ns;
            }
            const auto pitch = observer.update(imu, sense_ns, wheel_accel);
            const bool enabled = s->balance_on.load() && !skill;
            float speed_scale = skill ? 1.f : guard.update(enabled, pitch);
            const bool active = enabled && guard.mode == PitchMode::Active;
            const float response_scale = active ? pitch_wheel_response_scale(pitch) : 0.f;
            const float brake_scale = active ? pitch_forward_brake_scale(pitch) : 1.f;
            const bool correct = enabled && pitch.valid && pitch.upright && guard.mode != PitchMode::ImuLost;
            const float target_hip = correct ? lqr.command(pitch.pitch, pitch.rate, s->args.balance_flip) : 0.f;
            const float hip_limit = (enabled || hip != 0.f) ? s->args.hip_torque : s->args.torque;
            bool torque_limited = false;
            if (correct) {
                for (int id : {3, 8}) {
                    const auto fb = copy_fb(s, id);
                    if (fb.t_pos_ns && !age_exceeds(sense_ns, fb.t_pos_ns, 200000000ull) &&
                        std::fabs(fb.torque) >= 0.85f * hip_limit) torque_limited = true;
                }
            }
            const float max_hip = deg2rad(s->args.balance_max);
            const float next_hip = pitch_hip_step(hip, target_hip, max_hip, dt, torque_limited);
            const bool frozen = torque_limited && next_hip == hip && hip * target_hip > 0.f &&
                                std::min(max_hip, std::fabs(target_hip)) > std::fabs(hip);
            hip = skill ? 0.f : next_hip;
            if (active && (frozen || std::fabs(target_hip) > max_hip)) speed_scale = std::min(speed_scale, 0.5f);
            if (s->lift_ok && pad.connected && !pad.bogus) {
                height_u = std::clamp(height_u + deadzone(pad.height) * s->args.height_rate * dt, 0.f, 1.f);
            }
            float hat = pad.connected ? pad.axis[6] : 0.f;
            int dir = 0;
            if (pad.connected && !pad.bogus) {
                if (hat >= 0.5f) dir = 1;
                else if (hat <= -0.5f) dir = -1;
            }
            // RT + 方向键右留给右移片段，不再叠侧倾。
            if (pad.side_mode && dir > 0) dir = 0;
            float scale = pad.lt ? 1.f : 0.5f;
            float span = 1.f;
            for (int id : {4, 9}) {
                float base = s->stand.has(id) ? s->stand.deg[id] : 0.f;
                float goal = s->lean_r.has(id) ? s->lean_r.deg[id] : 20.f;
                span = std::max(span, std::fabs(goal - base));
            }
            roll_u = ramp(roll_u, static_cast<float>(dir) * scale, kRollRateDegS / span, dt);
            float lean_a = std::fabs(roll_u);
            const Pose& lean = roll_u >= 0.f ? s->lean_r : s->lean_l;
            ShowCmd show = copy_show(s);
            {
                Lock lk(s->mu_cmd);
                for (int id = 1; id <= 15; ++id) {
                    if (!(s->online & bit(id)) || is_wheel(id) || !s->stand.has(id)) continue;
                    float deg = s->stand.deg[id];
                    if (is_lift(id) && s->lift_ok && s->extended.has(id)) {
                        deg = s->stand.deg[id] + (s->extended.deg[id] - s->stand.deg[id]) * height_u;
                    }
                    if (lean_a > 0.02f && lean.has(id)) deg += (lean.deg[id] - deg) * lean_a;
                    if (id == 8) deg += rad2deg(hip);
                    if (id == 3) deg -= rad2deg(hip);
                    Slot sl;
                    sl.kind = 1;
                    sl.pos = deg2rad(deg);
                    sl.vel = 6.f;
                    sl.tq = (id == 3 || id == 8) ? hip_limit : s->args.torque;
                    sl.pitch_lqr = (id == 3 || id == 8) && !skill && (enabled || hip != 0.f);
                    s->slot[id] = sl;
                }
                if (show_live(s, show)) {
                    if (show.mask != 0) {
                        for (int id = 1; id <= 15; ++id) {
                            if (!(show.mask & bit(id))) continue;
                            put_deg(s, id, show.deg[id], show.vel[id], show.tq[id]);
                        }
                    } else if (show.neck && !s->getup_on.load()) {
                        put_deg(s, 11, show.n11, show.nvel, show.ntq);
                        put_deg(s, 12, show.n12, show.nvel, show.ntq);
                    }
                }
                if (s->getup_on.load() && !s->roll_on.load()) {
                    const GetupGoal& goal = s->getup_goal;
                    float vel = goal.cmd_vel > 0.1f ? goal.cmd_vel : 15.708f;
                    for (int id = 1; id <= 15; ++id) {
                        if (goal.tq[id] <= 0.f) continue;
                        put_deg(s, id, goal.deg[id], vel, goal.tq[id]);
                    }
                }
                if (s->roll_on.load()) {
                    const RollGoal& goal = s->roll_goal;
                    float vel = goal.cmd_vel > 0.1f ? goal.cmd_vel : 6.f;
                    for (int id = 1; id <= 15; ++id) {
                        if (goal.tq[id] <= 0.f) continue;
                        put_deg(s, id, goal.deg[id], vel, goal.tq[id]);
                    }
                }
            }
            store_f(s->height_bits, height_u);
            store_f(s->roll_bits, roll_u);
            store_f(s->lean_bits, rad2deg(pitch.pitch));
            store_f(s->pitch_rate_bits, rad2deg(pitch.rate));
            store_f(s->hip_bits, rad2deg(hip));
            store_f(s->pitch_speed_bits, speed_scale);
            store_f(s->pitch_response_bits, response_scale);
            store_f(s->pitch_brake_bits, brake_scale);
            s->pitch_ready.store(lqr.valid && !skill && pitch_can_arm(pitch));
            s->pitch_valid.store(!skill && pitch.valid);
            s->pitch_accel_used.store(pitch.using_accel);
            s->pitch_mode.store(skill ? PitchMode::Off : guard.mode);
            s->pitch_hb_ns.store(sense_ns);
            s->hip_frozen.store(frozen ? 1 : 0);
            s->lean_dir.store(dir);
        }
        pace(next, s->body_period_ns, &s->late_body);
    }
    return nullptr;
}

void* wheel_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    s->fifo_wheel.store(set_fifo(50) ? 1 : -1);
    WheelRamp left, right;
    uint64_t prev = mono_ns();
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, s->can_period_ns);
    while (s->phase.load() != PhExit) {
        uint64_t t0 = mono_ns();
        float dt = std::clamp(static_cast<float>(t0 - prev) * 1e-9f, 0.001f, 0.05f);
        prev = t0;
        s->wheel_hb_ns.store(t0, std::memory_order_relaxed);
        uint32_t ph = s->phase.load();
        bool estop = s->estop.load() != 0;
        PadSnap pad = copy_pad(s);
        const bool balanced = s->balance_on.load() && !s->getup_on.load() && !s->roll_on.load();
        const bool run = ph == PhDrive && !estop && (pad.connected || balanced);
        float common_accel = 0.f;
        if (!run) {
            left = right = {};
        } else {
            float scale = pad.gear ? 1.f : 0.5f;
            float cap = s->args.vmax * scale;
            // 配置横移后横轴仅用于触发策略；即使模型缺失或回中前也不能回退成自转。
            const float spin = s->args.lateral_right_clip.empty() ? pad.spin : 0.f;
            WheelPair tgt = wheel_targets(pad.fwd, pad.turn, spin, cap, s->args.turn * scale, s->args.spin * scale);
            ShowCmd show = copy_show(s);
            const bool show_lock = show_live(s, show) && show.lock_wheels;
            if (show_lock) tgt.left = tgt.right = 0;
            if (s->getup_on.load()) tgt.left = tgt.right = 0;
            const uint64_t drive_t0 = s->drive_t0_ns.load();
            if (t0 < drive_t0 || t0 - drive_t0 < static_cast<uint64_t>(kSpeedArmS * 1e9f)) tgt.left = tgt.right = 0;
            PitchWheelProfile response{s->args.accel, s->args.smooth, false};
            float brake_scale = 1.f;
            if (balanced) {
                const uint64_t pitch_hb = s->pitch_hb_ns.load();
                const bool ready = pitch_hb != 0 && !age_exceeds(t0, pitch_hb, 100000000ull) &&
                                   s->pitch_mode.load() == PitchMode::Active;
                const float speed_scale = ready ? load_f(s->pitch_speed_bits) : 0.f;
                const bool valid_input = pad.connected && !pad.bogus && !show_lock;
                if (ready && valid_input) brake_scale = load_f(s->pitch_brake_bits);
                tgt.left *= speed_scale;
                tgt.right *= speed_scale;
                // 直立且不限速时和普通轮行同一斜坡/低通；姿态、髋饱和或输入异常时沿用保护斜坡。
                const float authority = ready && valid_input && speed_scale == 1.f
                                            ? load_f(s->pitch_response_bits)
                                            : 0.f;
                response = pitch_wheel_profile(s->args.accel, s->args.balance_accel.value_or(s->args.accel),
                                               s->args.smooth, authority);
            }
            const float prev_l = left.speed, prev_r = right.speed;
            left.update(tgt.left, pitch_wheel_accel_limit(response.accel, prev_l, tgt.left, brake_scale),
                        response.smooth, dt, response.limit_output);
            right.update(tgt.right, pitch_wheel_accel_limit(response.accel, prev_r, tgt.right, brake_scale),
                         response.smooth, dt, response.limit_output);
            common_accel = 0.5f * ((left.speed - prev_l) + (right.speed - prev_r)) / dt;
        }
        auto set_wheel = [&](int id, float spd) {
            Slot sl;
            sl.kind = 2;
            sl.vel = spd * wheel_sign(id);
            return sl;
        };
        {
            Lock lk(s->mu_cmd);
            s->slot[s->left_id] = set_wheel(s->left_id, left.speed);
            s->slot[s->right_id] = set_wheel(s->right_id, right.speed);
        }
        store_f(s->cmd_l_bits, left.speed);
        store_f(s->cmd_r_bits, right.speed);
        store_f(s->wheel_accel_bits, common_accel);
        s->wheel_us.store(static_cast<uint32_t>(mono_ns() - t0), std::memory_order_relaxed);
        pace(next, s->can_period_ns, &s->late_wheel);
    }
    return nullptr;
}

uint32_t scan_bus(Bus& bus, int begin, int end, Feedback* fb);
bool pose_ready(const State& s);

void recover_bus(State* s, const char* reason) {
    std::fprintf(stderr, "CAN 保护：%s，尝试卸力并重连 %s。\n", reason, s->args.iface.c_str());
    {
        Lock lk(s->mu_cmd);
        s->roll_goal = {};
        s->getup_goal = {};
        for (int id = 1; id <= 15; ++id) s->slot[id] = {};
    }
    s->roll_on.store(0);
    s->getup_on.store(0);
    s->balance_on.store(0);
    s->torque_off.store(1);
    s->sample_mask.store(0);
    s->phase.store(PhWait);
    s->show_epoch.fetch_add(1);
    // 停转只发一轮，避免 4×12 的 TX_STOP 把 PCAN TX 缓冲打爆。
    if (s->bus && s->bus->ok()) {
        for (int id = 1; id <= 12; ++id) s->bus->send_stop(id);
        ::usleep(20000);
    }
    s->bus.reset();
    // PCAN-USB 常出现口还 UP、但 RX 已卡死；强制 down/up 清掉。
    bring_up_can(s->args.iface, s->args.config);
    for (int attempt = 0; attempt < 2 && g_sig == 0; ++attempt) {
        s->can_hb_ns.store(mono_ns(), std::memory_order_relaxed);
        if (!iface_up(s->args.iface)) bring_up_can(s->args.iface, s->args.config);
        auto bus = open_motor_bus(s->args);
        if (!bus->ok()) {
            std::fprintf(stderr, "重连失败：%s\n", bus->error().c_str());
            if (!wait_for(s, 0.4)) break;
            continue;
        }
        Feedback found_fb[16]{};
        uint32_t found = scan_bus(*bus, s->cfg.start_id, s->cfg.end_id, found_fb);
        s->online = found;
        if (!pose_ready(*s)) {
            std::fprintf(stderr, "重连后关节还没齐（在线 %s）。\n", mask_text(found).c_str());
            if (!wait_for(s, 0.5)) break;
            continue;
        }
        for (int id = 1; id <= 15; ++id) {
            if (!(found & bit(id))) continue;
            Lock lk(s->mu_fb);
            s->fb[id] = found_fb[id];
        }
        s->bus = std::move(bus);
        s->link_quiet_until_ns = mono_ns() + 5000000000ull;
        s->cmd_ready_ns.store(mono_ns() + static_cast<uint64_t>(kBootArmS * 1e9f));
        s->can_hb_ns.store(mono_ns(), std::memory_order_relaxed);
        std::printf("关节已重连，在线 %s。已卸力，再等 %.0f 秒后长按 Y 进入。\n", mask_text(found).c_str(),
                    kBootArmS);
        return;
    }
    s->link_quiet_until_ns = mono_ns() + 5000000000ull;
    s->can_hb_ns.store(mono_ns(), std::memory_order_relaxed);
    std::fprintf(stderr, "这次没接上，五秒后再试。\n");
}


// ---------------------------------------------------------------------------
// 位置保持防堵转（yaw 5/10 这类"够不到就别硬顶"的关节）
//   1) 3 度死区：保持阶段若目标与实测相差 < 3 度，直接把目标设成实测角度，
//      消掉常驻位置误差，电机内部环路不再持续出扭矩；
//   2) 有连续的位置反馈，偏差同向且持续 >= 3 度，实测 0.9 s 未明显移动才判定；
//   3) 堵转后：扭矩上限降到 35%，并按 0.4 s 通 / 0.6 s 断的占空比输出，
//      断开段目标=当前角度、扭矩 10%，只做阻尼不顶。
// 只作用于身体关节（轮子不走这里）。
// ---------------------------------------------------------------------------
namespace {

constexpr float kStallTorqueScale = 0.35f;
constexpr float kStallHoldTorqueScale = 0.10f;
constexpr uint64_t kPulsePeriodNs = 1000000000ull;
constexpr uint64_t kPulseOnNs = 400000000ull;

}  // namespace

bool send_body_position(State* s, HoldGuard& guard, int id, float target_rad, float vel, float tq, bool holding) {
    if (id < 1 || id > 15) return false;
    Feedback fb;
    {
        Lock lk(s->mu_fb);
        fb = s->fb[id];
    }
    const uint64_t now = mono_ns();
    const uint64_t prev_stall_ns = guard.stall_since_ns;
    const auto result = guard.update(target_rad, fb.position, fb.t_pos_ns, now);

    float cmd = target_rad;
    float cmd_tq = tq;

    if (prev_stall_ns && result != HoldResult::Stalled && result != HoldResult::NoPosition) {
        std::printf("关节 %d 已退出堵转保护，恢复正常力矩。\n", id);
    }
    if (holding && result == HoldResult::WithinDeadband) {
        cmd = fb.position;
    } else if (result == HoldResult::Stalled) {
        if (!prev_stall_ns) {
            std::printf("关节 %d 堵转保护：连续 0.9 s 偏差超限且未明显移动（当前差 %.1f 度），降扭并间断输出。\n",
                        id, static_cast<double>(rad2deg(target_rad - fb.position)));
        }
        const uint64_t phase = (now - guard.stall_since_ns) % kPulsePeriodNs;
        if (phase > kPulseOnNs) {
            cmd = fb.position;
            cmd_tq = tq * kStallHoldTorqueScale;
        } else {
            cmd_tq = tq * kStallTorqueScale;
        }
    }

    return s->bus->send_position(id, pos_to_int(cmd), vel, cmd_tq);
}

void* can_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    s->fifo_can.store(set_fifo(60) ? 1 : -1);
    int rr_stat = 1;
    int rr_cmd = 1;
    int rr_unload = 1;
    uint64_t last_wheel_q = 0;
    uint64_t last_wheel_cmd = 0;
    uint64_t last_volt_q = 0;
    uint64_t last_idle_diag_q = 0;
    uint64_t last_stop_burst_ns = 0;
    uint64_t next_bulk_pos_ns = 0;
    int stop_rounds_left = 0;
    uint32_t stop_pending = 0;
    std::array<HoldGuard, 16> guards{};
    CanLinkWatch link_watch;
    uint32_t previous_phase = PhBoot;
    LateralFrame lateral_cycle;
    bool lateral_zero_ok = false;
    unsigned lateral_query_wheel = 0;
    uint64_t next_lateral_wheel_ns = 0;
    constexpr uint64_t kVoltPeriodNs = 500000000ull;      // 12 号电压 2 Hz
    constexpr uint64_t kBulkPosPeriodNs = 20000000ull;   // 静态保持和策略命令不重复刷到 100 Hz
    struct Track {
        float deg = 0;
        uint64_t ns = 0;
        bool valid = false;
        float tq = 0;
        bool pitch_lqr = false;
    } track[16];
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, s->can_period_ns);
    auto fail = [&](bool ok) {
        if (!ok) s->tx_fail.fetch_add(1, std::memory_order_relaxed);
    };
    auto send_velocity = [&](int id, float motor_vel) {
        if (!s->bus->send_velocity(id, motor_vel)) return false;
        const auto stamp = mono_ns();
        Lock lk(s->mu_fb);
        s->wheel_sent[id == s->left_id ? 0 : 1] = {motor_vel * wheel_sign(id), stamp};
        return true;
    };
    auto send_zero_pair = [&]() {
        bool both = true;
        for (int id : {s->left_id, s->right_id}) {
            const bool sent = (s->online & bit(id)) && send_velocity(id, 0.f);
            fail(sent);
            both &= sent;
        }
        return both;
    };
    while (s->phase.load() != PhExit) {
        uint64_t t0 = mono_ns();
        if (!s->bus) {
            guards = {};
            next_bulk_pos_ns = 0;
            if (g_sig == 0 && t0 >= s->link_quiet_until_ns) recover_bus(s, "CAN 套接字未连接");
            s->can_hb_ns.store(mono_ns(), std::memory_order_relaxed);
            pace(next, s->can_period_ns, &s->late_can);
            continue;
        }
        // 先收帧再判定。PCAN 驱动内部可能刚完成重绑，恢复的首帧可清除旧的超时。
        ingest(s, link_watch);
        uint32_t ph = s->phase.load();
        const uint64_t now = mono_ns();
        const bool active = ph == PhDrive || ph == PhLateral || ph == PhSlew || ph == PhSettle || ph == PhUnload;
        const auto fault = link_watch.check(now, active && now >= s->link_quiet_until_ns,
                                            [&] { return iface_up(s->args.iface); });
        if (fault != CanLinkFault::None && g_sig == 0 && s->phase.load() == ph) {
            link_watch = {};
            recover_bus(s, fault == CanLinkFault::InterfaceDown ? "CAN 接口持续掉线" : "连续 9 秒没有有效位置回包");
            pace(next, s->can_period_ns, &s->late_can);
            continue;
        }
        // 用 CAN 的计划节拍分频，避免 100 Hz 下用实测间隔比较时因唤醒抖动漏掉整拍。
        const uint64_t slot_ns = static_cast<uint64_t>(next.tv_sec) * 1000000000ull +
                                 static_cast<uint64_t>(next.tv_nsec) - s->can_period_ns;
        if (ph != previous_phase) {
            guards = {};
            next_bulk_pos_ns = 0;
            stop_rounds_left = ph == PhStop ? 2 : 0;
            stop_pending = ph == PhStop ? s->online : 0;
            last_stop_burst_ns = 0;
            if (ph == PhUnload || ph == PhLateral || (previous_phase == PhLateral && ph != PhWait) ||
                (ph == PhStop && (previous_phase == PhDrive || previous_phase == PhSlew ||
                                  previous_phase == PhSettle || previous_phase == PhUnload))) {
                if (send_zero_pair() && ph == PhUnload) s->unload_brake_ns.store(mono_ns());
                last_wheel_cmd = slot_ns;
            }
            lateral_cycle = {};
            lateral_zero_ok = false;
            lateral_query_wheel = 0;
            next_lateral_wheel_ns = 0;
            previous_phase = ph;
        }
        const bool bulk_pos_due = slot_ns >= next_bulk_pos_ns;
        if (bulk_pos_due) next_bulk_pos_ns = slot_ns + kBulkPosPeriodNs;
        bool estop = s->estop.load() != 0;
        Slot slots[16];
        GetupGoal getup_goal;
        RollGoal roll_goal;
        LateralFrame lateral;
        {
            Lock lk(s->mu_cmd);
            std::memcpy(slots, s->slot, sizeof(slots));
            getup_goal = s->getup_goal;
            roll_goal = s->roll_goal;
            if (ph == PhLateral) lateral = s->lateral_frame;
        }
        if (ph == PhWait && bulk_pos_due) {
            ShowCmd show = copy_show(s);
            if (roll_goal.active) getup_goal = {};
            // 翻滚/起身：位置指令用 0x00（不回包）。若 0x1F+0x0E 全关节齐发，PCAN-USB 缓冲会爆，
            // 观测角冻住 → 策略以为已站直 → 动作僵住，随后整口掉线。
            if (roll_goal.active) {
                for (int id = 1; id <= 15; ++id) {
                    if (!(s->online & bit(id)) || is_wheel(id) || roll_goal.tq[id] <= 0.f) continue;
                    float deg = roll_goal.deg[id];
                    float vel = roll_goal.cmd_vel > 0.1f ? roll_goal.cmd_vel : 6.f;
                    if (s->bus->send_position(id, pos_to_int(deg2rad(deg)), vel, roll_goal.tq[id])) {
                        track[id].deg = deg;
                        track[id].ns = t0;
                        track[id].valid = true;
                    } else {
                        s->tx_fail.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            } else if (getup_goal.active) {
                float vel = getup_goal.cmd_vel > 0.1f ? getup_goal.cmd_vel : 15.708f;
                for (int id = 1; id <= 15; ++id) {
                    if (!(s->online & bit(id)) || is_wheel(id) || getup_goal.tq[id] <= 0.f) continue;
                    float deg = getup_goal.deg[id];
                    if (s->bus->send_position(id, pos_to_int(deg2rad(deg)), vel, getup_goal.tq[id])) {
                        track[id].deg = deg;
                        track[id].ns = t0;
                        track[id].valid = true;
                    } else {
                        s->tx_fail.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            }
            bool neck = show_live(s, show) && show.neck && show.mask == 0 && !getup_goal.active && !roll_goal.active;
            if (neck) {
                if (s->online & bit(11))
                    fail(s->bus->send_position(11, pos_to_int(deg2rad(show.n11)), show.nvel, show.ntq));
                if (s->online & bit(12))
                    fail(s->bus->send_position(12, pos_to_int(deg2rad(show.n12)), show.nvel, show.ntq));
            }
        } else if (ph == PhUnload) {
            if (!pose_interrupted(s, PhUnload, s->unload_b_edge.load())) {
                Job job;
                {
                    Lock lk(s->mu_job);
                    job = s->job;
                }
                const uint64_t elapsed = t0 >= job.t0_ns ? t0 - job.t0_ns : 0;
                const float fraction = pose_fraction(elapsed, job.duration);
                int budget = 4;
                for (int n = 0; n < 15 && budget > 0; ++n) {
                    const int id = rr_unload;
                    rr_unload = id % 15 + 1;
                    if (!(unload_body_mask(job.mask & s->online) & bit(id))) continue;
                    --budget;
                    const float deg = pose_angle(job.start_deg[id], job.goal_deg[id], fraction);
                    const float tq = id == 12 ? std::min(job.torque, 1.f) : job.torque;
                    fail(send_body_position(s, guards[id], id, deg2rad(deg), job.vel, tq, false));
                }
            }
        } else if (ph == PhSlew || (ph == PhSettle && bulk_pos_due)) {
            Job job;
            {
                Lock lk(s->mu_job);
                job = s->job;
            }
            // 同一个 100 Hz CAN 节拍取样并发送，避免两个线程同频却错过插值点。
            const uint64_t elapsed_ns = t0 >= job.t0_ns ? t0 - job.t0_ns : 0;
            const float fraction = ph == PhSettle ? 1.f : pose_fraction(elapsed_ns, job.duration);
            for (int id = 1; id <= 15; ++id) {
                if (!(job.mask & s->online & bit(id)) || is_wheel(id)) continue;
                const float deg = pose_angle(job.start_deg[id], job.goal_deg[id], fraction);
                if (send_body_position(s, guards[id], id, deg2rad(deg), job.vel, job.torque, ph == PhSettle)) {
                    track[id].deg = deg;
                    track[id].ns = t0;
                    track[id].valid = true;
                } else {
                    s->tx_fail.fetch_add(1, std::memory_order_relaxed);
                }
            }
        } else if (ph == PhLateral) {
            const auto pad = copy_pad(s);
            const bool valid = lateral_packet_valid(lateral.stamp, mono_ns(), lateral.b_edge, pad.edge_b,
                                                     g_sig || s->estop.load() || s->phase.load() != PhLateral);
            const bool held = lateral.clip
                                  ? (pad.connected && !pad.bogus)
                                  : lateral_stick_held(lateral.direction, pad.spin, pad.side_mode,
                                                       pad.connected && !pad.bogus);
            if (lateral.stamp && lateral.direction != 0 && (!valid || !held))
                s->lateral_hold_lost.store(true);
            const auto allowed = [&] {
                return lateral_policy_allowed(valid, held, s->lateral_hold_lost.load(), s->lateral_tx_failed.load());
            };
            const auto sent = [&](bool ok) {
                fail(ok);
                if (!ok) s->lateral_tx_failed.store(true);
                return ok;
            };
            const bool first_half = slot_ns >= next_lateral_wheel_ns;
            if (first_half) {
                // 两个 CAN 时隙使用同一份 50 Hz 策略帧；失能判定仍每 10 ms 取最新状态。
                lateral_cycle = lateral;
                if (lateral.running && allowed()) {
                    const bool wheels = sent((s->online & bit(6)) && send_velocity(6, lateral.wheel_left)) &&
                                        sent((s->online & bit(1)) && send_velocity(1, lateral.wheel_right));
                    lateral_zero_ok = wheels;
                    if (!wheels) send_zero_pair();
                } else {
                    lateral_zero_ok = send_zero_pair();
                    if (!lateral_zero_ok) s->lateral_tx_failed.store(true);
                }
                next_lateral_wheel_ns = slot_ns + kLateralFrameNs;
            }
            // 进入/退出的两组腿从下一组首拍同步，不能在后半拍重用已撤销的步态目标。
            const bool same_mode = lateral.direction == lateral_cycle.direction && lateral.running == lateral_cycle.running;
            if (lateral_zero_ok && valid && same_mode && lateral.send_pos && lateral_cycle.send_pos &&
                (lateral.direction == 0 || allowed())) {
                const int start = first_half ? 0 : 4;
                const float speed = lateral.clip ? 2.5f : (lateral.running ? kLateralLegSpeed : kLateralApproachSpeed);
                for (int i = start; i < start + 4; ++i) {
                    const int id = kLateralId[kLateralLegEntity[i]];
                    if (!sent(send_body_position(s, guards[id], id, lateral_cycle.pos[i], speed,
                                                 kLateralEffort, false))) break;
                }
                if (first_half) {
                    sent(send_body_position(s, guards[11], 11, lateral_cycle.head_pitch, speed,
                                            kLateralHeadEffort, false));
                    sent(send_body_position(s, guards[12], 12, lateral_cycle.neck, speed,
                                            kLateralHeadEffort, false));
                }
            }
        } else if (ph == PhDrive) {
            // 驾驶：身体最多每拍 4 路轮询，避免和轮速一起把 PCAN 灌满。
            int budget = 4;
            auto send_if_due = [&](int id) {
                const Slot& sl = slots[id];
                if (!(s->online & bit(id)) || is_wheel(id) || sl.kind != 1) return;
                const float deg = rad2deg(sl.pos);
                Track& tr = track[id];
                if (tr.valid && std::fabs(deg - tr.deg) < 0.05f && tr.tq == sl.tq &&
                    tr.pitch_lqr == sl.pitch_lqr && t0 - tr.ns < 100000000ull) return;
                --budget;
                // 髋保留堵转保护，但不能把 LQR 的小角度纠偏改写成当前角度。
                if (send_body_position(s, guards[id], id, sl.pos, sl.vel, sl.tq, !sl.pitch_lqr)) {
                    tr = {deg, t0, true, sl.tq, sl.pitch_lqr};
                } else {
                    s->tx_fail.fetch_add(1, std::memory_order_relaxed);
                }
            };
            const bool priority_hips = slots[3].pitch_lqr || slots[8].pitch_lqr ||
                                       track[3].pitch_lqr || track[8].pitch_lqr;
            if (priority_hips) {
                send_if_due(3);
                send_if_due(8);
            }
            for (int n = 0; n < 16 && budget > 0; ++n) {
                const int id = rr_cmd;
                rr_cmd = id % 15 + 1;
                if (priority_hips && (id == 3 || id == 8)) continue;
                send_if_due(id);
            }
        }
        const bool skill = roll_goal.active || getup_goal.active;
        bool wheels_quiet = ph == PhStop || ph == PhWait || ph == PhBoot ||
                            (s->torque_off.load() != 0 && ph != PhDrive && ph != PhUnload);
        auto send_wheel = [&](int id) {
            if (!(s->online & bit(id)) || wheels_quiet) return;
            const Slot& sl = slots[id];
            uint64_t wh = s->wheel_hb_ns.load(std::memory_order_relaxed);
            bool wheel_stale = age_exceeds(mono_ns(), wh, 150000000ull);
            float vel = 0.f;
            if (ph == PhDrive && !estop && !wheel_stale && sl.kind == 2) vel = sl.vel;
            fail(send_velocity(id, vel));
        };
        // 自平衡 20 Hz、常规轮行 10 Hz；保持状态轮询预算，wait/stop 不刷轮速。
        const bool balanced = ph == PhDrive && !skill && s->balance_on.load();
        if (active && ph != PhLateral && !wheels_quiet && slot_ns - last_wheel_cmd >= wheel_cmd_period_ns(balanced)) {
            if (ph == PhUnload) {
                if (send_zero_pair() && !s->unload_brake_ns.load()) s->unload_brake_ns.store(mono_ns());
            } else {
                send_wheel(s->left_id);
                send_wheel(s->right_id);
            }
            last_wheel_cmd = slot_ns;
        }
        // 只有真正在出力的运动阶段才查轮/身体状态；wait/stop 只保留采样口。
        if (ph == PhLateral && !wheels_quiet) {
            // 左右交替查询，每路 50 Hz；每个 CAN 时隙只新增一条轮状态请求。
            const int id = kLateralId[lateral_query_wheel ? kLateralRightWheel : kLateralLeftWheel];
            if (s->online & bit(id)) fail(s->bus->send_status(id));
            lateral_query_wheel ^= 1;
            last_wheel_q = t0;
        } else if (active && !wheels_quiet && t0 - last_wheel_q >= 100000000ull) {
            if (s->online & bit(s->left_id)) fail(s->bus->send_status(s->left_id));
            if (s->online & bit(s->right_id)) fail(s->bus->send_status(s->right_id));
            last_wheel_q = t0;
        }
        int stat_budget = 0;
        if (ph == PhDrive) stat_budget = skill ? 2 : 1;
        else if (ph == PhLateral) stat_budget = 2;
        // 过渡从卸力开始时也必须采位置反馈，用于保护和确认总线活性。
        else if (ph == PhSlew || ph == PhSettle || ph == PhUnload) stat_budget = 1;
        for (int n = 0; n < 16 && stat_budget > 0; ++n) {
            int id = rr_stat;
            rr_stat = id % 15 + 1;
            if ((s->online & bit(id)) && !is_wheel(id)) {
                fail(s->bus->send_status(id));
                --stat_budget;
            }
        }
        uint32_t want = s->sample_mask.load();
        int sample_budget = want ? 2 : 0;
        for (int id = 1; id <= 15 && sample_budget > 0; ++id) {
            if (!(want & bit(id))) continue;
            fail(s->bus->send_status(id));
            --sample_budget;
        }
        // 单电机诊断时在卸力待机 1 Hz 发只读状态查询，不切控制模式，不分走驾驶的轮询预算。
        if (ph == PhWait && s->args.can_log && s->args.can_log_id && t0 - last_idle_diag_q >= 1000000000ull) {
            fail(s->bus->send_status(s->args.can_log_id));
            last_idle_diag_q = t0;
        }
        // 只问 12 号 0x0F 母线电压，2 Hz，wait/drive 都读，供电量灯和策略 CSV。
        if ((s->online & bit(kBattVoltId)) && t0 - last_volt_q >= kVoltPeriodNs) {
            fail(s->bus->send_voltage(kBattVoltId));
            last_volt_q = t0;
        }
        ingest(s, link_watch);
        {
            Feedback vb;
            {
                Lock lk(s->mu_fb);
                vb = s->fb[kBattVoltId];
            }
            if (vb.voltage > 5.f) {
                float pct = battery_percent(vb.voltage);
                store_f(s->bus_v_bits, vb.voltage);
                store_f(s->batt_pct_bits, pct);
                set_policy_bus_metrics(vb.voltage, pct);
            }
        }
        if (ph == PhStop && stop_rounds_left > 0 && t0 - last_stop_burst_ns >= 40000000ull) {
            for (int id = 1; id <= 15; ++id) {
                if (!(s->online & bit(id))) continue;
                const bool sent = s->bus->send_stop(id);
                if (sent) stop_pending &= ~bit(id);
                fail(sent);
            }
            if (s->online && stop_pending == 0) s->stop_sent.store(true);
            last_stop_burst_ns = t0;
            --stop_rounds_left;
        }
        s->can_hb_ns.store(mono_ns(), std::memory_order_relaxed);
        s->can_us.store(static_cast<uint32_t>(mono_ns() - t0), std::memory_order_relaxed);
        pace(next, s->can_period_ns, &s->late_can);
    }
    return nullptr;
}

void* wd_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    s->fifo_wd.store(set_fifo(70) ? 1 : -1);
    bool latched = false;
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, 20000000);
    while (s->phase.load() != PhExit) {
        uint64_t now = mono_ns();
        uint32_t ph = s->phase.load();
        bool drive = ph == PhDrive;
        uint64_t wh = s->wheel_hb_ns.load(std::memory_order_relaxed);
        uint64_t ch = s->can_hb_ns.load(std::memory_order_relaxed);
        bool wheel_bad = drive && age_exceeds(now, wh, 150000000ull);
        bool can_bad = drive && age_exceeds(now, ch, 200000000ull);
        if (wheel_bad || can_bad) {
            if (!latched) {
                std::fprintf(stderr, "看门：%s线程心跳中断；仅记录，链路恢复由 CAN 线程处理。\n",
                             can_bad ? "CAN" : "轮速");
                latched = true;
            }
        } else {
            latched = false;
        }
        pace(next, 20000000, nullptr);
    }
    return nullptr;
}

uint32_t scan_bus(Bus& bus, int begin, int end, Feedback* fb) {
    uint32_t found = 0;
    auto once = [&](int id, int wait_ms) {
        bus.drain();
        // 用 0x0E 状态查询，不用 0x04 版本 ping：右轮 1 号对 ping 经常不回。
        bus.send_status(id);
        uint64_t t0 = mono_ns();
        while (mono_ns() - t0 < static_cast<uint64_t>(wait_ms) * 1000000ull) {
            Frame frame;
            if (!bus.poll(frame, 10)) continue;
            // 晚到的其它 ID 回包也收下，避免漏扫。
            if (frame.id < 1 || frame.id > 15) continue;
            decode_feedback(fb[frame.id], frame.data, frame.dlc, mono_ns());
            found |= bit(frame.id);
            if (frame.id == id) return;
        }
    };
    for (int id = begin; id <= end; ++id) once(id, 60);
    for (int pass = 0; pass < 3; ++pass) {
        for (int id = begin; id <= end; ++id)
            if (!(found & bit(id))) once(id, 120);
    }
    return found;
}

bool pose_ready(const State& s) {
    if (!(s.online & bit(1)) || !(s.online & bit(6))) return false;
    for (int id = s.cfg.start_id; id <= s.cfg.end_id; ++id) {
        if (is_wheel(id) || !s.stand.has(id)) continue;
        if (!(s.online & bit(id))) return false;
    }
    return true;
}

uint32_t body_mask(const State& s, const Pose& pose) {
    uint32_t mask = 0;
    for (int id = 1; id <= 15; ++id) {
        if (is_wheel(id) || !(s.online & bit(id)) || !pose.has(id)) continue;
        mask |= bit(id);
    }
    return mask;
}

bool fill_job(State* s, const Pose& pose, float torque, float vel, double min_s, uint32_t b_edge) {
    uint32_t mask = body_mask(*s, pose);
    const bool sampled = sample_motors(s, mask, 800, b_edge);
    if (pose_interrupted(s, PhWait, b_edge)) return false;
    if (!sampled) {
        std::printf("有关节没读到新角度，用正在保持的位置继续走。\n");
    }
    Job job;
    job.torque = torque;
    job.vel = vel;
    float span = 0;
    for (int id = 1; id <= 15; ++id) {
        if (!(mask & bit(id))) continue;
        Feedback fb = copy_fb(s, id);
        bool fresh = fb.t_pos_ns != 0 && !age_exceeds(mono_ns(), fb.t_pos_ns, 1000000000ull);
        float start = 0;
        if (fresh) {
            start = rad2deg(fb.position);
        } else {
            bool have_cmd = false;
            {
                Lock lk(s->mu_cmd);
                if (s->slot[id].kind == 1) {
                    start = rad2deg(s->slot[id].pos);
                    have_cmd = true;
                }
            }
            if (!have_cmd) {
                mask &= ~bit(id);
                continue;
            }
        }
        job.start_deg[id] = start;
        job.goal_deg[id] = pose.deg[id];
        span = std::max(span, std::fabs(job.goal_deg[id] - job.start_deg[id]));
    }
    job.mask = mask;
    if (mask == 0) {
        std::printf("没有可用的关节角度，这段过渡跳过。\n");
        return false;
    }
    job.duration = std::max(min_s, static_cast<double>(span / 40.f));
    job.t0_ns = mono_ns();
    {
        Lock lk(s->mu_job);
        s->job = job;
    }
    s->phase.store(PhSlew);
    std::printf("过渡 %.1f 秒，最大行程 %.1f°，力矩 %.1f N·m\n", job.duration, span, torque);
    return wait_pose(s, PhSlew, b_edge, job.duration);
}

void cancel_skills(State* s) {
    s->roll.cancel();
    s->getup.cancel();
    {
        Lock lk(s->mu_cmd);
        s->roll_goal = {};
        s->getup_goal = {};
    }
    if (s->roll_on.exchange(0)) log_policy_close(s->roll.csv_mode() ? "roll_csv" : "roll");
    if (s->getup_on.exchange(0)) log_policy_close("getup");
}

void begin_stop(State* s) {
    s->estop.store(1);
    s->torque_off.store(1);
    s->balance_on.store(0);
    s->sample_mask.store(0);
    // STOP 跳过姿态，并使伴随程序过渡前的在途位置指令失效。
    if (s->phase.load() != PhStop) {
        s->stop_sent.store(false);
        s->phase.store(PhStop);
        s->show_epoch.fetch_add(1);
    }
    cancel_skills(s);
    {
        Lock lk(s->mu_cmd);
        for (int id = 1; id <= 15; ++id) s->slot[id] = {};
    }
    {
        Lock lk(s->mu_show);
        s->show = {};
    }
}

bool release_torque(State* s) {
    begin_stop(s);
    if (!wait_for(s, 0.08)) return false;
    s->estop.store(0);
    s->phase.store(PhWait);
    if (s->stop_sent.load()) {
        std::printf("已在当前位置发送卸力指令。长按 Y %.0f 秒再进入。\n", kYHoldS);
    } else {
        std::fprintf(stderr, "卸力指令未能发送到全部在线关节；检查 CAN 后按 B 重试。\n");
    }
    return true;
}

template <class Predicate>
bool wait_unload_feedback(State* s, uint32_t b_edge, double seconds, Predicate ready) {
    const double end = mono_s() + seconds;
    do {
        if (pose_interrupted(s, PhUnload, b_edge)) return false;
        if (ready()) return true;
        const timespec ts{0, 10000000};
        nanosleep(&ts, nullptr);
    } while (mono_s() < end);
    return false;
}

bool slew_unload(State* s, uint32_t mask, uint32_t b_edge, double min_s) {
    if (!mask) return true;
    if (pose_interrupted(s, PhUnload, b_edge)) return false;
    Job job;
    job.mask = mask;
    job.torque = s->args.torque;
    job.vel = s->slew_vel;
    float span = 0.f;
    {
        Lock lk(s->mu_fb);
        const uint64_t now = mono_ns();
        for (int id = 1; id <= 15; ++id) {
            if (!(mask & bit(id))) continue;
            if (!unload_feedback_fresh(s->fb[id], now, 0) || !std::isfinite(s->unload.deg[id])) return false;
            job.start_deg[id] = rad2deg(s->fb[id].position);
            job.goal_deg[id] = s->unload.deg[id];
            span = std::max(span, std::fabs(job.goal_deg[id] - job.start_deg[id]));
        }
    }
    // 即使已接近目标也要覆盖之前的站立/驾驶目标，不能只确认当前位置。
    job.duration = span > 1.f ? std::max(min_s, static_cast<double>(span / 40.f)) : 0.1;
    job.t0_ns = mono_ns();
    {
        Lock lk(s->mu_job);
        s->job = job;
    }
    if (!wait_pose(s, PhUnload, b_edge, job.duration)) return false;
    const uint64_t after = mono_ns();
    return wait_unload_feedback(s, b_edge, 2.0, [&] {
        Lock lk(s->mu_fb);
        const uint64_t now = mono_ns();
        for (int id = 1; id <= 15; ++id) {
            if ((mask & bit(id)) && !unload_joint_arrived(s->fb[id], id, job.goal_deg[id], now, after)) return false;
        }
        return true;
    });
}

bool park_for_unload(State* s, uint32_t from_phase, uint32_t b_edge) {
    {
        Lock lk(s->mu_job);
        s->job = {};  // 刹车阶段身体保持上一帧，不发送任何新姿态。
    }
    s->estop.store(1);
    s->unload_b_edge.store(b_edge);
    s->unload_brake_ns.store(0);
    if (!s->phase.compare_exchange_strong(from_phase, PhUnload)) return false;
    s->balance_on.store(0);
    cancel_skills(s);
    std::printf("B：先刹停双轮，再进入卸力姿态。再按 B 可立即卸力。\n");
    const uint32_t mask = unload_body_mask(body_mask(*s, s->unload));
    const uint32_t required = body_mask(*s, s->stand);
    const bool complete = required && (mask & required) == required;
    const bool stopped = complete && wait_unload_feedback(s, b_edge, 1.5, [&] {
        const uint64_t brake_ns = s->unload_brake_ns.load();
        if (!brake_ns) return false;
        Lock lk(s->mu_fb);
        const uint64_t now = mono_ns();
        for (int id : {s->left_id, s->right_id}) {
            const auto& fb = s->fb[id];
            if (!unload_feedback_fresh(fb, now, brake_ns) || std::fabs(fb.velocity) >= 0.3f) return false;
        }
        return true;
    });
    // 先收髋 Roll，避免与膝同步收缩时被身体压住。
    const bool arrived = stopped && slew_unload(s, mask & kUnloadRollMask, b_edge, 0.6) &&
                         slew_unload(s, mask, b_edge, std::max(0.5, s->cfg.transition_s));
    if (g_sig || s->phase.load() != PhUnload) return false;  // 退出/链路保护另有停止路径。
    if (copy_pad(s).edge_b != b_edge || arrived) {
        std::printf("%s\n", arrived ? "卸力姿态到位，卸力。" : "B：中止姿态过渡，立即卸力。");
        return true;
    }
    // 没到位不自动卸力，已开始运动的关节切到新鲜实测角，避免继续顶目标。
    {
        Lock cmd(s->mu_job);
        Lock sense(s->mu_fb);
        const uint64_t now = mono_ns();
        for (int id = 1; id <= 15; ++id) {
            if (!(s->job.mask & bit(id)) || !unload_feedback_fresh(s->fb[id], now, 0)) continue;
            const float deg = rad2deg(s->fb[id].position);
            s->job.start_deg[id] = s->job.goal_deg[id] = deg;
        }
    }
    std::fprintf(stderr, "%s；轮速保持为零。再次按 B 直接卸力。\n",
                 complete ? "未确认轮子停稳或卸力姿态到位" : "unload 缺少身体关节目标");
    return false;
}

int read_counter(const std::string& iface, const char* name) {
    std::string path = "/sys/class/net/" + iface + "/statistics/" + name;
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return -1;
    long v = -1;
    if (std::fscanf(f, "%ld", &v) != 1) v = -1;
    std::fclose(f);
    return static_cast<int>(v);
}

const char* fifo_text(int v) { return v > 0 ? "实时" : (v < 0 ? "普通" : "未起"); }

const char* phase_name(uint32_t ph) {
    switch (ph) {
    case PhBoot: return "boot";
    case PhWait: return "wait";
    case PhSlew: return "slew";
    case PhSettle: return "settle";
    case PhDrive: return "drive";
    case PhLateral: return "lateral";
    case PhUnload: return "unload";
    case PhStop: return "stop";
    default: return "exit";
    }
}

MotionLogSample motion_log_sample(State* s) {
    MotionLogSample m;
    const uint32_t ph = s->phase.load();
    m.phase = phase_name(ph);
    std::array<Feedback, 16> fb;
    {
        Lock lk(s->mu_fb);
        std::copy_n(s->fb, fb.size(), fb.begin());
        m.wheel_sent = s->wheel_sent;
    }
    const auto show = copy_show(s);
    const auto pad = copy_pad(s);
    const uint64_t pitch_hb = s->pitch_hb_ns.load();
    m.now_ns = mono_ns();
    for (int id = 1; id <= 12; ++id) m.joint_pos[id - 1] = {fb[id].position, fb[id].t_pos_ns};
    std::copy(show.servo_log_pos.begin(), show.servo_log_pos.end(), m.joint_pos.begin() + 12);
    const auto fresh = [&](uint64_t stamp, uint64_t max_age) {
        return stamp && stamp <= m.now_ns && m.now_ns - stamp <= max_age;
    };
    const auto& battery = fb[kBattVoltId];
    if (battery.voltage > 5.f && fresh(battery.t_voltage_ns, 2000000000ull)) m.voltage = battery.voltage;
    const std::array<int, 2> wheels{s->left_id, s->right_id}, hips{3, 8};
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        const int wheel = wheels[i];
        if (fresh(fb[wheel].t_pos_ns, 300000000ull)) m.wheel_fb[i] = fb[wheel].velocity * wheel_sign(wheel);
        if (fresh(fb[hips[i]].t_pos_ns, 300000000ull)) m.hip_torque[i] = fb[hips[i]].torque;
    }
    m.fwd = pad.fwd;
    m.turn = pad.turn;
    m.tx_fail = s->tx_fail.load();
    if (ph == PhDrive) {
        m.cmd_l = load_f(s->cmd_l_bits);
        m.cmd_r = load_f(s->cmd_r_bits);
        m.cmd_accel = load_f(s->wheel_accel_bits);
        m.balance = s->balance_on.load() != 0;
        if (fresh(pitch_hb, 100000000ull)) {
            m.pitch_mode = static_cast<unsigned>(s->pitch_mode.load());
            m.hip_deg = load_f(s->hip_bits);
            m.hip_frozen = s->hip_frozen.load() != 0;
            if (s->pitch_valid.load()) {
                m.pitch_deg = load_f(s->lean_bits);
                m.pitch_rate_deg_s = load_f(s->pitch_rate_bits);
                m.accel_fusion = s->pitch_accel_used.load();
            }
            if (m.balance) {
                m.speed_scale = load_f(s->pitch_speed_bits);
                m.forward_brake_scale = load_f(s->pitch_brake_bits);
            }
        }
        Lock lk(s->mu_cmd);
        for (std::size_t i = 0; i < hips.size(); ++i) {
            const auto& slot = s->slot[hips[i]];
            if (slot.kind == 1) m.hip_target[i] = slot.pos;
        }
    } else if (ph == PhLateral) {
        Lock lk(s->mu_cmd);
        m.lateral = s->lateral_frame.log;
    }
    return m;
}

int write_packet(int fd, const char* data, size_t n) {
    size_t off = 0;
    while (off < n) {
        ssize_t w = ::send(fd, data + off, n - off, MSG_NOSIGNAL);
        if (w < 0) {
            if (errno == EINTR) continue;
            if ((errno == EAGAIN || errno == EWOULDBLOCK) && off == 0) return 0;
            return -1;
        }
        if (w == 0) return -1;
        off += static_cast<size_t>(w);
    }
    return 1;
}

void apply_show_line(ShowCmd& cmd, const char* line) {
    if (std::strncmp(line, "E ", 2) == 0) {
        unsigned epoch = 0;
        if (std::sscanf(line, "E %u", &epoch) == 1) cmd.epoch = epoch;
        return;
    }
    if (std::strncmp(line, "N ", 2) == 0) {
        int on = 0;
        float a = 0, b = 0, vel = 1.2f, tq = 2.f;
        if (std::sscanf(line, "N %d %f %f %f %f", &on, &a, &b, &vel, &tq) >= 1) {
            cmd.neck = on != 0;
            if (cmd.neck) {
                cmd.n11 = a;
                cmd.n12 = b;
                cmd.nvel = vel;
                cmd.ntq = tq;
            }
        }
        return;
    }
    if (std::strncmp(line, "W ", 2) == 0) {
        int lock = 0;
        if (std::sscanf(line, "W %d", &lock) == 1) cmd.lock_wheels = lock != 0;
        return;
    }
    if (std::strncmp(line, "H ", 2) == 0) {
        int busy = 0;
        if (std::sscanf(line, "H %d", &busy) == 1) cmd.head_busy = busy != 0;
        return;
    }
    if (std::strncmp(line, "F ", 2) == 0) {
        float yaw = 0, roll = 0;
        if (std::sscanf(line, "F %f %f", &yaw, &roll) == 2) {
            cmd.has_servo = true;
            cmd.servo_yaw = yaw;
            cmd.servo_roll = roll;
        }
        return;
    }
    if (std::strncmp(line, "S ", 2) == 0) {
        int id = 0;
        float deg = 0.f;
        unsigned long long stamp = 0;
        if (std::sscanf(line, "S %d %f %llu", &id, &deg, &stamp) == 3 && id >= 13 && id <= 15 &&
            std::isfinite(deg) && stamp != 0 && stamp <= mono_ns()) {
            cmd.servo_log_pos[id - 13] = {deg2rad(deg), stamp};
        }
        return;
    }
    if (std::strncmp(line, "J ", 2) == 0) {
        int id = 0;
        float deg = 0, vel = 6.f, tq = 2.f;
        if (std::sscanf(line, "J %d %f %f %f", &id, &deg, &vel, &tq) == 4 && id >= 1 && id <= 15) {
            cmd.mask = static_cast<uint16_t>(cmd.mask | bit(id));
            cmd.deg[id] = deg;
            cmd.vel[id] = vel;
            cmd.tq[id] = tq;
        }
    }
}

int recv_show(int fd, std::string& acc, ShowCmd& cmd) {
    char buf[1024];
    double deadline = mono_s() + 0.03;
    while (mono_s() < deadline) {
        ssize_t r = ::recv(fd, buf, sizeof(buf), 0);
        if (r < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                timespec ts{0, 2000000};
                nanosleep(&ts, nullptr);
                continue;
            }
            return -1;
        }
        if (r == 0) return -1;
        acc.append(buf, buf + r);
        size_t at = 0;
        bool done = false;
        while (true) {
            size_t nl = acc.find('\n', at);
            if (nl == std::string::npos) {
                acc.erase(0, at);
                break;
            }
            std::string line = acc.substr(at, nl - at);
            at = nl + 1;
            if (line == ".") {
                done = true;
                break;
            }
            if (!line.empty()) apply_show_line(cmd, line.c_str());
        }
        if (done) {
            acc.erase(0, at);
            return 1;
        }
    }
    return 0;
}

void* show_thread(void* arg) {
    auto* s = static_cast<State*>(arg);
    const char* sock_path = "/tmp/cyberduck-wheel-show.sock";
    const char* script = "/home/aidlux/cyberDuck/sport_ctrl/wheel_run/cpp/show_bridge.py";
    ::unlink(sock_path);
    int listen_fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        std::fprintf(stderr, "表演通道打不开。\n");
        return nullptr;
    }
    int fd_flags = fcntl(listen_fd, F_GETFD, 0);
    if (fd_flags >= 0) fcntl(listen_fd, F_SETFD, fd_flags | FD_CLOEXEC);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sock_path);
    if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || ::listen(listen_fd, 1) < 0) {
        std::fprintf(stderr, "表演通道绑定失败。\n");
        ::close(listen_fd);
        ::unlink(sock_path);
        return nullptr;
    }
    pid_t child = -1;
    double respawn_at = 0;
    auto spawn = [&]() {
        if (child > 0) return;
        const bool rt_lateral = !s->args.lateral_right_clip.empty();
        char* argv[] = {const_cast<char*>("python3"), const_cast<char*>("-u"), const_cast<char*>(script),
                        const_cast<char*>(sock_path), const_cast<char*>(s->args.config.c_str()),
                        rt_lateral ? const_cast<char*>("--rt-lateral") : nullptr, nullptr};
        int rc = ::posix_spawnp(&child, "python3", nullptr, nullptr, argv, ::environ);
        if (rc != 0) {
            child = -1;
            respawn_at = mono_s() + 2.0;
            std::fprintf(stderr, "表演程序没能启动：%s\n", std::strerror(rc));
            return;
        }
        std::printf("表演程序已启动。RB 头部张望，%s，X 切灯，十字键上下调音量，LB 起身，LT+上向前翻滚。\n",
                    rt_lateral ? "RT 专用于横移" : "RT 鸭叫");
    };
    spawn();
    int client = -1;
    std::string acc;
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    add_ns(next, 20000000);
    while (s->phase.load() != PhExit) {
        if (child > 0) {
            int st = 0;
            pid_t got = ::waitpid(child, &st, WNOHANG);
            if (got == child) {
                std::fprintf(stderr, "表演程序退出了，稍后再开。\n");
                child = -1;
                respawn_at = mono_s() + 2.0;
                if (client >= 0) {
                    ::close(client);
                    client = -1;
                }
            }
        } else if (mono_s() >= respawn_at) {
            spawn();
        }
        if (client < 0) {
            pollfd pfd{};
            pfd.fd = listen_fd;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, 0) > 0) {
                client = ::accept(listen_fd, nullptr, nullptr);
                if (client >= 0) {
                    timeval tv{0, 20000};
                    ::setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                    ::setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
                    int cflags = fcntl(client, F_GETFD, 0);
                    if (cflags >= 0) fcntl(client, F_SETFD, cflags | FD_CLOEXEC);
                    acc.clear();
                    std::printf("表演程序已接上。\n");
                }
            }
        }
        if (client >= 0) {
            char out[4096];
            int n = 0;
            GetupGoal goal;
            {
                Lock lk(s->mu_cmd);
                goal = s->getup_goal;
            }
            RollGoal roll_goal;
            {
                Lock lk(s->mu_cmd);
                roll_goal = s->roll_goal;
            }
            if (roll_goal.active) {
                n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "G 1 %.3f %.3f\n", roll_goal.yaw, roll_goal.roll);
            } else if (goal.active) {
                n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "G 1 %.3f %.3f\n", goal.yaw, goal.roll);
            } else {
                n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "G 0\n");
            }
            const auto epoch = static_cast<unsigned>(s->show_epoch.load());
            n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "P %s %u\n", phase_name(s->phase.load()), epoch);
            n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "B %.3f %.1f\n", load_f(s->bus_v_bits),
                               load_f(s->batt_pct_bits));
            ImuSnap imu = copy_imu(s);
            if (imu.ok) {
                n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "I 1 %.5f %.5f %.5f %.5f %.5f %.5f\n",
                                   imu.gyro[0], imu.gyro[1], imu.gyro[2], imu.grav[0], imu.grav[1], imu.grav[2]);
            } else {
                n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "I 0\n");
            }
            uint64_t now = mono_ns();
            for (int id = 1; id <= 15 && n < 3600; ++id) {
                if (!(s->online & bit(id))) continue;
                Feedback fb = copy_fb(s, id);
                int age = -1;
                if (fb.t_pos_ns != 0 && now >= fb.t_pos_ns) age = static_cast<int>((now - fb.t_pos_ns) / 1000000ull);
                n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), "M %d %.5f %.5f %.4f %d\n", id, fb.position,
                                   fb.velocity, fb.torque, age);
            }
            n += std::snprintf(out + n, sizeof(out) - static_cast<size_t>(n), ".\n");
            int wrote = n < 0 ? -1 : write_packet(client, out, static_cast<size_t>(n));
            if (wrote < 0) {
                ::close(client);
                client = -1;
            } else if (wrote > 0) {
                ShowCmd cmd;
                int rc = recv_show(client, acc, cmd);
                if (rc < 0) {
                    ::close(client);
                    client = -1;
                } else if (rc > 0) {
                    cmd.t_ns = mono_ns();
                    Lock lk(s->mu_show);
                    s->show = cmd;
                }
            }
        }
        pace(next, 20000000, nullptr);
    }
    if (client >= 0) ::close(client);
    ::close(listen_fd);
    ::unlink(sock_path);
    if (child > 0) {
        ::kill(child, SIGTERM);
        for (int i = 0; i < 10; ++i) {
            if (::waitpid(child, nullptr, WNOHANG) == child) {
                child = -1;
                break;
            }
            ::usleep(100000);
        }
        if (child > 0) {
            ::kill(child, SIGKILL);
            ::waitpid(child, nullptr, 0);
        }
    }
    return nullptr;
}

}  // namespace

std::string setup_script_path(const std::string& config) {
    std::string from_config;
    const auto slash = config.rfind("/sport_ctrl/");
    if (slash != std::string::npos) from_config = config.substr(0, slash) + "/motor/setup_can0.sh";
    const char* candidates[] = {from_config.c_str(), "/home/aidlux/cyberDuck/motor/setup_can0.sh",
                                "motor/setup_can0.sh"};
    for (const char* path : candidates) {
        if (path != nullptr && path[0] != '\0' && ::access(path, X_OK) == 0) return path;
    }
    return "/home/aidlux/cyberDuck/motor/setup_can0.sh";
}

int bring_up_can(const std::string& iface, const std::string& config) {
    const std::string script = setup_script_path(config);
    std::printf("强制重启 %s：执行 %s。\n", iface.c_str(), script.c_str());
    std::fflush(stdout);
    pid_t child = 0;
    char* argv[] = {const_cast<char*>(script.c_str()), const_cast<char*>(iface.c_str()), nullptr};
    int rc = ::posix_spawn(&child, script.c_str(), nullptr, nullptr, argv, ::environ);
    if (rc != 0) {
        std::fprintf(stderr, "拉起 %s 失败：%s\n", iface.c_str(), std::strerror(rc));
        return -1;
    }
    int status = 0;
    if (::waitpid(child, &status, 0) < 0) {
        std::fprintf(stderr, "拉起 %s 失败：%s\n", iface.c_str(), std::strerror(errno));
        return -1;
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        std::fprintf(stderr, "拉起 %s 失败，脚本退出码 %d。\n", iface.c_str(),
                     WIFEXITED(status) ? WEXITSTATUS(status) : -1);
        return -1;
    }
    std::printf("%s 已拉起。\n", iface.c_str());
    return 0;
}

void tick_roll(State* s) {
    if (!s->roll.ready()) return;
    uint64_t now = mono_ns();
    float dt = 0.02f;
    if (s->roll_prev_ns != 0 && now > s->roll_prev_ns) dt = static_cast<float>(now - s->roll_prev_ns) * 1e-9f;
    s->roll_prev_ns = now;
    uint32_t ph = s->phase.load();
    bool allow = ph == PhDrive || ph == PhWait;
    PadSnap pad = copy_pad(s);
    bool up = pad.connected && pad.axis[7] <= -0.5f;
    bool chord = up && pad.lt;
    bool rise = chord && !s->roll_chord;
    s->roll_chord = chord;
    ImuSnap imu = copy_imu(s);
    if (!imu.ok) {
        if (rise) std::printf("没有 IMU，向前翻滚不能跑。\n");
        if (s->roll_on.load()) {
            Lock lk(s->mu_cmd);
            s->roll_goal = {};
            s->roll_on.store(0);
        }
        return;
    }
    RollSense sense;
    for (int i = 0; i < 3; ++i) {
        sense.gyro[i] = imu.gyro[i];
        sense.grav[i] = imu.grav[i];
    }
    for (int id = 1; id <= 12; ++id) {
        Feedback fb = copy_fb(s, id);
        sense.pos[id] = fb.position;
        sense.vel[id] = fb.velocity;
    }
    ShowCmd show = copy_show(s);
    if (show.has_servo) {
        sense.servo_yaw = show.servo_yaw;
        sense.servo_roll = show.servo_roll;
    }
    if (rise && s->cmd_ready_ns.load() != 0 && mono_ns() < s->cmd_ready_ns.load()) {
        std::printf("还要再等 %.1f 秒再翻滚，CAN 刚起来先别推指令。\n",
                    static_cast<double>(s->cmd_ready_ns.load() - mono_ns()) * 1e-9);
        rise = false;
    }
    sense.chord_rise = rise;
    sense.allow = allow;
    sense.other_busy = s->getup_on.load() != 0 || ph == PhLateral;
    RollGoal goal;
    s->roll.step(dt, sense, goal);
    if (goal.say_start) {
        if (s->roll.csv_mode()) {
            std::printf("LT+上：CSV 慢放，先走到仿真默认姿态，再按帧播放。力矩 2 N·m。按 B 立刻卸力。\n");
        } else {
            std::printf("LT+上：先走到翻滚初始姿态（仿真默认角），到位后再推理。力矩 2 N·m，速度上限 150 RPM。按 B 立刻卸力，再按 LT+上退出。\n");
        }
    }
    if (goal.say_ready) {
        if (s->roll.csv_mode()) std::printf("初始姿态到位，开始 CSV 慢放。\n");
        else std::printf("初始姿态到位，开始 nophase/3250 翻滚推理。\n");
    }
    if (goal.say_stop) std::printf("LT+上：退出向前翻滚。\n");
    if (goal.say_done) {
        if (s->roll.csv_mode()) {
            std::printf("CSV 慢放结束。超时未到位 %d 帧。\n", s->roll.miss_frames());
        } else {
            std::printf("向前翻滚已跑满 5 秒，退出。\n");
        }
    }
    if (goal.say_busy) std::printf("起身还在执行，向前翻滚不启动。\n");
    if (goal.say_refuse) std::printf("现在不能翻滚。先长按 Y 站起来，或停在等待。\n");
    {
        Lock lk(s->mu_cmd);
        s->roll_goal = goal;
    }
    s->roll_on.store(goal.active ? 1 : 0);
}

void tick_getup(State* s) {
    if (!s->getup.ready()) return;
    uint64_t now = mono_ns();
    float dt = 0.02f;
    if (s->getup_prev_ns != 0 && now > s->getup_prev_ns) dt = static_cast<float>(now - s->getup_prev_ns) * 1e-9f;
    s->getup_prev_ns = now;
    uint32_t ph = s->phase.load();
    bool allow = ph == PhDrive || ph == PhWait;
    PadSnap pad = copy_pad(s);
    bool rise = pad.connected && pad.lb_held && !s->getup_lb && s->roll_on.load() == 0;
    s->getup_lb = pad.connected && pad.lb_held;
    if (rise && s->cmd_ready_ns.load() != 0 && mono_ns() < s->cmd_ready_ns.load()) {
        std::printf("还要再等 %.1f 秒再起身，CAN 刚起来先别推指令。\n",
                    static_cast<double>(s->cmd_ready_ns.load() - mono_ns()) * 1e-9);
        rise = false;
    }
    ImuSnap imu = copy_imu(s);
    if (!imu.ok) return;
    GetupSense sense;
    for (int i = 0; i < 3; ++i) {
        sense.gyro[i] = imu.gyro[i];
        sense.grav[i] = imu.grav[i];
    }
    for (int id = 1; id <= 12; ++id) {
        Feedback fb = copy_fb(s, id);
        sense.pos[id] = fb.position;
        sense.vel[id] = fb.velocity;
    }
    ShowCmd show = copy_show(s);
    if (show.has_servo) {
        sense.servo_yaw = show.servo_yaw;
        sense.servo_roll = show.servo_roll;
    }
    sense.lb_rise = rise;
    sense.allow = allow;
    GetupGoal goal;
    s->getup.step(dt, sense, goal);
    if (goal.say_fall) std::printf("已倒地。起身策略在推理，按 LB 才执行。\n");
    if (goal.say_refuse) std::printf("还没倒地，起身策略不执行。\n");
    if (goal.say_start) std::printf("LB：已倒地，起身策略开始执行。腿、头和脖子一起动，不限力矩，速度 150 RPM，再按 LB 退出。\n");
    if (goal.say_stop) std::printf("LB：退出起身策略。推理继续，不执行。\n");
    {
        Lock lk(s->mu_cmd);
        s->getup_goal = goal;
    }
    s->getup_on.store(goal.active ? 1 : 0);
}

bool lateral_manual_centered(const PadSnap& p) {
    return p.connected && !p.bogus && deadzone(p.fwd) == 0.f && deadzone(p.turn) == 0.f &&
           deadzone(p.height) == 0.f && p.axis[6] > -0.5f && !p.lb_held && !p.y_held &&
           !(p.lt && p.axis[7] <= -0.5f);
}

bool tick_lateral(State* s, const PadSnap& pad, uint32_t ph) {
    if (!s->side_clip.ready() || (ph != PhDrive && ph != PhLateral)) {
        s->lateral_gate.reset();
        s->clip_edge_seen = pad.edge_clip;
        return false;
    }

    const uint64_t now = mono_ns();
    const auto imu = copy_imu(s);
    const auto show = copy_show(s);
    std::array<Feedback, 14> fb{};
    bool fresh = true;
    {
        Lock lk(s->mu_fb);
        for (int i = 0; i < 14; ++i) {
            if (i == 7 || i == 8) continue;  // 头 yaw/roll 舵机不在 CAN 上。
            fb[i] = s->fb[kLateralId[i]];
            fresh &= fb[i].t_pos_ns && !age_exceeds(now, fb[i].t_pos_ns, ph == PhDrive ? 240000000 : 150000000) &&
                     fb[i].fault == 0 && std::isfinite(fb[i].position) && std::isfinite(fb[i].velocity);
        }
    }
    const float gxy = std::hypot(imu.projected[0], imu.projected[1]);
    const float gyro = std::hypot(imu.gyro[0], imu.gyro[1], imu.gyro[2]);
    const bool imu_valid = imu.ok && imu.stamp_ns && !age_exceeds(now, imu.stamp_ns, kPitchFreshNs) &&
                           std::isfinite(imu.accel_m_s2) && gyro < 4.f;
    const bool quiet_accel = lateral_accel_quiet(imu.accel_m_s2);
    const bool upright = imu_valid && quiet_accel && lateral_tilt_allowed(imu.projected[2], gxy, false);
    const bool still = std::fabs(fb[kLateralLeftWheel].velocity) < .5f &&
                       std::fabs(fb[kLateralRightWheel].velocity) < .5f;
    const bool neutral = lateral_manual_centered(pad);
    auto& run = s->lateral_run;
    if (ph == PhLateral) s->clip_edge_seen = pad.edge_clip;

    if (ph == PhDrive) {
        const auto pitch = s->pitch_mode.load();
        const bool eligible = !g_sig && !s->estop.load() && !s->roll_on.load() && !s->getup_on.load() &&
                              !s->args.swap_wheels && s->args.wheel_hz == 100 &&
                              (!s->balance_on.load() || pitch == PitchMode::Active) &&
                              now >= s->drive_t0_ns.load() + static_cast<uint64_t>(kSpeedArmS * 1e9f) &&
                              neutral && fresh && upright && gxy < .18f && gyro < .5f && still &&
                              std::fabs(load_f(s->cmd_l_bits)) < .05f && std::fabs(load_f(s->cmd_r_bits)) < .05f &&
                              std::fabs(load_f(s->roll_bits)) < .02f &&
                              (!show_live(s, show) || (!show.mask && !show.lock_wheels && !show.head_busy));
        const bool pressed = pad.edge_clip != s->clip_edge_seen;
        s->clip_edge_seen = pad.edge_clip;
        if (!pressed) return false;
        if (!eligible) {
            std::printf("右移未开始：请先站稳、摇杆回中、两轮停住。\n");
            return false;
        }

        run = {};
        run.started = now;
        run.brake_after = now + kLateralFrameNs;
        run.frame.stamp = now;
        run.frame.b_edge = pad.edge_b;
        run.frame.direction = -1;  // 右移片段沿用右向保持位，触发改为方向键。
        run.frame.clip = true;
        const float height = load_f(s->height_bits);
        for (int i = 0; i < 8; ++i) {
            const int id = kLateralId[kLateralLegEntity[i]];
            if (!s->stand.has(id)) return false;
            float goal = s->stand.deg[id];
            if (is_lift(id) && s->lift_ok && s->extended.has(id))
                goal += height * (s->extended.deg[id] - goal);
            run.return_pos[i] = deg2rad(goal);
            run.frame.pos[i] = fb[kLateralLegEntity[i]].position;
        }
        run.frame.neck = fb[kLateralNeck].position;
        run.frame.head_pitch = fb[kLateralHeadPitch].position;
        run.clip = true;
        s->lateral.reset();
        s->lateral_tx_failed.store(false);
        s->lateral_hold_lost.store(false);
        {
            Lock lk(s->mu_cmd);
            uint32_t expected = PhDrive;
            if (!s->phase.compare_exchange_strong(expected, PhLateral)) return false;
            s->lateral_frame = run.frame;
        }
        s->show_epoch.fetch_add(1);
        std::printf("右移：先缓到片段起点，再播 vy_n004；起停有缓冲。按 B 可中止。\n");
        return true;
    }

    const bool held = run.clip ? (pad.connected && !pad.bogus)
                               : lateral_stick_held(run.frame.direction, pad.spin, pad.side_mode,
                                                    pad.connected && !pad.bogus);
    const bool valid = !g_sig && !s->estop.load() && pad.edge_b == run.frame.b_edge;
    if (!valid) return true;
    auto& frame = run.frame;
    LateralSense sense;
    std::copy_n(imu.gyro, 3, sense.gyro.begin());
    std::copy_n(imu.projected, 3, sense.gravity.begin());
    const auto motor_at = [&](int entity) {
        if (entity == 7) return deg2rad(show.servo_yaw);
        if (entity == 8) return deg2rad(show.servo_roll);
        return fb[entity].position;
    };
    for (int i = 0; i < 12; ++i) {
        const int entity = kLateralPosEntity[i];
        sense.relative_pos[i] = motor_at(entity) * kLateralSign[entity] - kLateralHome[entity];
    }
    for (int i = 0; i < 14; ++i) {
        const float velocity = i == 7 || i == 8 ? 0.f : fb[i].velocity;
        sense.joint_vel[i] = velocity * kLateralSign[i];
    }
    // 舵机不参与侧移动作；头俯仰和脖子在进入后要到达训练位，运行中偏离才退出。
    bool head_still = std::fabs(show.servo_yaw) < 14.f && std::fabs(show.servo_roll) < 14.f;
    const bool running = run.mode == LateralRun::Run;
    const bool clip_playing = run.mode == LateralRun::Clip;
    if (running) {
        for (const int entity : {kLateralNeck, kLateralHeadPitch, 7, 8})
            head_still &= std::fabs(motor_at(entity) * kLateralSign[entity] - kLateralHome[entity]) < .35f;
    }
    const bool attitude_ok = imu_valid && lateral_tilt_allowed(imu.projected[2], gxy, running || clip_playing);
    const bool timed_out = run.mode == LateralRun::Approach && now - run.started > 12000000000ull;
    const auto accel_event = run.accel_guard.step(imu.accel_m_s2, now);
    frame.log.requested.reset();
    frame.log.applied.reset();
    auto recover = [&](const char* reason) {
        std::printf("横移：%s，停止推理并刹轮，停稳后回轮行姿态。\n", reason);
        run.mode = LateralRun::Recover;
        run.brake_after = now + kLateralFrameNs;
        run.stable_since = 0;
        frame.direction = 0;
        frame.running = false;
        frame.send_pos = false;
        frame.wheel_left = frame.wheel_right = 0.f;
        s->lateral.reset();
    };
    if (run.mode != LateralRun::Recover &&
        (!held || !fresh || !attitude_ok ||
         (!clip_playing && accel_event != LateralAccelEvent::Ok) ||
         (clip_playing && accel_event == LateralAccelEvent::Impact) ||
         !head_still || timed_out || s->lateral_tx_failed.load() || s->lateral_hold_lost.load())) {
        const char* reason = "策略帧曾中断";
        if (!pad.connected || pad.bogus) reason = "手柄断开或输入异常";
        else if (!run.clip && !pad.side_mode) reason = "RT 已松开";
        else if (!held) reason = "右移输入已松开";
        else if (timed_out) reason = "未确认停车或未到训练站姿";
        else if (!fresh) {
            reason = "关节反馈过期或故障";
            std::printf("右移反馈：");
            for (int i = 0; i < 14; ++i) {
                if (i == 7 || i == 8) continue;
                const bool ok = fb[i].t_pos_ns && !age_exceeds(now, fb[i].t_pos_ns, 150000000) && fb[i].fault == 0;
                if (!ok)
                    std::printf(" %d(age %.0fms fault %u)", kLateralId[i],
                                fb[i].t_pos_ns ? (now - fb[i].t_pos_ns) * 1e-6 : -1.0, fb[i].fault);
            }
            std::printf("\n");
        }
        else if (!attitude_ok || accel_event != LateralAccelEvent::Ok) {
            std::printf("横移 IMU：ok=%d g=(%.3f,%.3f,%.3f) |gyro|=%.2f rad/s |accel|=%.2f m/s²\n",
                        imu.ok, imu.projected[0], imu.projected[1], imu.projected[2], gyro, imu.accel_m_s2);
            if (!attitude_ok) reason = "IMU 无效或姿态超限";
            else if (accel_event == LateralAccelEvent::Impact) reason = "IMU 检测到大冲击或近失重";
            else reason = "IMU 加速度持续越界";
        }
        else if (!head_still) reason = "头颈偏离保持位";
        else if (s->lateral_tx_failed.load()) reason = "CAN 发送失败";
        recover(reason);
    }

    const auto publish = [&] {
        frame.stamp = mono_ns();
        frame.log.stamp_ns = now;
        frame.log.mode = frame.running ? "run" : run.mode == LateralRun::Recover ? "recover" : "approach";
        frame.log.sense = sense;
        frame.log.accel = imu.accel_m_s2;
        frame.log.command_y = run.command_y;
        frame.log.authority = frame.running ? run.motion.authority : 0.f;
        Lock lk(s->mu_cmd);
        if (s->phase.load() == PhLateral) s->lateral_frame = frame;
    };
    const bool braked = still && std::min(fb[kLateralLeftWheel].t_pos_ns, fb[kLateralRightWheel].t_pos_ns) >= run.brake_after;
    if (run.mode == LateralRun::Approach) {
        if (braked) {
            bool arrived = true;
            const auto clip0 = run.clip ? s->side_clip.first() : SideClipSample{};
            const float neck_target = run.clip ? clip0.neck : lateral_fixed_motor(kLateralNeck);
            const float head_target = run.clip ? clip0.head_pitch : lateral_fixed_motor(kLateralHeadPitch);
            if (!frame.send_pos) {
                frame.neck = fb[kLateralNeck].position;
                frame.head_pitch = fb[kLateralHeadPitch].position;
            }
            frame.neck = ramp(frame.neck, neck_target, kLateralApproachSpeed, .02f);
            frame.head_pitch = ramp(frame.head_pitch, head_target, kLateralApproachSpeed, .02f);
            arrived &= std::fabs(frame.neck - neck_target) < .005f &&
                       std::fabs(fb[kLateralNeck].position - neck_target) < .09f &&
                       std::fabs(frame.head_pitch - head_target) < .005f &&
                       std::fabs(fb[kLateralHeadPitch].position - head_target) < .09f;
            for (int i = 0; i < 8; ++i) {
                const int entity = kLateralLegEntity[i];
                if (!frame.send_pos) frame.pos[i] = fb[entity].position;
                const float target = run.clip ? clip0.leg[i] : lateral_leg_target(i, 0.f);
                frame.pos[i] = ramp(frame.pos[i], target, kLateralApproachSpeed, .02f);
                arrived &= std::fabs(frame.pos[i] - target) < .005f &&
                           std::fabs(fb[entity].position - target) < .09f && std::fabs(fb[entity].velocity) < .6f;
            }
            frame.wheel_left = frame.wheel_right = 0.f;
            frame.send_pos = true;
            if (!arrived || !quiet_accel || gyro >= .5f || gxy >= .18f) run.stable_since = 0;
            else if (!run.stable_since) run.stable_since = now;
            else if (now - run.stable_since >= 160000000) {
                run.started = now;
                run.next_report = now;
                if (run.clip) {
                    run.mode = LateralRun::Clip;
                    run.clip_t0 = now;
                    for (int i = 0; i < 8; ++i) run.blend_from[i] = frame.pos[i];
                    run.blend_neck0 = frame.neck;
                    run.blend_head0 = frame.head_pitch;
                    std::printf("横移：右移起点已到位，%.1f 秒缓冲后播片段（%.2f s）。\n",
                                kSideClipBlendInS, s->side_clip.duration());
                } else {
                    run.mode = LateralRun::Run;
                    std::array<float, 8> measured{};
                    for (int i = 0; i < 8; ++i) measured[i] = fb[kLateralLegEntity[i]].position;
                    run.motion.reset(measured);
                    std::printf("横移：侧移站姿已到位，开始 50 Hz 推理、200 ms 渐入（vy ±%.2f m/s，轮速 ±%.0f rad/s，腿力矩 %.0f N·m）。\n",
                                kLateralSpeed, kLateralWheelMax, kLateralEffort);
                }
            }
        } else {
            run.stable_since = 0;
            frame.send_pos = false;
        }
        publish();
        return true;
    }

    if (run.mode == LateralRun::Clip) {
        const float t = static_cast<float>(now - run.clip_t0) * 1e-9f;
        const float duration = s->side_clip.duration();
        if (t >= duration + kSideClipBlendOutS) {
            recover("右移片段结束");
        } else {
            const auto pose = s->side_clip.sample(std::min(t, duration));
            const float in_u = pose_fraction(now - run.clip_t0, kSideClipBlendInS);
            float out_u = 0.f;
            if (t > duration) out_u = pose_fraction(now - run.clip_t0 - static_cast<uint64_t>(duration * 1e9f),
                                                    kSideClipBlendOutS);
            for (int i = 0; i < 8; ++i) {
                float target = pose_angle(run.blend_from[i], pose.leg[i], in_u);
                if (out_u > 0.f) target = pose_angle(pose.leg[i], run.return_pos[i], out_u);
                frame.pos[i] = ramp(frame.pos[i], target, kSideClipLegSpeed, .02f);
            }
            float neck = pose_angle(run.blend_neck0, pose.neck, in_u);
            float head = pose_angle(run.blend_head0, pose.head_pitch, in_u);
            if (out_u > 0.f) {
                neck = pose_angle(pose.neck, neck, out_u);
                head = pose_angle(pose.head_pitch, head, out_u);
            }
            frame.neck = ramp(frame.neck, neck, kLateralApproachSpeed, .02f);
            frame.head_pitch = ramp(frame.head_pitch, head, kLateralApproachSpeed, .02f);
            float fade = 1.f;
            if (t < kSideClipWheelFadeS) fade = pose_fraction(now - run.clip_t0, kSideClipWheelFadeS);
            if (t > duration - kSideClipWheelFadeS) {
                const float left = std::max(0.f, duration - t);
                fade = std::min(fade, pose_fraction(static_cast<uint64_t>((kSideClipWheelFadeS - left) * 1e9f),
                                                    kSideClipWheelFadeS));
                fade = 1.f - fade;
            }
            if (t >= duration) fade = 0.f;
            const float wheel_l = fade * pose.wheel_left;
            const float wheel_r = fade * pose.wheel_right;
            frame.wheel_left = ramp(frame.wheel_left, wheel_l, kLateralWheelAccel, .02f);
            frame.wheel_right = ramp(frame.wheel_right, wheel_r, kLateralWheelAccel, .02f);
            frame.running = t < duration;
            frame.send_pos = true;
            publish();
            if (now >= run.next_report) {
                std::printf("右移片段：t=%.2f/%.2f s，轮6/1 %+.2f/%+.2f rad/s。\n",
                            std::min(t, duration), duration, frame.wheel_left, frame.wheel_right);
                run.next_report = now + 1000000000ull;
            }
            return true;
        }
    }

    if (run.mode == LateralRun::Run) {
        run.command_y = ramp(run.command_y, frame.direction * kLateralSpeed, kLateralAccel, .02f);
        LateralAction action;
        if (s->lateral.step(sense, run.command_y, action)) {
            run.motion.step(action, now - run.started);
            s->lateral.remember_wheels(run.motion.wheel[0], run.motion.wheel[1]);
            frame.pos = run.motion.leg;
            frame.wheel_left = run.motion.wheel[0];
            frame.wheel_right = run.motion.wheel[1];
            frame.neck = lateral_fixed_motor(kLateralNeck);
            frame.head_pitch = lateral_fixed_motor(kLateralHeadPitch);
            LateralAction applied{};
            for (int i = 0; i < 8; ++i) {
                const int entity = kLateralLegEntity[i];
                applied[i] = (frame.pos[i] * kLateralSign[entity] - kLateralHome[entity]) / kLateralPosScale;
            }
            applied[8] = frame.wheel_left * kLateralSign[kLateralLeftWheel] / kLateralWheelScale;
            applied[9] = frame.wheel_right * kLateralSign[kLateralRightWheel] / kLateralWheelScale;
            std::array<float, 8> targets{};
            for (int i = 0; i < 8; ++i) targets[i] = lateral_leg_target(i, action[i]);
            frame.log.requested = action;
            frame.log.applied = applied;
            frame.log.target_rad = targets;
            frame.log.sent_rad = frame.pos;
            frame.running = true;
            frame.send_pos = true;
            publish();
            if (now >= run.next_report) {
                std::printf("横移输出：vy=%+.3f m/s，轮6/1 下发 %+.2f/%+.2f、实测 %+.2f/%+.2f rad/s，"
                            "髋9/4 目标 %+.1f/%+.1f°、实测 %+.1f/%+.1f°、反馈 %+.2f/%+.2f N·m。\n",
                            run.command_y, frame.wheel_left, frame.wheel_right,
                            fb[kLateralLeftWheel].velocity, fb[kLateralRightWheel].velocity,
                            rad2deg(frame.pos[1]), rad2deg(frame.pos[5]),
                            rad2deg(fb[kLateralLegEntity[1]].position), rad2deg(fb[kLateralLegEntity[5]].position),
                            fb[kLateralLegEntity[1]].torque, fb[kLateralLegEntity[5]].torque);
                run.next_report = now + 1000000000ull;
            }
            return true;
        }
        recover("推理异常");
    }

    // 不在轮子尚未停住或反馈不可靠时改变腿姿。此时 CAN 仍然发零速。
    if (!fresh || !upright || !braked) {
        run.stable_since = 0;
        frame.send_pos = false;
        publish();  // 立刻覆盖旧策略帧，保留最后的硬件位置目标。
        return true;
    }
    bool arrived = true;
    for (int i = 0; i < 8; ++i) {
        const int entity = kLateralLegEntity[i];
        if (!frame.send_pos) frame.pos[i] = fb[entity].position;
        const float target = run.return_pos[i];
        frame.pos[i] = ramp(frame.pos[i], target, kLateralApproachSpeed, .02f);
        arrived &= std::fabs(frame.pos[i] - target) < .005f && std::fabs(fb[entity].position - target) < .09f &&
                   std::fabs(fb[entity].velocity) < .6f;
    }
    frame.send_pos = true;
    publish();
    if (!arrived || gyro > .6f) run.stable_since = 0;
    else if (!run.stable_since) run.stable_since = now;
    else if (now - run.stable_since >= 160000000 && neutral && std::fabs(pad.axis[6]) < 0.5f && gxy < .18f) {
        Lock lk(s->mu_cmd);
        uint32_t expected = PhLateral;
        if (s->phase.compare_exchange_strong(expected, PhDrive)) {
            for (int i = 0; i < 8; ++i)
                put_deg(s, kLateralId[kLateralLegEntity[i]], rad2deg(run.return_pos[i]), 1.f, s->args.torque);
            s->show_epoch.fetch_add(1);
            std::printf("横移：已回轮行，交还控制权。\n");
        }
    }
    return true;
}

int run(const Args& args) {
    const auto started = std::chrono::system_clock::now();
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::setvbuf(stderr, nullptr, _IOLBF, 0);
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        std::printf("内存没有锁住（%s）。实时节拍仍按时钟走。\n", std::strerror(errno));
    }
    auto state = std::make_unique<State>();
    State* s = state.get();
    s->args = args;
    if (s->args.lateral_right_clip.empty()) s->args.lateral_right_clip = kSideClipDefaultPath;
    std::string err;
    if (!load_yaml(args.config, s->cfg, err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
    }
    // pose_config.yaml 的 torque_nm 作为站立/过渡/髋保护力矩。
    if (s->cfg.torque > 0.0) {
        s->args.torque = static_cast<float>(s->cfg.torque);
        s->args.hip_torque = s->args.torque;
    }
    auto it = s->cfg.poses.find(args.pose);
    if (it == s->cfg.poses.end() || it->second.mask == 0) {
        std::fprintf(stderr, "姿态 %s 没有角度\n", args.pose.c_str());
        return 2;
    }
    s->stand = it->second;
    if (auto unload = s->cfg.poses.find("unload"); unload != s->cfg.poses.end()) s->unload = unload->second;
    if (auto ext = s->cfg.poses.find("extended"); ext != s->cfg.poses.end()) s->extended = ext->second;
    if (auto l = s->cfg.poses.find("lean_left"); l != s->cfg.poses.end()) s->lean_l = l->second;
    if (auto r = s->cfg.poses.find("lean_right"); r != s->cfg.poses.end()) s->lean_r = r->second;
    s->lift_ok = true;
    for (int id : {2, 3, 7, 8}) s->lift_ok = s->lift_ok && s->stand.has(id) && s->extended.has(id);
    s->left_id = args.swap_wheels ? 1 : 6;
    s->right_id = args.swap_wheels ? 6 : 1;
    s->slew_vel = static_cast<float>(std::max(1.5, std::fabs(s->cfg.vel_limit)));
    int wheel_hz = std::clamp(args.wheel_hz, 50, 500);
    int body_hz = std::clamp(args.body_hz, 20, 500);
    s->can_period_ns = 1000000000ull / static_cast<uint64_t>(wheel_hz);
    s->body_period_ns = 1000000000ull / static_cast<uint64_t>(body_hz);
    s->args.iface = args.iface;

    set_policy_logging_enabled(args.diagnostic_logs);
    struct CanLogScope {
        ~CanLogScope() { can_log_close(); }
    } can_log_scope;
    if (args.can_log) can_log_open(args.can_log_id);
    HealthLog health(kHealthLogDir, started, [s] { return motion_log_sample(s); });

    std::printf("轮行实时线程：看门 70、CAN 60、轮子 %d Hz 优先级 50、身体 %d Hz 优先级 40、IMU 30、手柄 20。\n", wheel_hz,
                body_hz);
    std::printf("CAN 线程独占总线。主线程只切换状态和写日志。\n");
    std::printf("RB 头部张望、嘴、灯环、音量、起身和翻滚走伴随程序，关节角仍由这条 CAN 线程发出。\n");

    s->laser_btn = laser_btn_index();
    s->laser.open_line();
    std::printf("激光键：北通 M1 = js 按钮 %d（按住开启，松开关闭；WHEEL_LASER_BTN 可改）。\n", s->laser_btn);

    pthread_t th_pad{};
    pthread_t th_imu{};
    pthread_t th_body{};
    pthread_t th_wheel{};
    pthread_t th_can{};
    pthread_t th_wd{};
    pthread_t th_show{};
    bool up_pad = false, up_imu = false, up_body = false, up_wheel = false, up_can = false, up_wd = false, up_show = false;
    up_pad = start_thread(th_pad, pad_thread, s, "wheel-pad");
    if (!up_pad) {
        std::fprintf(stderr, "手柄线程没起来\n");
        return 1;
    }

    // 服务入口再强制关开一次 PCAN，清掉启动前残留缓冲；随后等 2 秒再扫、再发令。
    std::printf("启动时强制关闭再打开 %s，然后等待 %.0f 秒。\n", args.iface.c_str(), kBootArmS);
    bring_up_can(args.iface, args.config);
    if (!wait_for(s, kBootArmS)) {
        s->phase.store(PhExit);
        if (up_pad) pthread_join(th_pad, nullptr);
        return 0;
    }

    while (g_sig == 0) {
        auto bus = open_motor_bus(args);
        if (!bus->ok()) {
            if (bring_up_can(args.iface, args.config) == 0) {
                if (!wait_for(s, 0.5)) break;
                continue;
            }
            std::fprintf(stderr, "%s。继续等。\n", bus->error().c_str());
            if (!wait_for(s, 1.0)) break;
            continue;
        }
        Feedback found_fb[16]{};
        uint32_t found = scan_bus(*bus, s->cfg.start_id, s->cfg.end_id, found_fb);
        s->online = found;
        if (!pose_ready(*s)) {
            // 关节不齐时先给在线关节卸力：个别电机固件上电自带位置模式（例如 11 号），
            // 不补 STOP 会一直顶住发热。
            for (int id = 1; id <= 15; ++id) {
                if (found & bit(id)) bus->send_stop(id);
            }
            std::fprintf(stderr, "关节还没齐（在线 %s）。\n", mask_text(found).c_str());
            if (!wait_for(s, 0.8)) break;
            continue;
        }
        {
            Lock lk(s->mu_fb);
            for (int id = 1; id <= 15; ++id) {
                if (!(found & bit(id))) continue;
                s->fb[id] = found_fb[id];
            }
        }
        ::usleep(20000);
        s->bus = std::move(bus);
        break;
    }
    if (!s->bus || g_sig) {
        s->phase.store(PhExit);
        if (up_pad) pthread_join(th_pad, nullptr);
        return g_sig ? 0 : 1;
    }
    std::printf("关节在线 %s。左轮 %d，右轮 %d。轮子速度模式，不设圈数。不按 LT ±%.0f rad/s，按住 ±%.0f。\n",
                mask_text(s->online).c_str(), s->left_id, s->right_id, s->args.vmax * 0.5f, s->args.vmax);
    if (!s->lift_ok) std::printf("没有完整的伸直姿态，升降锁定。\n");

    if (!args.no_balance) {
        s->imu = std::make_unique<imu::Lsm6>();
        if (!s->imu->open()) {
            std::printf("IMU 没打开，自平衡/翻滚不可用。\n");
            s->imu.reset();
        } else {
            // 与 Python LSM6 一致：读 locomotion/config/imu_mount.json（R @ v_sensor = v_base）。
            const char* mount_paths[] = {
                "/home/aidlux/cyberDuck/sport_ctrl/locomotion/config/imu_mount.json",
                "/home/aidlux/microDuckPro/sport_ctrl/locomotion/config/imu_mount.json",
            };
            bool mounted = false;
            for (const char* mp : mount_paths) {
                std::ifstream in(mp);
                if (!in) continue;
                std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
                auto pos = text.find("\"R\"");
                if (pos == std::string::npos) continue;
                pos = text.find('[', pos);
                if (pos == std::string::npos) continue;
                float R[9]{};
                int n = 0;
                for (size_t i = pos; i < text.size() && n < 9; ++i) {
                    char* end = nullptr;
                    float v = std::strtof(text.c_str() + i, &end);
                    if (end == text.c_str() + i) continue;
                    R[n++] = v;
                    i = static_cast<size_t>(end - text.c_str()) - 1;
                }
                if (n == 9) {
                    // 可选 axis_sign：[sx,sy,sz]，左/右反了就改 Y 为 -1（保持直立 gz≈-1）。
                    float sign[3] = {1.f, 1.f, 1.f};
                    auto sp = text.find("\"axis_sign\"");
                    if (sp != std::string::npos) {
                        sp = text.find('[', sp);
                        int sn = 0;
                        for (size_t i = sp; sp != std::string::npos && i < text.size() && sn < 3; ++i) {
                            char* end = nullptr;
                            float v = std::strtof(text.c_str() + i, &end);
                            if (end == text.c_str() + i) continue;
                            sign[sn++] = (v < 0.f) ? -1.f : 1.f;
                            i = static_cast<size_t>(end - text.c_str()) - 1;
                        }
                    }
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c) R[r * 3 + c] *= sign[r];
                    s->imu->set_mount(R);
                    std::printf("IMU 安装阵已加载 %s（axis_sign %.0f %.0f %.0f）。\n", mp, sign[0], sign[1],
                                sign[2]);
                    mounted = true;
                    break;
                }
            }
            if (!mounted) std::printf("IMU 安装阵未找到，用单位阵。\n");
            auto sample = s->imu->read_raw();
            if (sample.ok) {
                std::printf("IMU 当前重力 %+0.3f %+0.3f %+0.3f（卸力直立应约 0 0 -1；左侧着地 gy>0，右侧 gy<0）。\n",
                            sample.gravity[0], sample.gravity[1], sample.gravity[2]);
            }
            std::printf("IMU 已打开。Pitch LQR 默认关，轮子停稳后短按 Y 切换。\n");
        }
    }
    if (s->getup.load("/home/aidlux/cyberDuck/sport_ctrl/policies/倒地起身/actor_1999.bin")) {
        std::printf("起身策略已载入 倒地起身/1999。推理一直在跑。倒地后按 LB 才执行，再按 LB 退出。\n");
    } else {
        std::printf("起身策略没载入（%s）。\n", s->getup.reason().c_str());
    }
    if (s->roll.load("/home/aidlux/cyberDuck/sport_ctrl/policies/cyberduck_v2_roulade_nophase_best/actor_3250.bin")) {
        std::printf("向前翻滚 nophase/3250 已载入（actor 46，无 phase）。符号对齐 check_joint_signs。按住 LT+上：先到仿真默认姿态，再推理 5 秒。力矩 2 N·m，速度 150 RPM。\n");
    } else {
        std::printf("向前翻滚没载入（%s）。\n", s->roll.reason().c_str());
    }
    if (!s->imu || args.wheel_hz != 100 || args.swap_wheels) {
        std::fprintf(stderr, "右移片段禁用：需要 IMU、100 Hz CAN 节拍和原厂左右轮接线。\n");
        s->args.lateral_right_clip.clear();
    } else if (s->side_clip.load(s->args.lateral_right_clip)) {
        std::printf("平移策略已关闭。右移播放片段：%s（%.2f s）。起点缓冲 %.1f s，结束缓冲 %.1f s，腿速不超过 %.0f rad/s。"
                    "站稳后按下 RT + 方向键右即播放，不用一直按。\n",
                    s->side_clip.path().c_str(), s->side_clip.duration(), kSideClipBlendInS, kSideClipBlendOutS,
                    kSideClipLegSpeed);
    } else {
        std::fprintf(stderr, "右移片段没载入（%s）。普通轮行仍可用。\n", s->side_clip.reason().c_str());
        s->args.lateral_right_clip.clear();
    }
    std::printf("驾驶和翻滚中摇杆、B 卸力保持有效。CAN 重连后收到有效位置回包，不触发保护卸力。\n");
    s->phase.store(PhWait);
    // 启动时已强制重启 PCAN 并等过一轮；这里再留一个短窗口，避免扫完立刻推指令。
    s->cmd_ready_ns.store(mono_ns() + static_cast<uint64_t>(kBootArmS * 1e9f));
    if (s->imu) up_imu = start_thread(th_imu, imu_thread, s, "wheel-imu");
    up_body = start_thread(th_body, body_thread, s, "wheel-body");
    up_wheel = start_thread(th_wheel, wheel_thread, s, "wheel-speed");
    up_can = start_thread(th_can, can_thread, s, "wheel-can");
    up_wd = start_thread(th_wd, wd_thread, s, "wheel-wd");
    up_show = start_thread(th_show, show_thread, s, "wheel-show");
    if (!up_body || !up_wheel || !up_can || !up_wd) {
        std::fprintf(stderr, "实时线程没起齐，退出。\n");
        s->phase.store(PhExit);
    } else {
        wait_for(s, 0.05);
        std::printf("优先级：CAN %s，轮子 %s，身体 %s，IMU %s，手柄 %s，看门 %s。\n", fifo_text(s->fifo_can.load()),
                    fifo_text(s->fifo_wheel.load()), fifo_text(s->fifo_body.load()), fifo_text(s->fifo_imu.load()),
                    fifo_text(s->fifo_pad.load()), fifo_text(s->fifo_wd.load()));
        if (s->fifo_can.load() < 0 || s->fifo_wheel.load() < 0) {
            std::printf("没有拿到 SCHED_FIFO。用 root 启动才能保证电机节拍不被日志和手柄抢走。\n");
        }
        std::printf("PCAN 已强制重启。再等 %.0f 秒后才接受 Y / LT+上 / LB。\n", kBootArmS);
    }

    bool announced = false;
    bool y_down = false;
    double y_t0 = 0;
    bool y_block = false;
    bool auto_once = false;
    bool speed_checked = false;
    bool arm_announced = false;
    int last_gear = -1;
    int last_frozen = 0;
    int last_lean = 0;
    PitchMode last_pitch_mode = PitchMode::Off;
    uint32_t last_edge_b = 0;
    uint32_t last_edge_y = 0;
    double last_b_s = -1e9;
    bool was_connected = false;
    bool was_bogus = false;
    double next_print = 0;
    double next_log = 0;
    // 策略主循环锁 50 Hz，避免 nanosleep(20ms) 叠加上次耗时掉到 ~43 Hz。
    constexpr uint64_t kPolicyPeriodNs = 20000000ull;
    timespec policy_next{};
    clock_gettime(CLOCK_MONOTONIC, &policy_next);
    add_ns(policy_next, kPolicyPeriodNs);
    FILE* log = nullptr;
    auto close_log = [&]() {
        if (!log) return;
        std::fflush(log);
        std::fclose(log);
        log = nullptr;
    };
    auto handle_b = [&](const PadSnap& pad, uint32_t ph) -> bool {
        const bool can_park = (ph == PhDrive || ph == PhLateral || ph == PhSlew || ph == PhSettle) &&
                              !s->roll_on.load() && !s->getup_on.load();
        const auto action = unload_b_action(last_edge_b, pad.edge_b, can_park);
        if (action == BAction::None) return false;
        last_edge_b = pad.edge_b;
        const double now = mono_s();
        // 仅待机重发 STOP 时防抖；过渡中的第二次按键不能被过滤。
        if (ph == PhWait && now - last_b_s < kBCooldownS) return true;
        last_b_s = now;
        close_log();
        announced = false;
        y_down = false;
        y_block = pad.y_held;
        if (action == BAction::GoToUnload) {
            if (!park_for_unload(s, ph, pad.edge_b)) return true;
            last_edge_b = copy_pad(s).edge_b;
            last_b_s = mono_s();
        } else {
            std::printf("B：在当前位置直接卸力。\n");
        }
        release_torque(s);
        return true;
    };
    auto cmds_ready = [&]() -> bool {
        uint64_t ready = s->cmd_ready_ns.load();
        if (ready == 0 || mono_ns() >= ready) return true;
        double left = static_cast<double>(ready - mono_ns()) * 1e-9;
        std::printf("还要再等 %.1f 秒，CAN 刚起来先别推指令。\n", left);
        return false;
    };
    auto start_slew = [&]() -> bool {
        if (!cmds_ready()) return false;
        health.set_active(true);
        std::printf("开始进入轮行姿态 %s。\n", args.pose.c_str());
        s->estop.store(1);
        cancel_skills(s);
        const uint32_t b_edge = last_edge_b;
        auto abort_pose = [&]() {
            const PadSnap pad = copy_pad(s);
            // 链路保护已负责停止；未收到 B 不再补发一轮卸力。
            if (!g_sig && pad.edge_b != b_edge) {
                handle_b(pad, s->phase.load());
            }
            health.set_active(false);
            return false;
        };
        if (!fill_job(s, s->stand, args.torque, s->slew_vel, std::max(0.5, s->cfg.transition_s), b_edge)) {
            return abort_pose();
        }
        s->phase.store(PhSettle);
        std::printf("保持目标角。\n");
        if (!wait_pose(s, PhSettle, b_edge, 0.6)) return abort_pose();
        s->estop.store(0);
        s->drive_t0_ns.store(mono_ns());
        s->torque_off.store(0);
        speed_checked = false;
        arm_announced = false;
        last_gear = -1;
        s->phase.store(PhDrive);
        close_log();
        if (args.diagnostic_logs) {
            make_diagnostic_log_dir();
            std::time_t wall = std::time(nullptr);
            std::tm tm{};
            localtime_r(&wall, &tm);
            char stamp[32];
            std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
            std::string path = std::string(kDiagnosticLogDir) + "/drive_cpp_" + stamp + ".csv";
            log = std::fopen(path.c_str(), "w");
            if (log) {
                prune_csv_logs(kDiagnosticLogDir, "drive_cpp_", 10);
                std::fprintf(log, "t_s,fwd,turn,spin,gear,height_u,roll_u,cmd_l,cmd_r,fb_l,fb_r,tor_l,tor_r,voltage_v,battery_pct,lean,hip,balance,can_us,wheel_us,late_can,late_wheel,tx_fail,pitch_rate_deg_s,pitch_speed_scale,pitch_mode,accel_fusion,wheel_cmd_accel_rad_s2\n");
                std::printf("驾驶日志 %s\n", path.c_str());
            }
        }
        last_pitch_mode = PitchMode::Off;
        std::printf("已站稳。前 %.0f 秒轮速为 0。左摇杆前进和转弯，右摇杆上下升降。\n", kSpeedArmS);
        if (s->side_clip.ready()) std::printf("按下 RT + 方向键右即播放右移序列，不用一直按。按 B 中止。左移关闭。\n");
        else std::printf("未配置右移片段：右摇杆左右仍用于原地自转。\n");
        std::printf("RB 开关头部张望。%sX 切灯。十字键上下调音量，左右侧倾。LB 起身，LT+上向前翻滚。短按 Y 切换平衡。\n",
                    s->side_clip.ready() ? "" : "RT 张嘴并鸭叫。");
        std::printf("默认半速，按住 LT 全速。短按 Y 开关自平衡。B 先到卸力姿态，再按 B 直接卸力。Ctrl+C 退出。\n");
        next_print = mono_s();
        next_log = mono_s();
        return true;
    };

    while (s->phase.load() != PhExit && g_sig < 2) {
        if (g_sig >= 1) break;
        uint32_t ph = s->phase.load();
        if (ph == PhWait || ph == PhStop) health.set_active(false);
        PadSnap pad = copy_pad(s);
        if (pad.connected != was_connected) {
            was_connected = pad.connected;
            if (pad.connected) std::printf("手柄已接入 %s（%s）。\n", pad.path, pad.xbox ? "Xbox" : "北通");
            else std::printf("手柄断开，轮子保持当前位置。\n");
        }
        if (pad.bogus != was_bogus) {
            was_bogus = pad.bogus;
            std::printf("%s\n", pad.bogus ? "手柄模式异常，本帧指令作废。" : "手柄摇杆已恢复。");
        }
        if (handle_b(pad, ph)) continue;
        tick_roll(s);
        tick_getup(s);
        if (tick_lateral(s, pad, ph)) {
            last_edge_y = pad.edge_y;
            pace(policy_next, kPolicyPeriodNs, nullptr);
            continue;
        }
        if (ph == PhWait) {
            if (!announced) {
                std::printf("轮行待机。长按 Y %.0f 秒进入轮行，Ctrl+C 退出。\n", kYHoldS);
                announced = true;
            }
            if (args.no_wait_y && !auto_once) {
                auto_once = true;
                if (!start_slew()) announced = false;
                continue;
            }
            if (pad.y_held && !y_block) {
                if (!y_down) {
                    y_down = true;
                    y_t0 = mono_s();
                } else if (mono_s() - y_t0 >= kYHoldS) {
                    y_down = false;
                    y_block = true;
                    last_edge_y = pad.edge_y;
                    if (!start_slew()) announced = false;
                }
            } else {
                y_down = false;
                if (!pad.y_held) y_block = false;
            }
        } else if (ph == PhDrive) {
            if (pad.edge_y != last_edge_y) {
                last_edge_y = pad.edge_y;
                const auto fl = copy_fb(s, s->left_id), fr = copy_fb(s, s->right_id);
                const auto imu = copy_imu(s);
                const uint64_t stamp = mono_ns();
                const uint64_t pitch_hb = s->pitch_hb_ns.load();
                const auto wheel_stopped = [&](const Feedback& f) {
                    return f.t_pos_ns && !age_exceeds(stamp, f.t_pos_ns, 300000000ull) &&
                           std::fabs(f.velocity) < 0.5f;
                };
                const bool on = s->balance_on.load() != 0;
                if (s->getup_on.load() || s->roll_on.load()) {
                    std::printf("动作策略运行中，不能切换 Pitch LQR。\n");
                } else if (!on && !s->imu) {
                    std::printf("没有 IMU，Pitch LQR 不能开。\n");
                } else if (!on && (!s->stand.has(3) || !s->stand.has(8) ||
                                   (s->online & (bit(3) | bit(8))) != (bit(3) | bit(8)))) {
                    std::printf("当前姿态没有两个在线的髋 Pitch 关节，Pitch LQR 不能开。\n");
                } else if (deadzone(pad.fwd) != 0.f || deadzone(pad.turn) != 0.f || deadzone(pad.spin) != 0.f ||
                           !wheel_stopped(fl) || !wheel_stopped(fr) || std::fabs(load_f(s->cmd_l_bits)) > 0.05f ||
                           std::fabs(load_f(s->cmd_r_bits)) > 0.05f) {
                    std::printf("先松开摇杆，等两轮停稳再切换 Pitch LQR。\n");
                } else if (on) {
                    s->balance_on.store(0);
                    std::printf("Y：退出 Pitch LQR，髋补偿回零。\n");
                } else if (s->pitch_mode.load() != PitchMode::Off || !s->pitch_ready.load() ||
                           !pitch_hb || age_exceeds(stamp, pitch_hb, 100000000ull) || !imu.stamp_ns ||
                           age_exceeds(stamp, imu.stamp_ns, kPitchFreshNs)) {
                    std::printf("IMU 数据不可用或机身未接近直立静止，Pitch LQR 未启用。\n");
                } else {
                    s->balance_on.store(1);
                    const float cap = std::min(args.accel, args.balance_accel.value_or(args.accel));
                    std::printf("Y：开启 Pitch LQR，稳定时轮速斜坡 %.1f rad/s²，保护时上限 %.1f rad/s²。\n",
                                cap, std::min(cap, kPitchGuardAccel));
                }
            }
            const PitchMode pitch_mode = s->pitch_mode.load();
            if (pitch_mode != last_pitch_mode) {
                last_pitch_mode = pitch_mode;
                if (pitch_mode == PitchMode::ImuLost || pitch_mode == PitchMode::TiltStop) {
                    std::printf("%s。故障锁存；停稳后短按 Y 退出，恢复直立后再短按 Y 开启。\n",
                                pitch_mode_text(pitch_mode));
                }
            }
            double now = mono_s();
            if (!speed_checked && now - static_cast<double>(s->drive_t0_ns.load()) * 1e-9 > 0.6) {
                Feedback fl = copy_fb(s, s->left_id);
                Feedback fr = copy_fb(s, s->right_id);
                bool fresh = fl.t_pos_ns && fr.t_pos_ns && mono_ns() - fl.t_pos_ns < 300000000ull &&
                             mono_ns() - fr.t_pos_ns < 300000000ull;
                if (fresh) {
                    speed_checked = true;
                    float vl = fl.velocity * wheel_sign(s->left_id);
                    float vr = fr.velocity * wheel_sign(s->right_id);
                    if (std::fabs(vl) > 1.f || std::fabs(vr) > 1.f) {
                        std::fprintf(stderr, "轮子没有停住：左%+.2f 右%+.2f rad/s，取消驾驶。\n", vl, vr);
                        close_log();
                        if (!release_torque(s) || g_sig) break;
                        announced = false;
                        continue;
                    }
                    std::printf("轮子已停住（左%+.2f 右%+.2f rad/s）。\n", vl, vr);
                } else if (now - static_cast<double>(s->drive_t0_ns.load()) * 1e-9 > 1.5) {
                    speed_checked = true;
                    std::printf("还没读到轮速反馈，继续保持，摇杆仍要等满 %.0f 秒。\n", kSpeedArmS);
                }
            }
            if (!arm_announced && mono_ns() - s->drive_t0_ns.load() >= static_cast<uint64_t>(kSpeedArmS * 1e9f)) {
                arm_announced = true;
                std::printf("轮速已解锁。\n");
            }
            if (pad.gear != last_gear) {
                last_gear = pad.gear;
                std::printf("%s：上限 ±%.0f rad/s\n", pad.gear ? "全速" : "半速", args.vmax * (pad.gear ? 1.f : 0.5f));
            }
            int frozen = s->hip_frozen.load();
            if (frozen != last_frozen) {
                last_frozen = frozen;
                if (frozen) std::printf("髋力矩已顶住，补偿停在 %+.1f°。\n", load_f(s->hip_bits));
            }
            int lean = s->lean_dir.load();
            if (lean != last_lean) {
                last_lean = lean;
                if (lean == 0) std::printf("侧倾回中。\n");
                else std::printf("侧倾：%s（%s）。\n", lean > 0 ? "向右" : "向左", pad.lt ? "满幅" : "半幅");
            }
            if (log && now >= next_log) {
                Feedback fl = copy_fb(s, s->left_id);
                Feedback fr = copy_fb(s, s->right_id);
                float volts = load_f(s->bus_v_bits);
                float pct = load_f(s->batt_pct_bits);
                std::fprintf(log, "%.3f,%.3f,%.3f,%.3f,%d,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.1f,%.2f,%.2f,%d,%u,%u,%u,%u,%u,%.2f,%.3f,%u,%d,%.3f\n",
                             now - static_cast<double>(s->drive_t0_ns.load()) * 1e-9, pad.fwd, pad.turn, pad.spin, pad.gear,
                             load_f(s->height_bits), load_f(s->roll_bits), load_f(s->cmd_l_bits), load_f(s->cmd_r_bits),
                             fl.velocity * wheel_sign(s->left_id), fr.velocity * wheel_sign(s->right_id),
                             fl.torque * wheel_sign(s->left_id), fr.torque * wheel_sign(s->right_id), volts, pct,
                             load_f(s->lean_bits), load_f(s->hip_bits), s->balance_on.load() ? 1 : 0, s->can_us.load(),
                             s->wheel_us.load(), s->late_can.load(), s->late_wheel.load(), s->tx_fail.load(),
                             load_f(s->pitch_rate_bits), load_f(s->pitch_speed_bits), static_cast<unsigned>(pitch_mode),
                             s->pitch_accel_used.load() ? 1 : 0, load_f(s->wheel_accel_bits));
                next_log = now + 0.05;
            }
            if (now >= next_print) {
                Feedback fl = copy_fb(s, s->left_id);
                Feedback fr = copy_fb(s, s->right_id);
                float volts = load_f(s->bus_v_bits);
                float pct = load_f(s->batt_pct_bits);
                std::printf("t=%5.1f  杆 %+.2f/%+.2f/%+.2f  升降 %.2f 侧倾 %+.2f 前倾 %+.1f 补偿 %+.1f  %s  "
                            "轮令 %+.2f/%+.2f  反馈 %+.2f/%+.2f  %.1fV %.0f%%  CAN %u us 迟到 %u/%u 发送失败 %u  tx %d\n",
                            now - static_cast<double>(s->drive_t0_ns.load()) * 1e-9, pad.fwd, pad.turn, pad.spin,
                            load_f(s->height_bits), load_f(s->roll_bits), load_f(s->lean_bits), load_f(s->hip_bits),
                            pitch_mode_text(pitch_mode), load_f(s->cmd_l_bits), load_f(s->cmd_r_bits),
                            fl.velocity * wheel_sign(s->left_id), fr.velocity * wheel_sign(s->right_id), volts, pct,
                            s->can_us.load(), s->late_can.load(), s->late_wheel.load(), s->tx_fail.load(),
                            read_counter(args.iface, "tx_packets"));
                next_print = now + 0.5;
            }
        }
        pace(policy_next, kPolicyPeriodNs, nullptr);
    }

    health.set_active(false);
    close_log();
    if (s->phase.load() != PhExit) {
        begin_stop(s);
        const timespec stop_ts{0, 100000000};
        nanosleep(&stop_ts, nullptr);
    }
    s->phase.store(PhExit);
    if (up_wheel) pthread_join(th_wheel, nullptr);
    if (up_body) pthread_join(th_body, nullptr);
    if (up_imu) pthread_join(th_imu, nullptr);
    if (up_pad) pthread_join(th_pad, nullptr);
    if (up_can) pthread_join(th_can, nullptr);
    if (up_wd) pthread_join(th_wd, nullptr);
    if (up_show) pthread_join(th_show, nullptr);
    s->laser.set(false);
    s->laser.close_line();
    std::printf("已退出。\n");
    return 0;
}

}  // namespace wheel
