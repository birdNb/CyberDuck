#include "wheel/bus.hpp"
#include "wheel/can_log.hpp"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <dirent.h>
#include <fcntl.h>
#include <time.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>

namespace wheel {
namespace {

constexpr uint64_t kRxStaleNs = 5000000000ull;         // 1.2 s without a reply -> link stuck
constexpr uint64_t kRecoverBackoffNs = 8000000000ull;  // at most one recovery per 8 s
constexpr uint64_t kMinTxSinceRx = 30;                 // some traffic before judging
constexpr uint64_t kRecoverCooldownNs = 4000000000ull;

uint64_t mono_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

// Link health must survive Bus objects being recreated by the caller's reconnect loop,
// so the watchdog state lives at file scope instead of inside the instance.
struct LinkState {
    std::mutex mu;
    uint64_t last_rx_ns = 0;
    uint64_t tx_since_rx = 0;
    uint64_t last_recover_ns = 0;
    uint64_t recover_count = 0;
    uint64_t tx_frames = 0;
    uint64_t rx_frames = 0;
    uint64_t rx_errors = 0;
    uint32_t recover_streak = 0;
};

LinkState g_link;

int16_t read_i16(const uint8_t* p) {
    return static_cast<int16_t>(p[0] | (p[1] << 8));
}

void write_i16(uint8_t* p, int16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

int reply_id(uint32_t arb) {
    if ((arb & ~0x7F00u) != 0x10000u) return 0;
    return static_cast<int>((arb >> 8) & 0x7F);
}

bool read_sysfs(const std::string& path, std::string& out) {
    int fd = ::open(path.c_str(), O_RDONLY);
    if (fd < 0) return false;
    char buf[64] = {0};
    ssize_t n = ::read(fd, buf, sizeof(buf) - 1);
    ::close(fd);
    if (n <= 0) return false;
    out.assign(buf, static_cast<size_t>(n));
    while (!out.empty() && (out.back() == '\n' || out.back() == ' ')) out.pop_back();
    return true;
}

bool write_sysfs(const std::string& path, const std::string& value) {
    int fd = ::open(path.c_str(), O_WRONLY);
    if (fd < 0) return false;
    ssize_t n = ::write(fd, value.data(), value.size());
    ::close(fd);
    return n == static_cast<ssize_t>(value.size());
}

// Locate the PCAN-USB (idVendor 0c72) device name in the USB tree, e.g. "2-1".
std::string find_pcan_device() {
    DIR* dir = ::opendir("/sys/bus/usb/devices");
    if (dir == nullptr) return {};
    std::string found;
    while (dirent* ent = ::readdir(dir)) {
        std::string name = ent->d_name;
        if (name == "." || name == "..") continue;
        std::string vendor;
        if (!read_sysfs("/sys/bus/usb/devices/" + name + "/idVendor", vendor)) continue;
        if (vendor == "0c72") {
            found = name;
            break;
        }
    }
    ::closedir(dir);
    return found;
}

bool iface_present(const std::string& iface) { return if_nametoindex(iface.c_str()) != 0; }

void describe_error_frame(const can_frame& f, char* out, size_t cap) {
    unsigned cls = f.can_id & CAN_ERR_MASK;
    const char* what = "error frame";
    if (cls & CAN_ERR_BUSOFF) what = "bus-off (no node / wiring)";
    else if (cls & CAN_ERR_BUSERROR) what = "bus error";
    else if (cls & CAN_ERR_ACK) what = "ACK error (no node acked)";
    else if (cls & CAN_ERR_TX_TIMEOUT) what = "tx timeout";
    else if (cls & CAN_ERR_LOSTARB) what = "lost arbitration";
    else if (cls & CAN_ERR_RESTARTED) what = "controller restarted";
    else if (cls & CAN_ERR_CRTL) what = "controller state error";
    else if (cls & CAN_ERR_PROT) what = "protocol error";
    else if (cls & CAN_ERR_TRX) what = "transceiver error";
    std::snprintf(out, cap, "%s", what);
}

// Re-enumerate the USB device and rebuild the SocketCAN interface.
// Caller must hold g_link.mu.
bool do_recover_locked(const std::string& iface) {
    const uint64_t now = mono_ns();
    uint64_t backoff = kRecoverBackoffNs;
    for (uint32_t i = 1; i < g_link.recover_streak && i < 5; ++i) backoff <<= 1;
    if (backoff > 120000000000ull) backoff = 120000000000ull;
    if (now - g_link.last_recover_ns < backoff) return false;
    ++g_link.recover_streak;
    g_link.last_recover_ns = now;
    ++g_link.recover_count;

    std::fprintf(stderr, "[CAN] watchdog: USB re-enumeration for %s (count %llu)\n",
                 iface.c_str(), static_cast<unsigned long long>(g_link.recover_count));
    std::fflush(stderr);

    const std::string dev = find_pcan_device();
    if (!dev.empty()) {
        write_sysfs("/sys/bus/usb/drivers/usb/unbind", dev);
        ::usleep(300000);
        write_sysfs("/sys/bus/usb/drivers/usb/bind", dev);
        for (int i = 0; i < 60 && !iface_present(iface); ++i) ::usleep(50000);
    }
    if (!iface_present(iface)) {
        ::system("modprobe peak_usb >/dev/null 2>&1");
        ::usleep(300000);
    }
    char cmd[256];
    std::snprintf(cmd, sizeof(cmd),
                  "/home/aidlux/cyberDuck/motor/setup_can0.sh %s >/dev/null 2>&1", iface.c_str());
    if (::system(cmd) != 0) {
        std::snprintf(cmd, sizeof(cmd),
                      "ip link set %s up type can bitrate 1000000 sample-point 0.875 restart-ms 100 "
                      ">/dev/null 2>&1",
                      iface.c_str());
        ::system(cmd);
    }
    ::usleep(150000);
    g_link.tx_since_rx = 0;
    g_link.last_rx_ns = mono_ns();
    return true;
}

}  // namespace

DecodeResult decode_feedback(Feedback& fb, const uint8_t* data, int dlc, uint64_t now_ns) {
    DecodeResult r;
    if (data == nullptr || dlc < 1) return r;
    fb.t_rx_ns = now_ns;
    const uint8_t cmd = data[0];
    if (cmd == 0x0E && dlc >= 8) {
        fb.fault = data[1];
        fb.raw_pos = read_i16(data + 2);
        fb.position = static_cast<float>(pos_from_int(fb.raw_pos));
        fb.velocity = static_cast<float>(vel_from_int(read_i16(data + 4)));
        fb.torque = static_cast<float>(tqe_from_int(read_i16(data + 6)));
        fb.t_pos_ns = now_ns;
        r.any = true;
        r.position = true;
        return r;
    }
    // New firmware bus voltage: query 0x0F, bytes[1..2] little-endian int16, 0.1 V per LSB.
    if (cmd == 0x0F && dlc >= 3) {
        fb.voltage = static_cast<float>(read_i16(data + 1)) * 0.1f;
        r.any = true;
        return r;
    }
    // Legacy 0x0D: mode, fault, voltage at offset 3. New firmware reports 0 here.
    if (cmd == 0x0D && dlc >= 5) {
        fb.mode = data[1];
        fb.fault = data[2];
        float v = static_cast<float>(read_i16(data + 3)) * 0.1f;
        if (v > 5.f) fb.voltage = v;
        r.any = true;
        return r;
    }
    if (cmd == 0x04 || cmd == 0x05 || cmd == 0x07 || cmd == 0x03) {
        r.any = true;
        return r;
    }
    return r;
}

Bus::Bus(const std::string& iface) : iface_(iface) {
    {
        std::lock_guard<std::mutex> lk(g_link.mu);
        if (g_link.last_rx_ns == 0) g_link.last_rx_ns = mono_ns();
    }
    open_socket();
}

Bus::~Bus() { close_socket(); }

bool Bus::open_socket() {
    close_socket();
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) {
        error_ = "open CAN socket failed";
        return false;
    }
    ifreq ifr{};
    std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", iface_.c_str());
    if (ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
        error_ = iface_ + " not found (PCAN-USB missing?)";
        close_socket();
        return false;
    }
    // SIOCGIFFLAGS 与 SIOCGIFINDEX 共用 ifreq 的同一段 union，读 flags 会覆盖 ifindex，
    // 所以必须先把 index 存下来（原版是再读一次 SIOCGIFINDEX）。
    const int ifindex = ifr.ifr_ifindex;
    if (ioctl(fd_, SIOCGIFFLAGS, &ifr) == 0 && !(ifr.ifr_flags & IFF_UP)) {
        error_ = iface_ + " is DOWN, run motor/setup_can0.sh";
        close_socket();
        return false;
    }
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifindex;
    if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        error_ = "bind " + iface_ + " failed";
        close_socket();
        return false;
    }
    int loopback = 0;
    setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback));
    int own = 0;
    setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &own, sizeof(own));
    int flags = fcntl(fd_, F_GETFL, 0);
    if (flags >= 0) fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
    error_.clear();
    return true;
}

void Bus::close_socket() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

void Bus::note_rx(uint64_t now_ns) {
    std::lock_guard<std::mutex> lk(g_link.mu);
    g_link.last_rx_ns = now_ns;
    g_link.tx_since_rx = 0;
    ++g_link.rx_frames;
    if (g_link.last_recover_ns != 0 && now_ns - g_link.last_recover_ns < 5000000000ull) {
        g_link.recover_streak = 0;
    }
}

uint64_t Bus::rx_age_ms(uint64_t now_ns) const {
    std::lock_guard<std::mutex> lk(g_link.mu);
    if (g_link.last_rx_ns == 0) return UINT64_MAX;
    return (now_ns - g_link.last_rx_ns) / 1000000ull;
}

bool Bus::recover() {
    std::lock_guard<std::mutex> lk(g_link.mu);
    if (!do_recover_locked(iface_)) return false;
    if (!open_socket()) {
        std::fprintf(stderr, "[CAN] recovery failed: %s\n", error_.c_str());
        std::fflush(stderr);
        return false;
    }
    std::fprintf(stderr, "[CAN] recovered, %s is back up\n", iface_.c_str());
    std::fflush(stderr);
    return true;
}

// Called on every poll. If we have been sending but hearing nothing, re-enumerate the adapter.
void Bus::watchdog(uint64_t now_ns) {
    bool trigger = false;
    {
        std::lock_guard<std::mutex> lk(g_link.mu);
        // MAXAUTO: at most 5 automatic recoveries per run
        if (g_link.recover_count >= 5) return;
        if (g_link.tx_since_rx >= kMinTxSinceRx &&
            now_ns - g_link.last_rx_ns >= kRxStaleNs &&
            now_ns - g_link.last_recover_ns >= kRecoverCooldownNs) {
            trigger = true;
        }
    }
    if (!trigger) return;
    {
        std::lock_guard<std::mutex> lk(g_link.mu);
        do_recover_locked(iface_);
    }
    open_socket();
}

bool Bus::send(int id, const uint8_t* data, int len) {
    if (fd_ < 0 || data == nullptr || len < 1 || len > 8) return false;
    can_frame frame{};
    frame.can_id = (0x18000u | (static_cast<uint32_t>(id) & 0x7Fu)) | CAN_EFF_FLAG;
    frame.can_dlc = static_cast<uint8_t>(len);
    std::memcpy(frame.data, data, len);
    for (int i = 0; i < 3; ++i) {
        ssize_t n = ::write(fd_, &frame, sizeof(frame));
        if (n == static_cast<ssize_t>(sizeof(frame))) {
            {
                std::lock_guard<std::mutex> lk(g_link.mu);
                ++g_link.tx_frames;
                ++g_link.tx_since_rx;
            }
            can_log_tx(id, data, len);
            return true;
        }
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != ENOBUFS) return false;
        ::usleep(100);
    }
    return false;
}

bool Bus::send_stop(int id) {
    // Only after the unload pose is reached. Query 0x00 so stop frames do not flood the bus.
    const uint8_t d[2] = {0x01, 0x00};
    return send(id, d, 2);
}

bool Bus::send_zero(int id) {
    // First byte 0x03 leaves position mode and faults the new firmware. Do not send.
    (void)id;
    return true;
}

bool Bus::send_position(int id, int16_t raw_pos, float vel_rad_s, float torque_nm, uint8_t query) {
    uint8_t d[8] = {0x1F, query};
    write_i16(d + 2, raw_pos);
    write_i16(d + 4, vel_to_int(vel_rad_s));
    write_i16(d + 6, tqe_to_int(torque_nm));
    return send(id, d, 8);
}

bool Bus::send_velocity(int id, float vel_rad_s) {
    // Velocity mode is 4 bytes only; extra bytes make the whole frame invalid.
    uint8_t d[4] = {0x1C, 0x00};
    write_i16(d + 2, vel_to_int(vel_rad_s));
    return send(id, d, 4);
}

bool Bus::send_status(int id) {
    const uint8_t d[2] = {0x00, 0x0E};
    return send(id, d, 2);
}

bool Bus::send_temp(int id) {
    const uint8_t d[2] = {0x00, 0x0C};
    return send(id, d, 2);
}

bool Bus::send_voltage(int id) {
    // New firmware uses 0x0F for bus voltage; legacy 0x0D reads 0.
    const uint8_t d[2] = {0x00, 0x0F};
    return send(id, d, 2);
}

bool Bus::send_ping(int id) {
    const uint8_t d[2] = {0x00, 0x04};
    return send(id, d, 2);
}

bool Bus::send_periodic_off(int id) {
    // First byte 0x03 would switch mode; do not send at boot.
    (void)id;
    return true;
}

bool Bus::poll(Frame& out, int timeout_ms) {
    const uint64_t now = mono_ns();
    watchdog(now);
    if (fd_ < 0) return false;

    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    int rc = ::poll(&pfd, 1, timeout_ms);
    if (rc <= 0) return false;

    can_frame frame{};
    ssize_t n = ::read(fd_, &frame, sizeof(frame));
    if (n != static_cast<ssize_t>(sizeof(frame))) return false;

    if (frame.can_id & CAN_ERR_FLAG) {
        std::lock_guard<std::mutex> lk(g_link.mu);
        ++g_link.rx_errors;
        describe_error_frame(frame, last_error_, sizeof(last_error_));
        out.id = -1;
        out.dlc = 0;
        return true;
    }

    const uint32_t arb = frame.can_id & CAN_EFF_MASK;
    out.id = reply_id(arb);
    out.dlc = frame.can_dlc > 8 ? 8 : frame.can_dlc;
    std::memcpy(out.data, frame.data, out.dlc);
    if (out.id > 0) {
        note_rx(now);
        can_log_rx(out.id, arb, out.data, out.dlc);
    }
    return true;
}

void Bus::drain() {
    Frame frame;
    for (int i = 0; i < 128; ++i) {
        if (!poll(frame, 0)) return;
    }
}

}  // namespace wheel
