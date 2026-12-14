#include "motor/ht_bus.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <spawn.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <unordered_map>

namespace motor::ht {
namespace {

constexpr uint64_t kRxStaleNs = 5000000000ull;
constexpr uint64_t kRecoveryBaseNs = 8000000000ull;
constexpr uint64_t kMinTxWithoutRx = 30;

uint64_t mono_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

// Keep the retry limit when the caller closes and recreates the bus.
struct RecoveryState {
    uint64_t last_rx_ns = mono_ns();
    uint64_t tx_without_rx = 0;
    uint64_t last_attempt_ns = 0;
    unsigned attempts = 0;
    unsigned streak = 0;
};

std::mutex recovery_mu;
std::unordered_map<std::string, RecoveryState> recovery_by_iface;

std::string pcan_usb_device(const std::string& iface) {
    const std::string link = "/sys/class/net/" + iface + "/device";
    char* resolved = ::realpath(link.c_str(), nullptr);
    if (!resolved) return {};
    std::string path(resolved);
    std::free(resolved);
    const auto slash = path.rfind('/');
    if (slash == std::string::npos) return {};
    const auto interface = path.substr(slash + 1);
    if (interface.find(':') == std::string::npos) return {};
    const auto parent = path.substr(0, slash);
    std::string vendor;
    std::ifstream(parent + "/idVendor") >> vendor;
    if (vendor != "0c72") return {};
    return parent.substr(parent.rfind('/') + 1);
}

bool usb_bind(const char* operation, const std::string& device) {
    std::ofstream file(std::string("/sys/bus/usb/drivers/usb/") + operation);
    file << device;
    file.close();
    return static_cast<bool>(file);
}

bool setup_iface(const std::string& script, const std::string& iface) {
    char* argv[] = {const_cast<char*>(script.c_str()), const_cast<char*>(iface.c_str()), nullptr};
    pid_t pid;
    if (::posix_spawn(&pid, script.c_str(), nullptr, nullptr, argv, ::environ) != 0) return false;
    int status;
    pid_t result;
    do {
        result = ::waitpid(pid, &status, 0);
    } while (result < 0 && errno == EINTR);
    return result == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

}  // namespace

Bus::Bus(const std::string& iface, Trace trace, const std::string& setup_script)
    : iface_(iface), trace_(trace), setup_script_(setup_script) {
    open_socket();
}

Bus::~Bus() { close_socket(); }

bool Bus::open_socket() {
    close_socket();
    if (iface_.empty() || iface_.size() >= IFNAMSIZ) {
        error_ = "无效的 CAN 接口名";
        return false;
    }

    fd_ = ::socket(AF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0) {
        error_ = "打开 CAN socket 失败";
        return false;
    }
    auto fail = [&](const char* reason) {
        error_ = iface_ + "：" + reason;
        close_socket();
        return false;
    };

    ifreq ifr{};
    std::memcpy(ifr.ifr_name, iface_.c_str(), iface_.size() + 1);
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) return fail("找不到 CAN 接口");
    const int ifindex = ifr.ifr_ifindex;
    if (::ioctl(fd_, SIOCGIFFLAGS, &ifr) < 0 || !(ifr.ifr_flags & IFF_UP)) return fail("接口未启用");
    if (::ioctl(fd_, SIOCGIFMTU, &ifr) < 0 || ifr.ifr_mtu != CAN_MTU)
        return fail("接口不是经典 CAN（MTU 16）");

    const int disable = 0;
    const can_filter replies{
        CAN_EFF_FLAG | kReplyTitle,
        CAN_EFF_FLAG | CAN_RTR_FLAG | (CAN_EFF_MASK & ~kReplyMotorMask),
    };
    if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &disable, sizeof(disable)) < 0 ||
        ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &replies, sizeof(replies)) < 0)
        return fail("设置经典 CAN 收发选项失败");

    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifindex;
    if (::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) return fail("绑定失败");
    if (!setup_script_.empty()) pcan_device_ = pcan_usb_device(iface_);
    error_.clear();
    return true;
}

void Bus::close_socket() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

bool Bus::send(int id, const Payload& p) {
    const uint32_t arb = command_arbitration_id(id);
    if (fd_ < 0 || !arb || p.dlc < 1 || p.dlc > kMaxPayload) return false;
    can_frame frame{};
    frame.can_id = arb | CAN_EFF_FLAG;
    frame.can_dlc = static_cast<uint8_t>(p.dlc);
    std::memcpy(frame.data, p.data, static_cast<size_t>(p.dlc));
    int error = EIO;
    for (int attempt = 0; attempt < 3; ++attempt) {
        const ssize_t n = ::write(fd_, &frame, sizeof(frame));
        if (n == sizeof(frame)) {
            if (!pcan_device_.empty()) {
                std::lock_guard<std::mutex> lk(recovery_mu);
                ++recovery_by_iface[iface_].tx_without_rx;
            }
            if (trace_.tx) trace_.tx(id, p.data, p.dlc);
            return true;
        }
        error = n < 0 ? errno : EIO;
        if (error != EAGAIN && error != ENOBUFS && error != EINTR) break;
        if (attempt < 2) ::usleep(100);
    }
    if (trace_.tx_error) trace_.tx_error(id, p.data, p.dlc, error);
    errno = error;
    return false;
}

bool Bus::send_stop(int id) { return send(id, stop_command()); }
bool Bus::send_position(int id, int16_t raw_pos, float vel_rad_s, float torque_nm) {
    return send(id, position_command(raw_pos, vel_rad_s, torque_nm));
}
bool Bus::send_velocity(int id, float vel_rad_s) { return send(id, velocity_command(vel_rad_s)); }
bool Bus::send_status(int id) { return send(id, status_query()); }
bool Bus::send_voltage(int id) { return send(id, voltage_query()); }

bool Bus::poll(Frame& out, int timeout_ms) {
    if (fd_ < 0) return false;
    pollfd pfd{fd_, POLLIN, 0};
    if (::poll(&pfd, 1, timeout_ms) <= 0 || !(pfd.revents & POLLIN)) {
        watchdog(mono_ns());
        return false;
    }

    can_frame frame{};
    if (::read(fd_, &frame, sizeof(frame)) != sizeof(frame)) return false;
    out = {};
    if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != CAN_EFF_FLAG ||
        frame.can_dlc > kMaxPayload || frame.can_dlc < 1) return true;
    const uint32_t arb = frame.can_id & CAN_EFF_MASK;
    out.id = reply_motor_id(arb);
    if (!out.id) return true;
    out.dlc = frame.can_dlc;
    std::memcpy(out.data, frame.data, static_cast<size_t>(out.dlc));

    if (!pcan_device_.empty()) {
        std::lock_guard<std::mutex> lk(recovery_mu);
        auto& state = recovery_by_iface[iface_];
        state.last_rx_ns = mono_ns();
        state.tx_without_rx = 0;
        state.streak = 0;
    }
    if (trace_.rx) trace_.rx(out.id, arb, out.data, out.dlc);
    return true;
}

void Bus::drain() {
    Frame frame;
    for (int i = 0; i < 128 && poll(frame, 0); ++i) {}
}

void Bus::watchdog(uint64_t now_ns) {
    if (pcan_device_.empty()) return;
    {
        std::lock_guard<std::mutex> lk(recovery_mu);
        auto& state = recovery_by_iface[iface_];
        const unsigned shift = state.streak == 0 ? 0 : std::min(state.streak - 1, 4u);
        const uint64_t backoff = std::min<uint64_t>(kRecoveryBaseNs << shift, 120000000000ull);
        if (state.attempts >= 5 || state.tx_without_rx < kMinTxWithoutRx ||
            now_ns < state.last_rx_ns || now_ns - state.last_rx_ns < kRxStaleNs ||
            (state.last_attempt_ns && now_ns - state.last_attempt_ns < backoff)) return;
        state.last_attempt_ns = now_ns;
        ++state.attempts;
        ++state.streak;
        state.tx_without_rx = 0;
    }

    const std::string dev = pcan_device_;
    std::fprintf(stderr, "[CAN] %s 回包中断，尝试重连 PCAN-USB %s\n", iface_.c_str(), dev.c_str());
    close_socket();
    if (usb_bind("unbind", dev)) {
        ::usleep(300000);
        if (!usb_bind("bind", dev)) std::fprintf(stderr, "[CAN] PCAN-USB %s 重新绑定失败\n", dev.c_str());
        for (int i = 0; i < 60 && ::if_nametoindex(iface_.c_str()) == 0; ++i) ::usleep(50000);
    }
    if (!setup_iface(setup_script_, iface_)) std::fprintf(stderr, "[CAN] %s 重建失败\n", iface_.c_str());
    ::usleep(150000);
    if (!open_socket()) std::fprintf(stderr, "[CAN] %s\n", error_.c_str());
    std::lock_guard<std::mutex> lk(recovery_mu);
    recovery_by_iface[iface_].last_rx_ns = mono_ns();
}

}  // namespace motor::ht
