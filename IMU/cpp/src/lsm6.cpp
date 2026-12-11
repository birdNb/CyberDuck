#include "imu/lsm6.hpp"

extern "C" {
#include "i2c_gpio.h"
}

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace imu {
namespace {
constexpr int kChip = 4;
constexpr int kWho = 0x0F;
constexpr int kWhoVal = 0x70;
constexpr double kAccLsb = 0.000244;
constexpr float kG = 9.80665f;
constexpr double kGyroRad = 0.070 * 3.141592653589793 / 180.0;
constexpr double kGravityTau = 0.5;

void mul_mount(const float* R, const float v[3], float out[3]) {
    out[0] = R[0] * v[0] + R[1] * v[1] + R[2] * v[2];
    out[1] = R[3] * v[0] + R[4] * v[1] + R[5] * v[2];
    out[2] = R[6] * v[0] + R[7] * v[1] + R[8] * v[2];
}

void normalize(float v[3], float fallback_z) {
    float n = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n < 1e-6f) {
        v[0] = 0;
        v[1] = 0;
        v[2] = fallback_z;
        return;
    }
    v[0] /= n;
    v[1] /= n;
    v[2] /= n;
}

int16_t s16(uint8_t lo, uint8_t hi) {
    int v = lo | (hi << 8);
    return v & 0x8000 ? static_cast<int16_t>(v - 0x10000) : static_cast<int16_t>(v);
}
}  // namespace

bool Lsm6::write_reg(int reg, int val) {
    uint8_t w[2] = {static_cast<uint8_t>(reg), static_cast<uint8_t>(val)};
    if (hw_fd_ >= 0) {
        if (::ioctl(hw_fd_, I2C_SLAVE, addr_) < 0) return false;
        return ::write(hw_fd_, w, 2) == 2;
    }
    return i2c_gpio_xfer(static_cast<uint8_t>(addr_), w, 2, nullptr, 0) == 0;
}

bool Lsm6::read_regs(int reg, uint8_t* out, int n) {
    if (hw_fd_ >= 0) {
        uint8_t w = static_cast<uint8_t>(reg);
        struct i2c_msg msgs[2];
        std::memset(msgs, 0, sizeof(msgs));
        msgs[0].addr = static_cast<__u16>(addr_);
        msgs[0].flags = 0;
        msgs[0].len = 1;
        msgs[0].buf = &w;
        msgs[1].addr = static_cast<__u16>(addr_);
        msgs[1].flags = I2C_M_RD;
        msgs[1].len = static_cast<__u16>(n);
        msgs[1].buf = out;
        struct i2c_rdwr_ioctl_data pkt = {msgs, 2};
        return ::ioctl(hw_fd_, I2C_RDWR, &pkt) >= 0;
    }
    uint8_t w = static_cast<uint8_t>(reg);
    return i2c_gpio_xfer(static_cast<uint8_t>(addr_), &w, 1, out, n) == 0;
}

bool Lsm6::open_hw(const char* path) {
    hw_fd_ = ::open(path, O_RDWR | O_CLOEXEC);
    if (hw_fd_ < 0) return false;
    for (int addr = 0x6B; addr >= 0x6A; --addr) {
        addr_ = addr;
        uint8_t who = 0;
        if (read_regs(kWho, &who, 1) && who == kWhoVal) return true;
    }
    ::close(hw_fd_);
    hw_fd_ = -1;
    return false;
}

bool Lsm6::open_bitbang(int sda, int scl) {
    if (i2c_gpio_open(kChip, sda, scl, 0) != 0) {
        std::fprintf(stderr, "IMU GPIO I2C（SDA=%d SCL=%d）打开失败：%s\n", sda, scl, i2c_gpio_error());
        return false;
    }
    bitbang_ = true;
    hw_fd_ = -1;
    uint8_t who = 0;
    bool found = false;
    for (int addr = 0x6B; addr >= 0x6A; --addr) {
        addr_ = addr;
        if (read_regs(kWho, &who, 1) && who == kWhoVal) {
            found = true;
            break;
        }
    }
    if (!found) {
        std::fprintf(stderr, "IMU GPIO I2C：0x6A/0x6B 未读到 WHO_AM_I=0x70。\n");
        i2c_gpio_close();
        bitbang_ = false;
        return false;
    }
    return true;
}

bool Lsm6::configure() {
    if (!write_reg(0x12, 1)) return false;
    usleep(10000);
    if (!write_reg(0x12, 1 << 7)) return false;
    usleep(20000);
    if (!write_reg(0x12, (1 << 6) | (1 << 2))) return false;
    if (!write_reg(0x18, 0x02)) return false;
    if (!write_reg(0x10, (0x03 << 4) | 0x07)) return false;
    if (!write_reg(0x11, (0x03 << 4) | 0x07)) return false;
    if (!write_reg(0x15, 0x04 | 0x01)) return false;
    if (!write_reg(0x17, 0x02)) return false;
    usleep(20000);
    return true;
}

bool Lsm6::open() {
    close();
    const char* bus = std::getenv("CYBERDUCK_IMU_BUS");
    const bool iic0 = bus && std::strcmp(bus, "iic0") == 0;
    if (bus && *bus && !iic0 && std::strcmp(bus, "iic6") != 0) {
        std::fprintf(stderr, "IMU：CYBERDUCK_IMU_BUS 只接受 iic6 或 iic0。\n");
        return false;
    }
    const char* path = iic0 ? "/dev/i2c-0" : "/dev/i2c-6";
    const int sda = iic0 ? 44 : 24;
    const int scl = iic0 ? 45 : 25;
    // 硬件 I²C 不可用时，只尝试所选接口对应的 GPIO。
    if (!open_hw(path) && !open_bitbang(sda, scl)) {
        std::fprintf(stderr, "IMU：%s / GPIO%d,%d 未找到 LSM6DSV16X。\n", path, sda, scl);
        return false;
    }
    if (!configure()) {
        std::fprintf(stderr, "IMU：LSM6DSV16X @ 0x%02X 初始化失败。\n", addr_);
        close();
        return false;
    }
    opened_ = true;
    if (bitbang_) {
        std::printf("IMU：LSM6DSV16X @ 0x%02X，%s GPIO%d (SDA) / GPIO%d (SCL)。\n",
                    addr_, iic0 ? "IIC0" : "IIC6", sda, scl);
    } else {
        std::printf("IMU：LSM6DSV16X @ 0x%02X，%s。\n", addr_, path);
    }
    return true;
}

void Lsm6::close() {
    if (bitbang_) {
        i2c_gpio_close();
        bitbang_ = false;
    }
    if (hw_fd_ >= 0) {
        ::close(hw_fd_);
        hw_fd_ = -1;
    }
    opened_ = false;
    grav_init_ = false;
    last_read_s_ = -1;
}

void Lsm6::set_mount(const float R[9]) {
    for (int i = 0; i < 9; ++i) mount_[i] = R[i];
    grav_init_ = false;
}

PolicySample Lsm6::read_raw() {
    PolicySample s;
    uint8_t buf[12];
    if (!opened_ || !read_regs(0x22, buf, 12)) return s;
    float gyro_s[3] = {s16(buf[0], buf[1]) * static_cast<float>(kGyroRad),
                       s16(buf[2], buf[3]) * static_cast<float>(kGyroRad),
                       s16(buf[4], buf[5]) * static_cast<float>(kGyroRad)};
    float acc_s[3] = {s16(buf[6], buf[7]) * static_cast<float>(kAccLsb) * kG,
                      s16(buf[8], buf[9]) * static_cast<float>(kAccLsb) * kG,
                      s16(buf[10], buf[11]) * static_cast<float>(kAccLsb) * kG};
    mul_mount(mount_, gyro_s, s.gyro);
    float acc_b[3];
    mul_mount(mount_, acc_s, acc_b);
    float measured[3] = {-acc_b[0], -acc_b[1], -acc_b[2]};
    s.accel_m_s2 = std::hypot(acc_b[0], acc_b[1], acc_b[2]);
    normalize(measured, -1.f);
    s.gravity[0] = measured[0];
    s.gravity[1] = measured[1];
    s.gravity[2] = measured[2];
    s.ok = true;
    return s;
}

PolicySample Lsm6::read() {
    PolicySample s;
    uint8_t buf[12];
    if (!opened_ || !read_regs(0x22, buf, 12)) return s;
    float gyro_s[3] = {s16(buf[0], buf[1]) * static_cast<float>(kGyroRad),
                       s16(buf[2], buf[3]) * static_cast<float>(kGyroRad),
                       s16(buf[4], buf[5]) * static_cast<float>(kGyroRad)};
    float acc_s[3] = {s16(buf[6], buf[7]) * static_cast<float>(kAccLsb) * kG,
                      s16(buf[8], buf[9]) * static_cast<float>(kAccLsb) * kG,
                      s16(buf[10], buf[11]) * static_cast<float>(kAccLsb) * kG};
    mul_mount(mount_, gyro_s, s.gyro);
    float acc_b[3];
    mul_mount(mount_, acc_s, acc_b);

    float measured[3] = {-acc_b[0], -acc_b[1], -acc_b[2]};
    s.accel_m_s2 = std::hypot(acc_b[0], acc_b[1], acc_b[2]);
    normalize(measured, -1.f);
    double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    double dt = last_read_s_ < 0 ? 0 : now - last_read_s_;
    last_read_s_ = now;
    if (!grav_init_ || dt > 0.2) {
        grav_[0] = measured[0];
        grav_[1] = measured[1];
        grav_[2] = measured[2];
        grav_init_ = true;
    } else if (dt > 0) {
        float wx = s.gyro[0], wy = s.gyro[1], wz = s.gyro[2];
        float gx = grav_[0], gy = grav_[1], gz = grav_[2];
        grav_[0] -= static_cast<float>(dt) * (wy * gz - wz * gy);
        grav_[1] -= static_cast<float>(dt) * (wz * gx - wx * gz);
        grav_[2] -= static_cast<float>(dt) * (wx * gy - wy * gx);
        normalize(grav_, -1.f);
        if (s.accel_m_s2 > 7.f && s.accel_m_s2 < 13.f) {
            float a = static_cast<float>(1.0 - std::exp(-dt / kGravityTau));
            grav_[0] = (1.f - a) * grav_[0] + a * measured[0];
            grav_[1] = (1.f - a) * grav_[1] + a * measured[1];
            grav_[2] = (1.f - a) * grav_[2] + a * measured[2];
            normalize(grav_, -1.f);
        }
    }
    s.gravity[0] = grav_[0];
    s.gravity[1] = grav_[1];
    s.gravity[2] = grav_[2];
    s.ok = true;
    return s;
}

}  // namespace imu
