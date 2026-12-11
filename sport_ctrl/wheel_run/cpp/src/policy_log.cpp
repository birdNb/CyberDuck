#include "wheel/policy_log.hpp"

#include "wheel/log_paths.hpp"
#include "wheel/log_prune.hpp"

#include <atomic>
#include <cstdint>
#include <ctime>

#include <cstdio>
#include <cstring>

namespace wheel {
namespace {

struct LogFile {
    const char* name = nullptr;
    FILE* file = nullptr;
    uint64_t t0_ns = 0;
};

std::atomic<uint32_t> g_volt_bits{0};
std::atomic<uint32_t> g_batt_bits{0};
bool g_enabled = false;

uint32_t bits_of(float v) {
    uint32_t u = 0;
    static_assert(sizeof(float) == sizeof(uint32_t), "float size");
    std::memcpy(&u, &v, sizeof(u));
    return u;
}

float float_of(uint32_t u) {
    float v = 0;
    std::memcpy(&v, &u, sizeof(v));
    return v;
}

uint64_t mono_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

LogFile* slot_for(const char* name) {
    static LogFile slots[4];
    for (auto& slot : slots) {
        if (slot.name != nullptr && std::strcmp(slot.name, name) == 0) return &slot;
    }
    for (auto& slot : slots) {
        if (slot.name == nullptr) {
            slot.name = name;
            return &slot;
        }
    }
    return nullptr;
}

bool open_log(LogFile& slot, const char* const* input_names, int n_in, const char* const* output_names, int n_out) {
    make_diagnostic_log_dir();
    std::time_t wall = std::time(nullptr);
    std::tm tm{};
    localtime_r(&wall, &tm);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
    char path[sizeof(kDiagnosticLogDir) + 96];
    std::snprintf(path, sizeof(path), "%s/policy_%s_%s.csv", kDiagnosticLogDir, slot.name, stamp);
    slot.file = std::fopen(path, "w");
    if (!slot.file) {
        std::fprintf(stderr, "策略日志打不开：%s\n", path);
        return false;
    }
    char pref[64];
    std::snprintf(pref, sizeof(pref), "policy_%s_", slot.name);
    prune_csv_logs(kDiagnosticLogDir, pref, 10);
    std::fprintf(slot.file, "t_s");
    for (int i = 0; i < n_in; ++i) std::fprintf(slot.file, ",%s", input_names[i]);
    for (int i = 0; i < n_out; ++i) std::fprintf(slot.file, ",%s", output_names[i]);
    std::fprintf(slot.file, ",voltage_v,battery_pct\n");
    std::fflush(slot.file);
    slot.t0_ns = mono_ns();
    std::printf("策略日志 %s\n", path);
    return true;
}

}  // namespace

void set_policy_bus_metrics(float volts, float battery_pct) {
    g_volt_bits.store(bits_of(volts), std::memory_order_relaxed);
    g_batt_bits.store(bits_of(battery_pct), std::memory_order_relaxed);
}

void get_policy_bus_metrics(float* volts, float* battery_pct) {
    if (volts) *volts = float_of(g_volt_bits.load(std::memory_order_relaxed));
    if (battery_pct) *battery_pct = float_of(g_batt_bits.load(std::memory_order_relaxed));
}

void set_policy_logging_enabled(bool enabled) { g_enabled = enabled; }

void log_policy_close(const char* name) {
    if (!g_enabled || name == nullptr) return;
    LogFile* slot = slot_for(name);
    if (slot == nullptr || slot->file == nullptr) return;
    std::fflush(slot->file);
    std::fclose(slot->file);
    slot->file = nullptr;
    slot->t0_ns = 0;
}

void log_policy_run(const char* name, const char* const* input_names, int n_in, const float* input,
                     const char* const* output_names, int n_out, const float* output) {
    if (!g_enabled || name == nullptr || input == nullptr || output == nullptr || n_in < 1 || n_out < 1) return;
    LogFile* slot = slot_for(name);
    if (slot == nullptr) return;
    if (slot->file == nullptr && !open_log(*slot, input_names, n_in, output_names, n_out)) return;
    uint64_t now = mono_ns();
    double t = static_cast<double>(now - slot->t0_ns) * 1e-9;
    float volts = 0.f;
    float pct = 0.f;
    get_policy_bus_metrics(&volts, &pct);
    std::fprintf(slot->file, "%.4f", t);
    for (int i = 0; i < n_in; ++i) std::fprintf(slot->file, ",%.6g", input[i]);
    for (int i = 0; i < n_out; ++i) std::fprintf(slot->file, ",%.6g", output[i]);
    std::fprintf(slot->file, ",%.3f,%.1f\n", volts, pct);
    std::fflush(slot->file);
}

}  // namespace wheel
