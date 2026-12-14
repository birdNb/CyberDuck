#include "wheel/can_log.hpp"

#include "wheel/log_paths.hpp"
#include "wheel/log_prune.hpp"
#include "wheel/math.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <system_error>
#include <thread>
#include <time.h>
#include <vector>

namespace wheel {
namespace {

std::mutex g_mu;
std::condition_variable g_wake;
std::atomic<int> g_filter{-1};  // -1: 停止，0: 全量，其余为电机 ID。
std::thread g_writer;
bool g_stop = false;
struct Record {
    uint64_t mono_ns = 0, unix_ns = 0;
    uint32_t arb = 0;
    int id = 0, dlc = 0, error = 0;
    bool rx = false;
    uint8_t bytes[8]{};
};
std::vector<Record> g_pending;
uint64_t g_dropped = 0;
constexpr std::size_t kMaxPending = 4096;
constexpr uint64_t kMaxRows = 200000;

uint64_t clock_ns(clockid_t clock) {
    timespec ts{};
    clock_gettime(clock, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

void hex_bytes(char* out, size_t cap, const uint8_t* d, int n) {
    size_t o = 0;
    for (int i = 0; i < n && o + 3 < cap; ++i) {
        if (i) out[o++] = ' ';
        std::snprintf(out + o, cap - o, "%02X", d[i]);
        o += 2;
    }
    out[o] = 0;
}

const char* kind_of(const uint8_t* d, int dlc, bool rx) {
    if (dlc < 1) return "EMPTY";
    if (rx) {
        if (d[0] == 0x0E) return "FB_STAT";
        if (d[0] == 0x04) return "FB_PING";
        if (d[0] == 0x0C) return "FB_TEMP";
        if (d[0] == 0x0F || d[0] == 0x0D) return "FB_VOLT";
        return "FB_OTHER";
    }
    if (d[0] == 0x1F) return "TX_POS";
    if (d[0] == 0x1C) return "TX_VEL";
    if (d[0] == 0x01) return "TX_STOP";
    if (d[0] == 0x00 && dlc >= 2) {
        if (d[1] == 0x0E) return "TX_QSTAT";
        if (d[1] == 0x04) return "TX_QPING";
        if (d[1] == 0x0C) return "TX_QTEMP";
        if (d[1] == 0x0F || d[1] == 0x0D) return "TX_QVOLT";
        return "TX_QUERY";
    }
    return "TX_OTHER";
}

void write_row(FILE* fp, uint64_t t0, const Record& frame) {
    const uint8_t* d = frame.bytes;
    const int dlc = frame.dlc;
    const double t = static_cast<double>(frame.mono_ns - t0) * 1e-9;
    char hex[3 * 8 + 1];
    hex_bytes(hex, sizeof(hex), d, dlc);
    const char* kind = kind_of(d, dlc, frame.rx);
    const int query = dlc >= 2 ? d[1] : -1;
    char pos_b[32] = "", vel_b[32] = "", tqe_b[32] = "", fault_b[16] = "", error_b[16] = "";
    if (frame.error) std::snprintf(error_b, sizeof(error_b), "%d", frame.error);
    if (!frame.rx && d[0] == 0x1F && dlc >= 8) {
        std::snprintf(pos_b, sizeof(pos_b), "%.6f", pos_from_int(static_cast<int16_t>(d[2] | (d[3] << 8))));
        std::snprintf(vel_b, sizeof(vel_b), "%.6f", vel_from_int(static_cast<int16_t>(d[4] | (d[5] << 8))));
        std::snprintf(tqe_b, sizeof(tqe_b), "%.3f", tqe_from_int(static_cast<int16_t>(d[6] | (d[7] << 8))));
    } else if (!frame.rx && d[0] == 0x1C && dlc >= 4) {
        std::snprintf(vel_b, sizeof(vel_b), "%.6f", vel_from_int(static_cast<int16_t>(d[2] | (d[3] << 8))));
    } else if (frame.rx && d[0] == 0x0E && dlc == 8) {
        std::snprintf(fault_b, sizeof(fault_b), "%u", d[1]);
        std::snprintf(pos_b, sizeof(pos_b), "%.6f", pos_from_int(static_cast<int16_t>(d[2] | (d[3] << 8))));
        std::snprintf(vel_b, sizeof(vel_b), "%.6f", vel_from_int(static_cast<int16_t>(d[4] | (d[5] << 8))));
        std::snprintf(tqe_b, sizeof(tqe_b), "%.3f", tqe_from_int(static_cast<int16_t>(d[6] | (d[7] << 8))));
    } else if (frame.rx && ((d[0] == 0x0D && dlc >= 5) || (d[0] == 0x0C && dlc >= 3))) {
        std::snprintf(fault_b, sizeof(fault_b), "%u", d[2]);
    }
    std::fprintf(fp, "%.6f,%s,%d,0x%05X,%d,%s,%s,%d,%s,%s,%s,%s,%llu,%s\n",
                 t, frame.rx ? "RX" : frame.error ? "TX_FAIL" : "TX",
                 frame.id, frame.arb, dlc, hex, kind, query, pos_b, vel_b, tqe_b, fault_b,
                 static_cast<unsigned long long>(frame.unix_ns / 1000000ull), error_b);
}

FILE* open_file(const char* prefix) {
    make_diagnostic_log_dir();
    const uint64_t stamp_ns = clock_ns(CLOCK_REALTIME);
    const time_t now = stamp_ns / 1000000000ull;
    tm tm_now{};
    localtime_r(&now, &tm_now);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm_now);
    char path[sizeof(kDiagnosticLogDir) + 64];
    std::snprintf(path, sizeof(path), "%s/%s%s_%09u.csv", kDiagnosticLogDir, prefix, stamp,
                  static_cast<unsigned>(stamp_ns % 1000000000ull));
    FILE* fp = std::fopen(path, "wx");
    if (!fp) {
        std::fprintf(stderr, "CAN 日志无法创建：%s\n", path);
        return nullptr;
    }
    prune_csv_logs(kDiagnosticLogDir, prefix, 10);
    setvbuf(fp, nullptr, _IOFBF, 1 << 16);
    std::fprintf(fp, "t_s,dir,id,arb,dlc,hex,kind,query,pos_rad,vel_rad_s,tqe_nm,fault,unix_ms,io_errno\n");
    std::fprintf(fp, "# TX arb=0x18000|id  RX arb=0x10000|(id<<8)  POS=0x1F VEL=0x1C QSTAT=00 0E\n");
    std::fflush(fp);
    std::fprintf(stderr, "CAN 报文记录：%s\n", path);
    return fp;
}

void writer(int filter) {
    using namespace std::chrono;
    char prefix[24] = "can_mix_";
    if (filter != 0) std::snprintf(prefix, sizeof(prefix), "can_id%d_", filter);
    FILE* fp = nullptr;
    uint64_t rows = 0, t0 = 0;
    std::vector<Record> batch;
    batch.reserve(kMaxPending);
    auto next_flush = steady_clock::now() + seconds(1);
    auto retry_open = steady_clock::time_point::min();
    auto close_file = [&] {
        if (!fp) return;
        std::fprintf(fp, "# closed rows=%llu\n", static_cast<unsigned long long>(rows));
        if (std::fclose(fp) != 0) std::fprintf(stderr, "CAN 日志关闭时写入失败（%s）\n", prefix);
        fp = nullptr;
        rows = t0 = 0;
    };
    while (true) {
        bool stop;
        uint64_t dropped;
        {
            std::unique_lock<std::mutex> lk(g_mu);
            g_wake.wait_for(lk, milliseconds(100), [] { return g_stop; });
            stop = g_stop;
            batch.swap(g_pending);
            dropped = g_dropped;
            g_dropped = 0;
        }
        if (!fp && (!batch.empty() || !stop) && steady_clock::now() >= retry_open) {
            fp = open_file(prefix);
            if (!fp) retry_open = steady_clock::now() + seconds(5);
        }
        if (fp && dropped) std::fprintf(fp, "# dropped rows=%llu\n", static_cast<unsigned long long>(dropped));
        for (const auto& frame : batch) {
            if (!fp) break;
            if (rows == kMaxRows) {
                if (!filter) {
                    std::fprintf(fp, "# truncated at %llu rows\n", static_cast<unsigned long long>(rows));
                    g_filter.store(-1);
                    close_file();
                    return;
                }
                close_file();
                fp = open_file(prefix);
                if (!fp) {
                    retry_open = steady_clock::now() + seconds(5);
                    break;
                }
            }
            if (!rows) t0 = frame.mono_ns;
            write_row(fp, t0, frame);
            ++rows;
        }
        batch.clear();
        if (fp && steady_clock::now() >= next_flush) {
            if (std::fflush(fp) != 0) {
                std::fprintf(stderr, "CAN 日志写入失败（%s），稍后重新创建\n", prefix);
                close_file();
                retry_open = steady_clock::now() + seconds(5);
            }
            next_flush = steady_clock::now() + seconds(1);
        }
        if (stop) {
            close_file();
            return;
        }
    }
}

void enqueue(int id, bool rx, uint32_t arb, const uint8_t* data, int dlc, int error = 0) {
    const int filter = g_filter.load();
    if (filter < 0 || (filter && filter != id) || !data || dlc < 1 || dlc > 8) return;
    std::lock_guard<std::mutex> lk(g_mu);
    if (g_stop) return;
    if (g_pending.size() == kMaxPending) {
        ++g_dropped;
        return;
    }
    Record frame{clock_ns(CLOCK_MONOTONIC), clock_ns(CLOCK_REALTIME), arb, id, dlc, error, rx};
    std::memcpy(frame.bytes, data, static_cast<std::size_t>(dlc));
    g_pending.push_back(frame);
}

}  // namespace

void can_log_open(int motor_id) {
    if (g_writer.joinable()) return;
    g_stop = false;
    g_dropped = 0;
    g_pending.clear();
    g_pending.reserve(kMaxPending);
    try {
        g_writer = std::thread(writer, motor_id);
        g_filter.store(motor_id);
    } catch (const std::system_error& error) {
        std::fprintf(stderr, "CAN 日志线程未启动：%s\n", error.what());
    }
}

void can_log_close() {
    g_filter.store(-1);
    {
        std::lock_guard<std::mutex> lk(g_mu);
        g_stop = true;
    }
    g_wake.notify_one();
    if (g_writer.joinable()) g_writer.join();
}

void can_log_tx(int motor_id, const uint8_t* data, int dlc) {
    enqueue(motor_id, false, motor::ht::command_arbitration_id(motor_id), data, dlc);
}

void can_log_rx(int motor_id, uint32_t arb, const uint8_t* data, int dlc) {
    enqueue(motor_id, true, arb, data, dlc);
}

void can_log_tx_error(int motor_id, const uint8_t* data, int dlc, int error) {
    enqueue(motor_id, false, motor::ht::command_arbitration_id(motor_id), data, dlc, error);
}

}  // namespace wheel
