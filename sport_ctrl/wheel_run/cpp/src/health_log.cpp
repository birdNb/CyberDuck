#include "wheel/health_log.hpp"

#include "wheel/math.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <unordered_map>
#include <utility>
#include <vector>

namespace wheel {
namespace {

namespace fs = std::filesystem;
using namespace std::chrono;
constexpr std::size_t kKeepFiles = 20;
constexpr auto kSamplePeriod = milliseconds(20);
constexpr auto kSensorPeriod = milliseconds(200);
constexpr char kHeader[] =
    "timestamp,cpu_busy_pct,cpu_core_peak_pct,gpu_busy_pct,cpu_max_c,gpu_max_c,npu_max_c,voltage_v,battery_pct";

std::string session_filename(system_clock::time_point started) {
    const auto seconds = floor<std::chrono::seconds>(started);
    const auto stamp = system_clock::to_time_t(seconds);
    std::tm utc{};
    gmtime_r(&stamp, &utc);
    char date[24]{};
    std::strftime(date, sizeof(date), "%Y%m%d_%H%M%S", &utc);
    char suffix[16];
    std::snprintf(suffix, sizeof(suffix), "_%06uZ.csv", static_cast<unsigned>(duration_cast<microseconds>(started - seconds).count()));
    return std::string(date) + suffix;
}

bool is_session_filename(const std::string& name) {
    // YYYYMMDD_HHMMSS_uuuuuuZ.csv
    if (name.size() != 27 || name.compare(22, 5, "Z.csv") != 0) return false;
    for (std::size_t i = 0; i < 22; ++i) {
        if (i == 8 || i == 15) {
            if (name[i] != '_') return false;
        } else if (name[i] < '0' || name[i] > '9') {
            return false;
        }
    }
    return true;
}

bool prune_session_files(const fs::path& active) {
    std::vector<fs::path> old;
    std::error_code ec;
    for (fs::directory_iterator it(active.parent_path(), ec), end; !ec && it != end; it.increment(ec)) {
        const auto& path = it->path();
        if (path == active || !is_session_filename(path.filename().string())) continue;
        if (fs::is_regular_file(it->symlink_status(ec))) old.push_back(path);
    }
    if (ec) return false;
    std::sort(old.begin(), old.end(), std::greater<fs::path>{});
    bool ok = true;
    for (std::size_t i = kKeepFiles - 1; i < old.size(); ++i) {
        fs::remove(old[i], ec);
        if (ec) ok = false;
    }
    return ok;
}

FILE* open_session_file(const fs::path& path) {
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    if (ec) return nullptr;
    // 独占创建，避免同时间戳启动时覆盖已有文件。
    FILE* file = std::fopen(path.c_str(), "wx");
    if (!file) return nullptr;
    if (std::fprintf(file, "%s\n", kHeader) >= 0 && std::fflush(file) == 0) return file;
    std::fclose(file);
    fs::remove(path, ec);
    return nullptr;
}

struct CpuTicks {
    uint64_t active = 0;
    uint64_t idle = 0;
};

using CpuTable = std::unordered_map<std::string, CpuTicks>;

CpuTable read_cpu(std::istream& in) {
    CpuTable result;
    std::string line;
    while (std::getline(in, line) && line.compare(0, 3, "cpu") == 0) {
        std::istringstream row(line);
        std::string key;
        uint64_t user, nice, system, idle, wait, irq, softirq, steal;
        // guest/guest_nice 已包含在 user/nice 内，不重复累计；iowait 不算忙。
        if (row >> key >> user >> nice >> system >> idle >> wait >> irq >> softirq >> steal) {
            result[key] = {user + nice + system + irq + softirq + steal, idle + wait};
        }
    }
    return result;
}

std::pair<std::optional<double>, std::optional<double>> cpu_busy(const CpuTable& before, const CpuTable& now) {
    std::optional<double> overall, peak;
    for (const auto& [key, ticks] : now) {
        const auto prev = before.find(key);
        if (prev == before.end() || ticks.active < prev->second.active || ticks.idle < prev->second.idle) continue;
        const uint64_t active = ticks.active - prev->second.active;
        const uint64_t idle = ticks.idle - prev->second.idle;
        if (active == 0 && idle == 0) continue;
        const double pct = 100.0 * active / (active + idle);
        if (key == "cpu") overall = pct;
        else if (!peak || pct > *peak) peak = pct;
    }
    return {overall, peak};
}

using TemperaturePaths = std::array<std::vector<fs::path>, 3>;

TemperaturePaths thermal_paths(const fs::path& root) {
    TemperaturePaths paths;
    std::error_code ec;
    for (fs::directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec)) {
        if (it->path().filename().string().compare(0, 12, "thermal_zone") != 0) continue;
        std::ifstream in(it->path() / "type");
        std::string type;
        if (!(in >> type)) continue;
        if (type.compare(0, 3, "cpu") == 0) paths[0].push_back(it->path() / "temp");
        else if (type.compare(0, 3, "gpu") == 0) paths[1].push_back(it->path() / "temp");
        else if (type.compare(0, 3, "nsp") == 0 || type.compare(0, 3, "npu") == 0)
            paths[2].push_back(it->path() / "temp");
    }
    return paths;
}

std::optional<double> peak_temp(const std::vector<fs::path>& paths) {
    std::optional<double> peak;
    for (const auto& path : paths) {
        std::ifstream in(path);
        int milli;
        if (in >> milli && milli >= -40000 && milli <= 150000) {
            if (!peak || milli / 1000.0 > *peak) peak = milli / 1000.0;
        }
    }
    return peak;
}

std::optional<double> gpu_busy() {
    for (const auto* path : {"/sys/class/drm/card0/device/gpu_busy_percent",
                             "/sys/class/drm/card1/device/gpu_busy_percent"}) {
        std::ifstream in(path);
        int percent;
        if (in >> percent && percent >= 0 && percent <= 100) return percent;
    }
    std::ifstream kgsl("/sys/class/kgsl/kgsl-3d0/gpubusy");
    uint64_t active, total;
    if (kgsl >> active >> total && total > 0 && active <= total) return 100.0 * active / total;
    return std::nullopt;
}

std::string value(std::optional<double> number, int precision = 1) {
    if (!number) return {};
    char text[32];
    std::snprintf(text, sizeof(text), "%.*f", precision, *number);
    return text;
}

std::string timestamp() {
    const auto now = system_clock::now();
    const auto sec = floor<seconds>(now);
    const auto wall = system_clock::to_time_t(sec);
    std::tm local{};
    localtime_r(&wall, &local);
    char text[24]{}, tz[8]{}, frac[8];
    std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%S", &local);
    std::strftime(tz, sizeof(tz), "%z", &local);
    std::snprintf(frac, sizeof(frac), ".%03u", static_cast<unsigned>(duration_cast<milliseconds>(now - sec).count()));
    return std::string(text) + frac + tz;
}

}  // namespace

HealthLog::HealthLog(const std::string& directory, system_clock::time_point started, VoltageReader voltage) {
    try {
        const auto path = (fs::path(directory) / session_filename(started)).string();
        thread_ = std::thread([this, path, voltage = std::move(voltage)] { run(path, voltage); });
    } catch (const std::system_error& error) {
        std::fprintf(stderr, "健康日志线程未启动：%s\n", error.what());
    }
}

HealthLog::~HealthLog() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_one();
    if (thread_.joinable()) thread_.join();
}

void HealthLog::set_active(bool active) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_ == active) return;
        active_ = active;
    }
    wake_.notify_one();
}

void HealthLog::run(const std::string& path, const VoltageReader& voltage) {
    using File = std::unique_ptr<FILE, decltype(&std::fclose)>;
    File file(nullptr, &std::fclose);
    TemperaturePaths temps;
    auto retry_open = steady_clock::time_point::min();
    bool write_error = false;
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
        wake_.wait(lock, [this] { return stop_ || active_; });
        if (stop_) return;
        lock.unlock();
        if (!file && steady_clock::now() >= retry_open) {
            file.reset(open_session_file(path));
            if (file) {
                if (!prune_session_files(path)) std::fprintf(stderr, "无法清理旧健康日志：%s\n", path.c_str());
                std::printf("健康日志：%s\n", path.c_str());
                temps = thermal_paths("/sys/class/thermal");
            } else {
                if (retry_open == steady_clock::time_point::min())
                    std::fprintf(stderr, "无法创建健康日志：%s\n", path.c_str());
                retry_open = steady_clock::now() + seconds(1);
            }
        }
        std::ifstream baseline("/proc/stat");
        CpuTable previous = read_cpu(baseline);
        baseline.close();
        auto next = steady_clock::now() + kSamplePeriod;
        auto next_sensor = next;
        auto next_flush = next + seconds(1);
        std::string sensors;
        lock.lock();
        while (!wake_.wait_until(lock, next, [this] { return stop_ || !active_; })) {
            lock.unlock();
            if (!file) {
                if (steady_clock::now() >= retry_open) {
                    lock.lock();
                    break;
                }
            } else {
                const auto stamp = timestamp();
                std::ifstream stat("/proc/stat");
                auto current = read_cpu(stat);
                const auto [overall, peak] = cpu_busy(previous, current);
                previous = std::move(current);
                const auto now = steady_clock::now();
                if (now >= next_sensor) {
                    sensors = value(gpu_busy()) + ',' + value(peak_temp(temps[0])) + ',' +
                              value(peak_temp(temps[1])) + ',' + value(peak_temp(temps[2]));
                    next_sensor = now + kSensorPeriod;
                }
                const auto volts = voltage();
                std::optional<double> battery;
                if (volts) battery = battery_percent(*volts);
                const auto row = stamp + ',' + value(overall) + ',' + value(peak) + ',' + sensors + ',' +
                                 value(volts, 2) + ',' + value(battery);
                bool ok = std::fprintf(file.get(), "%s\n", row.c_str()) >= 0;
                if (now >= next_flush) {
                    ok = std::fflush(file.get()) == 0 && ok;
                    next_flush = now + seconds(1);
                }
                if (!ok) {
                    if (!write_error) std::fprintf(stderr, "健康日志写入失败：%s\n", path.c_str());
                    write_error = true;
                    std::clearerr(file.get());
                } else {
                    write_error = false;
                }
            }
            next += kSamplePeriod;
            const auto after = steady_clock::now();
            // 超过一个采样周期时跳过失约节拍，不在同一时刻补写多行。
            if (after >= next) next += ((after - next) / kSamplePeriod + 1) * kSamplePeriod;
            lock.lock();
        }
        if (file) {
            lock.unlock();
            if (std::fflush(file.get()) != 0 && !write_error)
                std::fprintf(stderr, "健康日志刷新失败：%s\n", path.c_str());
            lock.lock();
        }
    }
}

int health_log_self_test() {
    std::istringstream before("cpu 10 2 3 20 1 4 5 0 6 7\ncpu0 4 0 0 20 0 0 0 0 0 0\n");
    std::istringstream after("cpu 20 2 3 30 1 4 5 0 16 7\ncpu0 13 0 0 21 0 0 0 0 0 0\n");
    const auto [overall, peak] = cpu_busy(read_cpu(before), read_cpu(after));
    bool ok = overall == 50.0 && peak == 90.0 && value(std::nullopt).empty();
    char pattern[] = "/tmp/wheel-health-test.XXXXXX";
    if (!::mkdtemp(pattern)) {
        std::fprintf(stderr, "自检失败：无法创建健康日志临时目录\n");
        return 1;
    }
    const fs::path dir(pattern);
    const auto base = system_clock::time_point(seconds(1800000000));
    const auto active = dir / session_filename(base + seconds(20));
    for (int i = 0; i < 20; ++i) std::ofstream(dir / session_filename(base + seconds(i)));
    std::ofstream(dir / "health.csv");
    auto count_records = [&] {
        std::ifstream in(active);
        std::string line;
        if (!std::getline(in, line) || line != kHeader) return -1;
        int n = 0;
        while (std::getline(in, line)) {
            if (std::count(line.begin(), line.end(), ',') != 8 || line.find(",21.60,") == std::string::npos) return -1;
            ++n;
        }
        return n;
    };
    int rows_at_pause;
    {
        HealthLog recorder(dir.string(), base + seconds(20), [] { return 21.6f; });
        std::this_thread::sleep_for(milliseconds(50));
        ok &= !fs::exists(active);
        recorder.set_active(true);
        std::this_thread::sleep_for(milliseconds(460));
        recorder.set_active(false);
        std::this_thread::sleep_for(milliseconds(150));
        rows_at_pause = count_records();
        ok &= rows_at_pause >= 15 && rows_at_pause <= 25;
        std::this_thread::sleep_for(milliseconds(70));
        ok &= count_records() == rows_at_pause;
        recorder.set_active(true);
        std::this_thread::sleep_for(milliseconds(140));
    }
    ok &= count_records() > rows_at_pause;
    ok &= !fs::exists(dir / session_filename(base)) && fs::exists(dir / session_filename(base + seconds(1))) &&
          fs::exists(dir / "health.csv");
    const auto files = std::count_if(fs::directory_iterator(dir), fs::directory_iterator(), [](const auto& entry) {
        return is_session_filename(entry.path().filename().string());
    });
    ok &= files == 20;
    std::error_code ec;
    fs::remove_all(dir, ec);
    if (!ok) std::fprintf(stderr, "自检失败：健康日志门控、50 Hz 采样或最近 20 个文件保留\n");
    return ok ? 0 : 1;
}

}  // namespace wheel
