#pragma once

#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace wheel {

// 采集与落盘在普通优先级线程中进行，不占用 CAN 的实时节拍。
class HealthLog {
public:
    using VoltageReader = std::function<std::optional<float>()>;

    HealthLog(const std::string& directory, std::chrono::system_clock::time_point started, VoltageReader voltage);
    ~HealthLog();
    HealthLog(const HealthLog&) = delete;
    HealthLog& operator=(const HealthLog&) = delete;

    void set_active(bool active);

private:
    void run(const std::string& path, const VoltageReader& voltage);
    std::mutex mutex_;
    std::condition_variable wake_;
    bool active_ = false;
    bool stop_ = false;
    std::thread thread_;
};

int health_log_self_test();

}  // namespace wheel
