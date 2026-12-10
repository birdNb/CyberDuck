#pragma once

#include <algorithm>
#include <cstdint>

namespace wheel {

enum class CanLinkFault { None, InterfaceDown, NoMotorFeedback };

// 使用本进程解码到的位置回包计时。PCAN 解绑重绑会让内核包计数归零，
// 但第一帧有效回包应立即清除本轮丢失计时。
class CanLinkWatch {
public:
    void observe_position(uint64_t now_ns) {
        last_position_ns_ = now_ns;
        down_since_ns_ = 0;
    }

    template <class IfaceUp>
    CanLinkFault check(uint64_t now_ns, bool watch, IfaceUp iface_up) {
        if (!watch) {
            watch_since_ns_ = down_since_ns_ = 0;
            return CanLinkFault::None;
        }
        if (!watch_since_ns_) watch_since_ns_ = now_ns;
        // 回包新鲜就不查 sysfs；给驱动自身的短时重连留出窗口。
        if (last_position_ns_ && now_ns - last_position_ns_ < 300000000ull) return CanLinkFault::None;
        if (iface_up()) {
            down_since_ns_ = 0;
        } else {
            if (!down_since_ns_) down_since_ns_ = now_ns;
            if (now_ns - down_since_ns_ >= 1000000000ull) return CanLinkFault::InterfaceDown;
        }
        // 保留原来约 9 秒的回包超时；底层 PCAN 看门狗会先尝试恢复。
        if (now_ns - std::max(last_position_ns_, watch_since_ns_) >= 9000000000ull)
            return CanLinkFault::NoMotorFeedback;
        return CanLinkFault::None;
    }

private:
    uint64_t last_position_ns_ = 0;
    uint64_t watch_since_ns_ = 0;
    uint64_t down_since_ns_ = 0;
};

}  // namespace wheel
