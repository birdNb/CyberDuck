#pragma once

namespace wheel {

// 供策略 CSV 附加列：12 号电机母线电压与剩余电量。
void set_policy_bus_metrics(float volts, float battery_pct);
void get_policy_bus_metrics(float* volts, float* battery_pct);

// 在策略线程启动前设置。
void set_policy_logging_enabled(bool enabled);

// 按给定顺序写一行。输入在前，输出在后。同一名字第一次调用时建文件并写表头。
// 每行末尾固定追加 voltage_v,battery_pct。
void log_policy_run(const char* name, const char* const* input_names, int n_in, const float* input,
                     const char* const* output_names, int n_out, const float* output);

// 关闭已打开的日志，下次再写会用新时间戳开文件。
void log_policy_close(const char* name);

}  // namespace wheel
