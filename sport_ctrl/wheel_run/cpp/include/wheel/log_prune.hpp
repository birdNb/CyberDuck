#pragma once

namespace wheel {

// 同一前缀的 *.csv 只保留最新 keep 个，多余按修改时间删除。
// 例：prefix="drive_cpp_" → 匹配 drive_cpp_*.csv
void prune_csv_logs(const char* dir, const char* prefix, int keep = 10);

}  // namespace wheel
