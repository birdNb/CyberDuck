#pragma once

#include <sys/stat.h>

namespace wheel {

inline constexpr char kHealthLogDir[] = WHEEL_LOG_DIR;
inline constexpr char kDiagnosticLogDir[] = WHEEL_LOG_DIR "/diagnostics";

inline void make_diagnostic_log_dir() {
    ::mkdir(WHEEL_LOG_DIR, 0755);
    ::mkdir(kDiagnosticLogDir, 0755);
}

}  // namespace wheel
