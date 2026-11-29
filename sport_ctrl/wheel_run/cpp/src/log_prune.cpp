#include "wheel/log_prune.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

namespace wheel {
namespace {

struct Entry {
    std::string path;
    time_t mtime = 0;
};

}  // namespace

void prune_csv_logs(const char* dir, const char* prefix, int keep) {
    if (dir == nullptr || prefix == nullptr || keep < 1) return;
    const size_t pref_len = std::strlen(prefix);
    if (pref_len == 0) return;

    DIR* d = ::opendir(dir);
    if (!d) return;

    std::vector<Entry> hits;
    while (dirent* ent = ::readdir(d)) {
        const char* name = ent->d_name;
        if (std::strncmp(name, prefix, pref_len) != 0) continue;
        // 前缀后必须是时间戳数字，避免 drive_ 误匹配 drive_cpp_。
        if (name[pref_len] < '0' || name[pref_len] > '9') continue;
        const size_t n = std::strlen(name);
        if (n < pref_len + 4) continue;
        if (std::strcmp(name + n - 4, ".csv") != 0) continue;
        Entry e;
        e.path = std::string(dir) + "/" + name;
        struct stat st {};
        if (::stat(e.path.c_str(), &st) != 0) continue;
        e.mtime = st.st_mtime;
        hits.push_back(std::move(e));
    }
    ::closedir(d);

    if (static_cast<int>(hits.size()) <= keep) return;
    std::sort(hits.begin(), hits.end(), [](const Entry& a, const Entry& b) {
        if (a.mtime != b.mtime) return a.mtime > b.mtime;
        return a.path > b.path;
    });
    for (size_t i = static_cast<size_t>(keep); i < hits.size(); ++i) {
        if (::unlink(hits[i].path.c_str()) == 0) {
            std::fprintf(stderr, "日志清理：删除 %s\n", hits[i].path.c_str());
        }
    }
}

}  // namespace wheel
