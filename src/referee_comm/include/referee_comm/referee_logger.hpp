#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <chrono>
#include <ctime>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <pwd.h>

class RefereeLogger {
public:
    static RefereeLogger& instance() {
        static RefereeLogger inst;
        return inst;
    }

    void log(const char* device, const uint8_t* data, size_t len) {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!file_) init();
        if (!file_) return;

        auto now = std::chrono::system_clock::now();
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;
        std::time_t t = std::chrono::system_clock::to_time_t(now);
        struct tm tm_buf;
        localtime_r(&t, &tm_buf);

        char ts[48];
        snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
                 tm_buf.tm_year + 1900, tm_buf.tm_mon + 1, tm_buf.tm_mday,
                 tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec,
                 static_cast<int>(ms.count()));

        fprintf(file_, "[%s] [%s] %zu bytes:\n", ts, device, len);
        for (size_t i = 0; i < len; ++i) {
            fprintf(file_, "%02X ", data[i]);
            if ((i + 1) % 16 == 0 && i + 1 < len) fprintf(file_, "\n");
        }
        fprintf(file_, "\n");
        fflush(file_);
    }

    ~RefereeLogger() {
        if (file_) fclose(file_);
    }

    RefereeLogger(const RefereeLogger&) = delete;
    RefereeLogger& operator=(const RefereeLogger&) = delete;

private:
    RefereeLogger() = default;

    void init() {
        const char* home = getenv("HOME");
        if (!home) {
            struct passwd* pw = getpwuid(getuid());
            if (pw) home = pw->pw_dir;
        }
        if (!home) return;

        std::string dir = std::string(home) + "/record/referee_logs";
        mkdir(dir.c_str(), 0755);

        auto now = std::chrono::system_clock::now();
        std::time_t t = std::chrono::system_clock::to_time_t(now);
        struct tm tm_buf;
        localtime_r(&t, &tm_buf);

        char filename[64];
        snprintf(filename, sizeof(filename), "referee_%04d%02d%02d_%02d%02d%02d.log",
                 tm_buf.tm_year + 1900, tm_buf.tm_mon + 1, tm_buf.tm_mday,
                 tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec);

        std::string path = dir + "/" + filename;
        file_ = fopen(path.c_str(), "w");
        if (file_) {
            fprintf(file_, "# Referee communication log started\n");
            fflush(file_);
        }
    }

    FILE* file_ = nullptr;
    std::mutex mtx_;
};
