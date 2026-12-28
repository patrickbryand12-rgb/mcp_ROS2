// Output sinks: SimTools shared-memory block and a CSV file.
#include <cstdio>
#include <cstring>
#include <fstream>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include "mca/io.h"

namespace mca {

namespace {

class CsvSink : public OutputSink {
public:
    explicit CsvSink(const std::string& path) : path_(path), f_(path) {}
    bool is_open() const { return f_.is_open(); }
    bool write(const Outputs& o) override {
        char buf[160];
        std::snprintf(buf, sizeof buf, "%.17g\t%.17g\t%.17g\n", o.roll, o.pitch, o.yaw);
        f_ << buf;
        return static_cast<bool>(f_);
    }
    std::string describe() const override { return "csv file " + path_; }

private:
    std::string path_;
    std::ofstream f_;
};

#ifdef _WIN32
// Same object the original program creates: a 500-byte mapping named
// "SRSMotionInterface"; the plugin reads roll, pitch, yaw as three doubles.
class SharedMemorySink : public OutputSink {
public:
    bool open(std::string& error) {
        h_ = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, kSize,
                                L"SRSMotionInterface");
        if (h_ == nullptr) {
            error = "CreateFileMapping failed (" + std::to_string(GetLastError()) + ")";
            return false;
        }
        view_ = MapViewOfFile(h_, FILE_MAP_ALL_ACCESS, 0, 0, kSize);
        if (view_ == nullptr) {
            error = "MapViewOfFile failed (" + std::to_string(GetLastError()) + ")";
            CloseHandle(h_);
            h_ = nullptr;
            return false;
        }
        return true;
    }
    ~SharedMemorySink() override {
        if (view_) UnmapViewOfFile(view_);
        if (h_) CloseHandle(h_);
    }
    bool write(const Outputs& o) override {
        const double v[3] = {o.roll, o.pitch, o.yaw};
        std::memcpy(view_, v, sizeof v);
        return true;
    }
    std::string describe() const override { return "shared memory SRSMotionInterface"; }

private:
    static const DWORD kSize = 500;
    HANDLE h_ = nullptr;
    void* view_ = nullptr;
};
#endif

}  // namespace

std::unique_ptr<OutputSink> make_csv_sink(const std::string& path, std::string& error) {
    std::unique_ptr<CsvSink> s(new CsvSink(path));
    if (!s->is_open()) {
        error = "cannot create '" + path + "'";
        return nullptr;
    }
    return std::unique_ptr<OutputSink>(s.release());
}

std::unique_ptr<OutputSink> make_shared_memory_sink(std::string& error) {
#ifdef _WIN32
    std::unique_ptr<SharedMemorySink> s(new SharedMemorySink());
    if (!s->open(error)) return nullptr;
    return std::unique_ptr<OutputSink>(s.release());
#else
    error = "shared memory output is only implemented for Windows";
    return nullptr;
#endif
}

}  // namespace mca
