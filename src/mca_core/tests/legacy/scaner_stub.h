// Stand-in for the SCANeR Studio C API, used ONLY to run the unmodified
// algorithm of Motion Interface.cpp 1.9 on this PC (SCANeR is not installed).
//
// - feeds the deterministic signals of tests/test_signals.h
// - state is PS_RUNNING (5) except every --skip-th cycle, and PS_DEAD after N cycles
//   (the legacy loop runs its second half once more in the cycle that reports PS_DEAD)
// - reads the program's output back from the shared memory block
//   "SRSMotionInterface" (exactly what the SimTools plugin would read) and writes it
//   with full precision to a text file
//
// Arguments (after the program name): --scale S  --iters N  --skip K  --out FILE
#pragma once
#include <windows.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../test_signals.h"

struct DataInterface { int channel; };
enum APIProcessState { PS_DAEMON = 1, PS_NONRUNNING = 4, PS_RUNNING = 5, PS_DEAD = 9 };
enum UpdateType { UT_AllData = 0 };
#define NETWORK_IUSER_EXPORTCHANNEL 1

namespace stub {
inline double scale = 1.0;
inline long iters = 1000;
inline long skip = 0;
inline const char* out_path = "legacy_out.tsv";
inline FILE* out = nullptr;
inline void* view = nullptr;
inline long n_done = 0;     // number of Process_GetState calls so far
inline long outputs_written = 0;

inline void dump() {
    if (!view || !out) return;
    double v[3];
    std::memcpy(v, view, sizeof v);
    std::fprintf(out, "%.17g\t%.17g\t%.17g\n", v[0], v[1], v[2]);
    ++outputs_written;
}
inline void at_exit() {
    dump();  // output of the very last cycle
    if (out) std::fclose(out);
}
}  // namespace stub

inline void Process_Init(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (!std::strcmp(argv[i], "--scale")) stub::scale = std::atof(argv[i + 1]);
        else if (!std::strcmp(argv[i], "--iters")) stub::iters = std::atol(argv[i + 1]);
        else if (!std::strcmp(argv[i], "--skip")) stub::skip = std::atol(argv[i + 1]);
        else if (!std::strcmp(argv[i], "--out")) stub::out_path = argv[i + 1];
    }
    stub::out = std::fopen(stub::out_path, "w");
    HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, "SRSMotionInterface");
    if (h) stub::view = MapViewOfFile(h, FILE_MAP_READ, 0, 0, 500);
    std::atexit(stub::at_exit);
}
inline DataInterface* Com_declareInputData(int, int channel) {
    DataInterface* d = new DataInterface;
    d->channel = channel;
    return d;
}
inline void Process_Wait() {
    if (stub::n_done > 0) stub::dump();  // output of the previous cycle
}
inline void Process_Run() {}
inline APIProcessState Process_GetState() {
    const long n = stub::n_done++;
    if (n >= stub::iters) return PS_DEAD;
    return test_is_valid(n, stub::skip) ? PS_RUNNING : PS_NONRUNNING;
}
inline void Com_updateInputs(int) {}
inline float Com_getFloatData(DataInterface* d, const char*) {
    // current cycle index = n_done - 1
    return static_cast<float>(test_signal(stub::n_done - 1, d->channel, stub::scale));
}
