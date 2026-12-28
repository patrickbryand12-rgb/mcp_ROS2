// Runs the modular core on the same deterministic inputs as the legacy reference
// program (original Motion Interface.cpp 1.9 algorithm, built with a SCANeR stub)
// and compares the three output angles of every cycle.
//
//   test_equivalence <config> <legacy_out.tsv> <scale> <iters> <skip> [exact]
//
// Default: numbers in the config are converted like version 1.9 did (expect bit-identical).
// With the 6th argument "exact" they are converted exactly (expect ~1e-13 differences).
// Exit code 0 = identical to within 1e-12, 1 = differences, 2 = usage/IO error.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "mca/config.h"
#include "mca/mca.h"
#include "test_signals.h"

int main(int argc, char** argv) {
    if (argc < 6) {
        std::fprintf(stderr, "usage: %s <config> <legacy_out.tsv> <scale> <iters> <skip> [exact]\n", argv[0]);
        return 2;
    }
    const std::string cfg = argv[1];
    const std::string legacy_path = argv[2];
    const double scale = std::atof(argv[3]);
    const long iters = std::atol(argv[4]);
    const long skip = std::atol(argv[5]);

    mca::Params p;  // T = 0.02 like the original global
    const bool legacy_numbers = !(argc > 6 && std::string(argv[6]) == "exact");
    mca::ConfigResult r = mca::load_legacy_config(cfg, p, legacy_numbers);
    if (!r.ok) { std::fprintf(stderr, "config error: %s\n", r.error.c_str()); return 2; }

    std::ifstream leg(legacy_path);
    if (!leg.is_open()) { std::fprintf(stderr, "cannot open %s\n", legacy_path.c_str()); return 2; }

    mca::Mca algo(p);
    const long total = iters + 1;  // the legacy loop runs one more cycle, the one that reports PS_DEAD
    long exact = 0, close = 0, bad = 0, rows = 0;
    double max_diff = 0.0;
    for (long n = 0; n < total; ++n) {
        mca::Inputs in;
        const bool running = (n < iters) && test_is_valid(n, skip);
        in.valid = running;
        if (running) {
            in.accel_x_pitch = test_signal_as_scaner(n, 73, scale);
            in.accel_y_roll = test_signal_as_scaner(n, 74, scale);
            in.angvel_roll = test_signal_as_scaner(n, 76, scale);
            in.angvel_pitch = test_signal_as_scaner(n, 77, scale);
            in.angvel_yaw = test_signal_as_scaner(n, 78, scale);
            in.angle_roll = test_signal_as_scaner(n, 79, scale);
            in.angle_pitch = test_signal_as_scaner(n, 80, scale);
        }
        const mca::Outputs o = algo.step(in);

        double l[3];
        if (!(leg >> l[0] >> l[1] >> l[2])) {
            std::fprintf(stderr, "legacy file ended after %ld rows, expected %ld\n", rows, total);
            return 1;
        }
        ++rows;
        const double m[3] = {o.roll, o.pitch, o.yaw};
        bool all_exact = true, all_close = true;
        for (int k = 0; k < 3; ++k) {
            const double d = std::fabs(m[k] - l[k]);
            if (d > max_diff) max_diff = d;
            if (m[k] != l[k]) all_exact = false;
            if (!(d <= 1e-12 * (1.0 + std::fabs(l[k])))) all_close = false;
        }
        if (all_exact) ++exact;
        if (all_close) ++close; else ++bad;
    }
    double extra;
    if (leg >> extra) { std::fprintf(stderr, "legacy file has more rows than expected\n"); return 1; }

    const mca::Stats& s = algo.stats();
    std::printf("[%s numbers] scale %-5g skip %-3ld rows %ld | bit-identical %ld, within 1e-12 %ld, different %ld | max |diff| %.3g\n",
                legacy_numbers ? "legacy" : "exact ", scale, skip, rows, exact, close, bad, max_diff);
    std::printf("   cases roll %lu/%lu/%lu  pitch %lu/%lu/%lu  yaw %lu/%lu/%lu  yaw-washout %lu  adaptive roll/pitch/yaw %lu/%lu/%lu\n",
                s.roll_case[1], s.roll_case[2], s.roll_case[3], s.pitch_case[1], s.pitch_case[2],
                s.pitch_case[3], s.yaw_case[1], s.yaw_case[2], s.yaw_case[3], s.yaw_pre_washout,
                s.roll_adaptive, s.pitch_adaptive, s.yaw_adaptive);
    return bad == 0 ? 0 : 1;
}


