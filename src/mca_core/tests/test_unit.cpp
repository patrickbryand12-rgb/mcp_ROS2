// Small self-checks of the building blocks. No framework: each CHECK prints on
// failure, the exit code is the number of failures.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

#include "mca/config.h"
#include "mca/filter.h"
#include "mca/io.h"
#include "mca/mca.h"
#include "mca/optimizer.h"

static int g_fail = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("FAIL  %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
            ++g_fail;                                                            \
        }                                                                        \
    } while (0)

static std::string good_config() {
    std::ifstream f(TEST_CONFIG_PATH);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

int main() {
    using mca::FirstOrderFilter;

    // ---- filters: DC behaviour -------------------------------------------------
    {
        FirstOrderFilter hp(FirstOrderFilter::Kind::HighPass, 4.0, 0.02);
        FirstOrderFilter lp(FirstOrderFilter::Kind::LowPass, 4.0, 0.02);
        double yh = 0, yl = 0;
        for (int i = 0; i < 2000; ++i) { yh = hp.step(1.0); yl = lp.step(1.0); }
        CHECK(std::fabs(yh) < 1e-6);        // high-pass removes a constant
        CHECK(std::fabs(yl - 1.0) < 1e-6);  // low-pass passes a constant
        hp.reset();
        CHECK(hp.step(0.0) == 0.0);
    }

    // ---- boundary smoothing function ------------------------------------------
    {
        using mca::detail::extra_multiplier;
        CHECK(extra_multiplier(3.0, 10.0, 0.7) == 3.0);                  // inside: unchanged
        CHECK(std::fabs(extra_multiplier(7.0, 10.0, 0.7) - 7.0) < 1e-12); // continuous at 0.7*max
        CHECK(extra_multiplier(1e9, 10.0, 0.7) < 10.0);                   // never reaches the bound
        CHECK(extra_multiplier(1e9, 10.0, 0.7) > 9.99);
        CHECK(extra_multiplier(-1e9, 10.0, 0.7) > -10.0);
        CHECK(std::fabs(extra_multiplier(-8.0, 10.0, 0.7) + extra_multiplier(8.0, 10.0, 0.7)) < 1e-12);  // odd
    }

    // ---- KKT helpers -------------------------------------------------------------
    {
        using namespace mca::detail;
        CHECK(k1(0.0, 0.0) && !k1(-1e-9, 0.0));
        CHECK(k4(5.0, 4.9, 10.0, 100.0, 0.02));
        CHECK(!k4(11.0, 10.0, 10.0, 100.0, 0.02));   // beyond the angle bound
        CHECK(!k4(5.0, 0.0, 10.0, 100.0, 0.02));     // rate 250/s > 100/s
        CHECK(case2(true, 10.0) == -10.0 && case2(false, 10.0) == 10.0);
        CHECK(std::fabs(case3(9.0, 0.0, 100.0, 0.02) - 2.0) < 1e-12);
        CHECK(std::fabs(case3(-9.0, 0.0, 100.0, 0.02) + 2.0) < 1e-12);
    }

    // ---- configuration ----------------------------------------------------------
    {
        mca::Params p;
        mca::ConfigResult r = mca::parse_legacy_config(good_config(), p);
        CHECK(r.ok);
        CHECK(r.raw.size() == 39);
        CHECK(p.roll_acc_gain == 2.2 && p.kp_roll == 150.0 && p.pitch_hp == 6.0);
        CHECK(p.using_angular_position_input);
        CHECK(std::fabs(p.epsilon - 2 * 0.02 * p.yaw_indifference) < 1e-15);  // derived, as in 1.9
        CHECK(p.min_roll == -0.5);                                              // negative numbers

        mca::Params q;
        CHECK(!mca::load_legacy_config("this_file_does_not_exist.txt", q).ok);   // flaw 1: now an error
        CHECK(!mca::parse_legacy_config("rollAccelerationGain = 1;\n", q).ok);    // too short
        CHECK(!mca::parse_legacy_config("", q).ok);
        std::string text = good_config();
        text += "\nextra = 5;\n";
        CHECK(!mca::parse_legacy_config(text, q).ok);                             // too long
        std::string bad = good_config();
        const size_t pos = bad.find("l_roll_k = 0.4");
        CHECK(pos != std::string::npos);
        bad.replace(pos, std::string("l_roll_k = 0.4").size(), "l_roll_k = 0.0");
        CHECK(!mca::parse_legacy_config(bad, q).ok);                              // would divide by zero
        // a line that starts with a digit used to crash the original parser
        std::string tricky = "9 first line has a digit at the start\n" + good_config();
        mca::Params t;
        CHECK(!mca::parse_legacy_config(tricky, t).ok);  // 40 numbers -> rejected, but no exception
    }

    // the real final-optimisation configuration of the thesis
    {
        mca::Params f;
        mca::ConfigResult r = mca::load_legacy_config(FINAL_CONFIG_PATH, f);
        CHECK(r.ok);
        CHECK(f.roll_acc_gain == 1.2 && f.roll_vel_gain == 1.2 && f.pitch_acc_gain == 1.0);
        CHECK(f.pitch_vel_gain == 0.8 && f.yaw_gain == 30.0);
        CHECK(f.pitch_hp == 6.0 && f.pitch_lp == 4.5 && f.roll_hp == 4.0 && f.roll_lp == 8.0 && f.yaw_hp == 3.0);
        CHECK(f.kp_pitch == 1.0 && f.ke_pitch == 10.0 && f.ks_pitch == 6.5);
        CHECK(f.kp_roll == 150.0 && f.ke_roll == 0.875 && f.ks_roll == 2.0);
        CHECK(f.using_angular_position_input);
    }

    // legacy number conversion: 0.7 -> 0.7000000000000001 as in 1.9, exact mode gives 0.7
    {
        mca::Params a, b;
        std::string t = good_config();
        CHECK(mca::parse_legacy_config(t, a, true).ok && mca::parse_legacy_config(t, b, false).ok);
        CHECK(b.roll_prime == 0.7);
        CHECK(std::fabs(a.roll_prime - 0.7) < 2e-16);     // within one bit
    }

    // ---- the algorithm object -----------------------------------------------------
    {
        mca::Params p;
        mca::ConfigResult r = mca::parse_legacy_config(good_config(), p);
        CHECK(r.ok);
        mca::Mca a(p), b(p);
        mca::Inputs in;
        in.accel_y_roll = 1.0; in.angle_roll = 0.05; in.angvel_yaw = 20.0;
        mca::Outputs oa, ob;
        for (int i = 0; i < 300; ++i) { oa = a.step(in); ob = b.step(in); }
        CHECK(oa.roll == ob.roll && oa.pitch == ob.pitch && oa.yaw == ob.yaw);  // independent, deterministic
        // an invalid sample must not change the filters (only the optimisation runs on)
        mca::Inputs gap; gap.valid = false;
        mca::Mca c(p);
        c.step(in);
        c.step(gap);
        CHECK(c.stats().steps == 2);
        // reset returns to the start state
        a.reset();
        mca::Mca fresh(p);
        const mca::Outputs o1 = a.step(in), o2 = fresh.step(in);
        CHECK(o1.roll == o2.roll && o1.pitch == o2.pitch && o1.yaw == o2.yaw);
        // output stays finite for large inputs
        in.accel_y_roll = 1e3; in.angle_roll = 50; in.angle_pitch = -50; in.angvel_yaw = 5e3;
        for (int i = 0; i < 500; ++i) {
            const mca::Outputs o = a.step(in);
            CHECK(std::isfinite(o.roll) && std::isfinite(o.pitch) && std::isfinite(o.yaw));
        }
    }

    // ---- sources ---------------------------------------------------------------------
    {
        mca::SineSettings s; s.steps = 5;
        auto src = mca::make_sine_source(s);
        mca::Inputs in; int n = 0;
        while (src->next(in)) ++n;
        CHECK(n == 5);
        std::string err;
        CHECK(mca::make_record_source("no_such_record.txt", err) == nullptr && !err.empty());
    }

    if (g_fail == 0) std::printf("unit tests: all passed\n");
    else std::printf("unit tests: %d failed\n", g_fail);
    return g_fail;
}


