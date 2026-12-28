// motion_interface - command line program that connects an InputSource, the Mca
// and one or more OutputSinks.
//
//   motion_interface --config <file> --input sine|record|scaner [options]
//
// Run with --help for the list of options.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "mca/config.h"
#include "mca/io.h"
#include "mca/mca.h"

namespace {

void usage() {
    std::puts(
        "motion_interface - motion cueing algorithm (modular version)\n"
        "\n"
        "  --config <file>      legacy configuration file (39 lines). Required unless --defaults.\n"
        "  --defaults           run on the built-in default constants (not recommended)\n"
        "  --legacy-numbers     convert config numbers like version 1.9 did (bit-exact reproduction)\n"
        "  --dt <seconds>       time step T of the algorithm (default 0.02)\n"
        "  --input <kind>       sine | record | scaner   (default sine)\n"
        "  --record <file>      record file for --input record (8 columns)\n"
        "  --steps <n>          samples for --input sine (default 2000, 0 = endless)\n"
        "  --sine-freq <rad/s>  sine test frequency (default 1.0)\n"
        "  --out <kinds>        comma separated: shm, csv:<file>   (default csv:mca_out.tsv)\n"
        "  --realtime           pace the loop at 1/dt (needed to stream to the SimTools plugin;\n"
        "                       not needed for scaner, which paces itself)\n"
        "  --zero-on-exit       write 0,0,0 to every output before leaving\n"
        "  --print-params       print the constants in use and exit\n"
        "  --help\n");
}

struct Options {
    std::string config;
    bool defaults = false;
    bool legacy_numbers = false;
    double dt = 0.02;
    std::string input = "sine";
    std::string record;
    long steps = 2000;
    double sine_freq = 1.0;
    std::string out = "csv:mca_out.tsv";
    bool realtime = false;
    bool zero_on_exit = false;
    bool print_params = false;
};

bool parse_args(int argc, char** argv, Options& o, std::string& err) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                err = std::string("missing value after ") + name;
                return nullptr;
            }
            return argv[++i];
        };
        const char* v = nullptr;
        if (a == "--help" || a == "-h") { usage(); std::exit(0); }
        else if (a == "--defaults") o.defaults = true;
        else if (a == "--legacy-numbers") o.legacy_numbers = true;
        else if (a == "--realtime") o.realtime = true;
        else if (a == "--zero-on-exit") o.zero_on_exit = true;
        else if (a == "--print-params") o.print_params = true;
        else if (a == "--config") { if (!(v = need("--config"))) return false; o.config = v; }
        else if (a == "--dt") { if (!(v = need("--dt"))) return false; o.dt = std::atof(v); }
        else if (a == "--input") { if (!(v = need("--input"))) return false; o.input = v; }
        else if (a == "--record") { if (!(v = need("--record"))) return false; o.record = v; }
        else if (a == "--steps") { if (!(v = need("--steps"))) return false; o.steps = std::atol(v); }
        else if (a == "--sine-freq") { if (!(v = need("--sine-freq"))) return false; o.sine_freq = std::atof(v); }
        else if (a == "--out") { if (!(v = need("--out"))) return false; o.out = v; }
        else if (o.input == "scaner") continue;  // leftover arguments belong to the SCANeR API
        else { err = "unknown argument " + a; return false; }
    }
    return true;
}

void print_params(const mca::Params& p) {
    std::printf("T=%g  yaw_indifference=%g  epsilon=%g\n", p.T, p.yaw_indifference, p.epsilon);
    std::printf("gains: roll_acc=%g roll_vel=%g pitch_acc=%g pitch_vel=%g yaw=%g\n", p.roll_acc_gain,
                p.roll_vel_gain, p.pitch_acc_gain, p.pitch_vel_gain, p.yaw_gain);
    std::printf("filters: roll hp=%g lp=%g | pitch hp=%g lp=%g | yaw hp=%g\n", p.roll_hp, p.roll_lp,
                p.pitch_hp, p.pitch_lp, p.yaw_hp);
    std::printf("optimisation: Kp_Roll=%g Ke_Roll=%g Kp_Pitch=%g Ke_Pitch=%g ks_roll=%g ks_pitch=%g\n",
                p.kp_roll, p.ke_roll, p.kp_pitch, p.ke_pitch, p.ks_roll, p.ks_pitch);
    std::printf("angle input mode: %s, boundary smoothing: %s\n",
                p.using_angular_position_input ? "angle (final system)" : "integrator",
                p.using_extra_multiplier ? "on" : "off");
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    std::string err;
    if (!parse_args(argc, argv, opt, err)) {
        std::fprintf(stderr, "error: %s\n(run with --help)\n", err.c_str());
        return 2;
    }

    // ---- parameters --------------------------------------------------------
    mca::Params params = mca::Params::legacy_defaults();
    params.T = opt.dt;
    if (opt.defaults) {
        params.finalize();
        std::fprintf(stderr, "warning: running on built-in default constants\n");
    } else if (!opt.config.empty()) {
        mca::ConfigResult r = mca::load_legacy_config(opt.config, params, opt.legacy_numbers);
        for (const std::string& w : r.warnings) std::fprintf(stderr, "config warning: %s\n", w.c_str());
        if (!r.ok) {
            std::fprintf(stderr, "error: %s\n", r.error.c_str());
            return 3;
        }
    } else {
        std::fprintf(stderr, "error: give --config <file> (or --defaults)\n");
        return 2;
    }
    if (opt.print_params) { print_params(params); return 0; }

    // ---- input -------------------------------------------------------------
    std::unique_ptr<mca::InputSource> source;
    if (opt.input == "sine") {
        mca::SineSettings s;
        s.dt = params.T;
        s.steps = opt.steps;
        s.frequency_rad_s = opt.sine_freq;
        source = mca::make_sine_source(s);
    } else if (opt.input == "record") {
        if (opt.record.empty()) { std::fprintf(stderr, "error: --input record needs --record <file>\n"); return 2; }
        source = mca::make_record_source(opt.record, err);
    } else if (opt.input == "scaner") {
        source = mca::make_scaner_source(argc, argv, err);
    } else {
        err = "unknown input '" + opt.input + "'";
    }
    if (!source) { std::fprintf(stderr, "error: %s\n", err.c_str()); return 4; }

    // ---- outputs -----------------------------------------------------------
    std::vector<std::unique_ptr<mca::OutputSink>> sinks;
    {
        std::string list = opt.out;
        size_t pos = 0;
        while (pos <= list.size()) {
            size_t comma = list.find(',', pos);
            std::string item = list.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
            pos = (comma == std::string::npos) ? list.size() + 1 : comma + 1;
            if (item.empty()) continue;
            std::unique_ptr<mca::OutputSink> sink;
            if (item == "shm") sink = mca::make_shared_memory_sink(err);
            else if (item.rfind("csv:", 0) == 0) sink = mca::make_csv_sink(item.substr(4), err);
            else err = "unknown output '" + item + "'";
            if (!sink) { std::fprintf(stderr, "error: %s\n", err.c_str()); return 5; }
            sinks.push_back(std::move(sink));
        }
    }

    // ---- run ---------------------------------------------------------------
    mca::Mca algo(params);
    std::printf("input : %s\n", source->describe().c_str());
    for (auto& s : sinks) std::printf("output: %s\n", s->describe().c_str());
    std::printf("T = %g s%s\n", params.T, opt.realtime ? " (paced in real time)" : "");

    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(params.T));
    auto next_tick = clock::now();

    mca::Inputs in;
    mca::Outputs out;
    while (source->next(in)) {
        out = algo.step(in);
        for (auto& s : sinks) s->write(out);
        if (opt.realtime) {
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }
    }
    if (opt.zero_on_exit) {
        mca::Outputs zero;
        for (auto& s : sinks) s->write(zero);
    }

    const mca::Stats& st = algo.stats();
    std::printf("done: %lu steps. KKT cases (1/2/3)  roll %lu/%lu/%lu  pitch %lu/%lu/%lu  yaw %lu/%lu/%lu\n",
                st.steps, st.roll_case[1], st.roll_case[2], st.roll_case[3], st.pitch_case[1],
                st.pitch_case[2], st.pitch_case[3], st.yaw_case[1], st.yaw_case[2], st.yaw_case[3]);
    if (opt.input == "scaner" || opt.realtime) {
        // keep the shared memory alive for the plugin until the user is done
        std::puts("press Enter to close (the shared memory block disappears when this program ends)");
        std::cin.get();
    }
    return 0;
}

