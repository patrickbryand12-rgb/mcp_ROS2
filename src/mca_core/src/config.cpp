#include "mca/config.h"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace mca {

namespace {

const int kCount = 39;

// Position in the file -> meaning. Order identical to getMotionCueingConstants().
const char* kNames[kCount] = {
    "rollAccelerationGain",            //  0
    "rollAngularVelocityGain",         //  1
    "pitchAccelerationGain",           //  2
    "pitchAngularVelocityGain",        //  3
    "yawGain",                         //  4
    "rollHighPassBreakFrequency",      //  5
    "rollLowPassBreakFrequency",       //  6
    "pitchHighPassBreakFrequency",     //  7
    "pitchLowPassBreakFrequency",      //  8
    "yawHighPassBreakFrequency",       //  9
    "AngularVelocityZIndifference",    // 10
    "Kp_Roll",                         // 11
    "Ke_Roll",                         // 12
    "Kp_Pitch",                        // 13
    "Ke_Pitch",                        // 14
    "ks_roll",                         // 15
    "ks_pitch",                        // 16
    "l_roll_k",                        // 17
    "l_pitch_k",                       // 18
    "rollAngularVelocityBound",        // 19
    "pitchAngularVelocityBound",       // 20
    "yawAngularVelocityBound",         // 21
    "rollAngleBound",                  // 22
    "rollAngleBoundPrime",             // 23
    "pitchAngleBound",                 // 24
    "pitchAngleBoundPrime",            // 25
    "yawAngleBound",                   // 26
    "yawAngleBoundPrime",              // 27
    "epsilon",                         // 28 (ignored: recomputed as 2*T*indifference, as in 1.9)
    "angle_Roll_SoftwareBound",        // 29
    "angle_Pitch_SoftwareBound",       // 30
    "angle_Yaw_SoftwareBound",         // 31
    "UsingBoundarySoothingFunction",   // 32
    "UsingOriginalYawOptimizationEquation",  // 33
    "MinimumBoundaryRoll",             // 34
    "MaximumBoundaryRoll",             // 35
    "usingAngularPositionInput",       // 36
    "MinimumBoundaryPitch_",           // 37
    "MaximumBoundaryPitch_"            // 38
};

// First number of the text after '=' (or of the whole line if there is no '=').
// Returns false if the line has no number.
bool first_number(const std::string& line, double& value, bool legacy_numbers) {
    size_t start = line.find('=');
    start = (start == std::string::npos) ? 0 : start + 1;
    size_t i = start;
    while (i < line.size() && !std::isdigit(static_cast<unsigned char>(line[i]))) ++i;
    if (i >= line.size()) return false;
    bool negative = false;
    // original rule: a '-' directly before the digit, or one character before it
    if (i >= start + 1 && line[i - 1] == '-') negative = true;
    else if (i >= start + 2 && line[i - 2] == '-') negative = true;
    double v;
    if (legacy_numbers) {
        // as in getMotionCueingConstants() of version 1.9
        double number = 0;
        int decimal = 0;
        for (size_t k = i; k < line.size(); ++k) {
            const char ch = line[k];
            if (ch >= 48 && ch <= 57) {
                const int d = ch - 48;
                if (decimal) { number = number + std::pow(0.1, decimal) * d; ++decimal; }
                else { number = number * 10 + d; }
            } else if (ch == 46) {
                if (decimal) break;
                decimal = 1;
            } else {
                break;
            }
        }
        v = number;
    } else {
        char* end = nullptr;
        v = std::strtod(line.c_str() + i, &end);
        if (end == line.c_str() + i) return false;
    }
    value = negative ? -v : v;
    return true;
}

std::string key_of(const std::string& line) {
    const size_t eq = line.find('=');
    std::string k = (eq == std::string::npos) ? line : line.substr(0, eq);
    size_t a = k.find_first_not_of(" \t\r");
    size_t b = k.find_last_not_of(" \t\r");
    return (a == std::string::npos) ? std::string() : k.substr(a, b - a + 1);
}

std::string fail(ConfigResult& r, const std::string& msg) {
    r.ok = false;
    r.error = msg;
    return msg;
}

}  // namespace

const std::vector<std::string>& legacy_config_names() {
    static const std::vector<std::string> names(kNames, kNames + kCount);
    return names;
}

ConfigResult parse_legacy_config(const std::string& text, Params& p, bool legacy_numbers) {
    ConfigResult r;
    std::istringstream in(text);
    std::string line;
    std::vector<std::string> keys;
    int line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        double v;
        if (!first_number(line, v, legacy_numbers)) continue;  // blank / comment-only line
        if (std::isnan(v) || std::isinf(v)) {
            fail(r, "line " + std::to_string(line_no) + ": value is not finite");
            return r;
        }
        r.raw.push_back(v);
        keys.push_back(key_of(line));
    }
    if (static_cast<int>(r.raw.size()) != kCount) {
        fail(r, "expected exactly " + std::to_string(kCount) + " numeric lines, found " +
                    std::to_string(r.raw.size()) +
                    ". (A different file layout, e.g. the 48-line test-harness config, "
                    "is not supported by this loader.)");
        return r;
    }
    for (int i = 0; i < kCount; ++i) {
        if (keys[i] != kNames[i]) {
            r.warnings.push_back("value " + std::to_string(i) + " is read from '" + keys[i] +
                                 "' but position " + std::to_string(i) + " means '" + kNames[i] +
                                 "'");
        }
    }
    const std::vector<double>& C = r.raw;
    p.roll_acc_gain = C[0];
    p.roll_vel_gain = C[1];
    p.pitch_acc_gain = C[2];
    p.pitch_vel_gain = C[3];
    p.yaw_gain = C[4];
    p.roll_hp = C[5];
    p.roll_lp = C[6];
    p.pitch_hp = C[7];
    p.pitch_lp = C[8];
    p.yaw_hp = C[9];
    p.yaw_indifference = C[10];
    p.kp_roll = C[11];
    p.ke_roll = C[12];
    p.kp_pitch = C[13];
    p.ke_pitch = C[14];
    p.ks_roll = C[15];
    p.ks_pitch = C[16];
    p.l_roll = C[17];
    p.l_pitch = C[18];
    p.roll_vel_bound = C[19];
    p.pitch_vel_bound = C[20];
    p.yaw_vel_bound = C[21];
    p.roll_angle_bound = C[22];
    p.roll_prime = C[23];
    p.pitch_angle_bound = C[24];
    p.pitch_prime = C[25];
    p.yaw_angle_bound = C[26];
    p.yaw_prime = C[27];
    // C[28] epsilon: overwritten by finalize()
    p.roll_soft = C[29];
    p.pitch_soft = C[30];
    p.yaw_soft = C[31];
    p.using_extra_multiplier = (C[32] != 0);
    p.using_original_yaw_equation = (C[33] != 0);
    p.min_roll = C[34];
    p.max_roll = C[35];
    p.using_angular_position_input = (static_cast<int>(C[36]) != 0);
    p.min_pitch = C[37];
    p.max_pitch = C[38];
    p.finalize();

    // plausibility checks (conditions under which the maths divides by zero or
    // the boundary smoothing function is undefined)
    if (!(p.T > 0)) { fail(r, "time step T must be > 0"); return r; }
    if (p.l_roll == 0 || p.l_pitch == 0) { fail(r, "l_roll_k / l_pitch_k must not be 0"); return r; }
    if (!(p.roll_angle_bound > 0 && p.pitch_angle_bound > 0 && p.yaw_angle_bound > 0)) {
        fail(r, "angle bounds must be > 0");
        return r;
    }
    const double primes[3] = {p.roll_prime, p.pitch_prime, p.yaw_prime};
    for (double pr : primes) {
        if (!(pr > 0 && pr < 1)) { fail(r, "the *AngleBoundPrime values must be between 0 and 1"); return r; }
    }
    if (p.roll_hp < 0 || p.roll_lp < 0 || p.pitch_hp < 0 || p.pitch_lp < 0 || p.yaw_hp < 0) {
        fail(r, "break frequencies must not be negative");
        return r;
    }
    r.ok = true;
    return r;
}

ConfigResult load_legacy_config(const std::string& path, Params& p, bool legacy_numbers) {
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) {
        ConfigResult r;
        fail(r, "cannot open configuration file '" + path + "'");
        return r;
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    return parse_legacy_config(ss.str(), p, legacy_numbers);
}

}  // namespace mca

