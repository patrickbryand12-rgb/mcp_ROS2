// Deterministic test signals used by BOTH the legacy reference program (through
// its SCANeR stub) and the modular test, so they see exactly the same inputs.
#pragma once
#include <cmath>

// channel numbers = SCANeR export channels of the original program
// n = sample index, s = amplitude scale (small: stays in case 1, large: hits the bounds)
inline double test_signal(long n, int channel, double s) {
    const double t = static_cast<double>(n) * 0.02;
    switch (channel) {
        case 73: return s * (2.0 * std::sin(0.9 * t) + 0.5 * std::sin(3.1 * t));
        case 74: return s * (3.0 * std::sin(0.5 * t + 0.3) + 1.0 * std::sin(2.2 * t));
        case 76: return s * (5.0 * std::cos(0.7 * t));
        case 77: return s * (4.0 * std::sin(1.1 * t));
        case 78: return s * (40.0 * std::sin(0.4 * t) + 15.0 * std::sin(1.7 * t) +
                             ((n % 400) < 100 ? 30.0 : 0.0));
        case 79: return s * (8.0 * std::sin(0.5 * t + 0.3));
        case 80: return s * (6.0 * std::sin(0.9 * t));
    }
    return 0.0;
}

// The SCANeR API returns float; keep that rounding.
inline double test_signal_as_scaner(long n, int channel, double s) {
    return static_cast<double>(static_cast<float>(test_signal(n, channel, s)));
}

// Sample n is "not running" (SCANeR state != 5) every skip_every-th cycle.
inline bool test_is_valid(long n, long skip_every) {
    return !(skip_every > 0 && n > 0 && (n % skip_every) == (skip_every - 1));
}
