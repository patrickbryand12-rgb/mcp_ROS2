#include "mca/optimizer.h"

#include <cmath>

namespace mca {
namespace detail {

double extra_multiplier(double x, double maximum, double prop_max) {
    double y;
    double a = -std::pow(maximum, 2) + 2 * std::pow(maximum, 2) * prop_max -
               std::pow(prop_max * maximum, 2);
    double b = 2 * prop_max * maximum - maximum;
    if (x > prop_max * maximum) {
        y = a / (x - b) + maximum;
    } else if (x < -prop_max * maximum) {
        y = a / (x + b) - maximum;
    } else {
        return x;
    }
    return y;
}

bool k1(double mu_1, double mu_2) { return (mu_1 >= 0) && (mu_2 >= 0); }

bool k4(double angle_kp1, double angle_k, double angle_bound, double velocity_bound, double T) {
    return ((std::pow(angle_kp1, 2) - std::pow(angle_bound, 2)) <= 0) &&
           ((std::pow((angle_kp1 - angle_k), 2) - std::pow((velocity_bound * T), 2)) <= 0);
}

double case2(bool negative, double angle_bound) { return negative ? -angle_bound : angle_bound; }

double case3(double reserve_kp1, double angle_k, double velocity_bound, double T) {
    if (reserve_kp1 > angle_k) return angle_k + velocity_bound * T;
    return angle_k - velocity_bound * T;
}

int optimize_roll_pitch(AngleState& a, double b, double c, double W,
                        double angle_bound, double velocity_bound, double angle_bound_prime,
                        bool use_extra_multiplier, double T) {
    a.kp1 = (b + W * c) / (1 + W);
    if (use_extra_multiplier) {
        a.kp1 = extra_multiplier(a.kp1, angle_bound, angle_bound_prime);
    }
    const double reserve_kp1 = a.kp1;

    // Case 1: unconstrained solution is feasible
    if (k4(a.kp1, a.k, angle_bound, velocity_bound, T)) return 1;

    // Case 2: angle on its bound
    const bool negative = std::signbit(a.kp1);
    a.kp1 = case2(negative, angle_bound);
    const double mu_1 = (b + W * c) / a.kp1 - 1 - W;
    if (k1(mu_1, 0.0) && k4(a.kp1, a.k, angle_bound, velocity_bound, T)) return 2;

    // Case 3: rate limited
    a.kp1 = case3(reserve_kp1, a.k, velocity_bound, T);
    return 3;
}

int optimize_yaw(AngleState& a, double omega, double angle_bound, double velocity_bound,
                 double angle_bound_prime, bool use_extra_multiplier,
                 bool use_original_equation, double T) {
    if (use_original_equation) {
        a.ref_kp1 = a.k + omega * T;
    } else {
        a.ref_kp1 = omega;
    }
    if (use_extra_multiplier) {
        a.ref_kp1 = extra_multiplier(a.ref_kp1, angle_bound, angle_bound_prime);
    }
    a.kp1 = a.ref_kp1;
    const double reserve_kp1 = a.kp1;

    if (k4(a.kp1, a.k, angle_bound, velocity_bound, T)) return 1;

    const bool negative = std::signbit(a.kp1);
    a.kp1 = case2(negative, angle_bound);
    const double mu_1 = a.ref_kp1 / a.kp1 - 1;
    if (k1(mu_1, 0.0) && k4(a.kp1, a.k, angle_bound, velocity_bound, T)) return 2;

    a.kp1 = case3(reserve_kp1, a.k, velocity_bound, T);
    return 3;
}

bool adaptive_roll_pitch(AngleState& a, double software_bound) {
    if (std::fabs(a.k) > software_bound) {
        a.kp1 = a.k;
        return true;
    }
    return false;
}

bool adaptive_yaw(AngleState& a, double software_bound, double indifference, double T,
                  double epsilon) {
    bool beyond = false;
    if (std::fabs(a.k) > software_bound) {
        beyond = true;
        if (std::signbit(a.k)) {
            a.kp1 = a.k + indifference * T;
        } else {
            a.kp1 = a.k - indifference * T;
        }
    }
    if (a.k * a.kp1 < 0 || std::fabs(a.kp1) <= epsilon) {
        a.kp1 = 0;
    }
    return beyond;
}

}  // namespace detail
}  // namespace mca

