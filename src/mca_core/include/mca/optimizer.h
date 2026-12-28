// mca/optimizer.h - the KKT-based optimisation and the adaptive washout filters.
// Pure functions: everything they need is passed in, nothing is global and
// nothing is written to a file. Port of the corresponding functions of
// Motion Interface.cpp 1.9 (names in brackets).
#pragma once
#include "mca/types.h"

namespace mca {
namespace detail {

// Boundary smoothing function  [ExtraMultiplier]
double extra_multiplier(double x, double maximum, double prop_max);

// KKT condition K1: both multipliers non-negative  [K1]
bool k1(double mu_1, double mu_2);

// KKT condition K4: angle and angle-rate within bounds  [K4]
bool k4(double angle_kp1, double angle_k, double angle_bound, double velocity_bound, double T);

// Case 2: put the angle on the bound with the sign of the unconstrained solution  [case2]
double case2(bool negative, double angle_bound);

// Case 3: move at the maximum rate towards the unconstrained solution  [case3]
double case3(double reserve_kp1, double angle_k, double velocity_bound, double T);

// Roll / pitch optimisation  [Optimization_RollPitch]
// a.kp1 is overwritten. Returns the case taken (1, 2 or 3).
int optimize_roll_pitch(AngleState& a, double b, double c, double W,
                        double angle_bound, double velocity_bound, double angle_bound_prime,
                        bool use_extra_multiplier, double T);

// Yaw optimisation  [Yaw_optimization]. omega = high-pass filtered yaw rate.
// a.ref_kp1 and a.kp1 are overwritten. Returns the case taken (1, 2 or 3).
int optimize_yaw(AngleState& a, double omega, double angle_bound, double velocity_bound,
                 double angle_bound_prime, bool use_extra_multiplier,
                 bool use_original_equation, double T);

// Adaptive washout filter for roll/pitch  [Adaptive_washout_filter_RollPitch]
// Returns true when the "beyond software bound" branch was taken.
bool adaptive_roll_pitch(AngleState& a, double software_bound);

// Adaptive washout filter for yaw  [Adaptive_washout_filter_Yaw]
// Returns true when the "beyond software bound" branch was taken.
bool adaptive_yaw(AngleState& a, double software_bound, double indifference, double T,
                  double epsilon);

}  // namespace detail
}  // namespace mca

