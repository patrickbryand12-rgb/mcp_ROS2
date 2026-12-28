// mca/params.h - every tunable constant of the MCA in one struct.
#pragma once

namespace mca {

struct Params {
    // ---- time base ---------------------------------------------------------
    // Original: global T = 0.02. NOT stored in the config file. The thesis
    // speaks of 100 Hz data, the offline harness uses 0.01 - to be confirmed
    // (see Code_Flaws_MCA_v1.9.txt, item 3).
    double T = 0.02;
    double g = 9.80665;

    // ---- gains on the inputs ----------------------------------------------
    double roll_acc_gain = 10.0;   // rollAccelerationGain
    double roll_vel_gain = 10.0;   // rollAngularVelocityGain (also scales the ANGLE in angle-input mode)
    double pitch_acc_gain = 10.0;  // pitchAccelerationGain
    double pitch_vel_gain = 10.0;  // pitchAngularVelocityGain (also scales the ANGLE in angle-input mode)
    double yaw_gain = 100.0;       // yawGain

    // ---- filter break frequencies -----------------------------------------
    double roll_hp = 4.0, roll_lp = 5.0;
    double pitch_hp = 2.5, pitch_lp = 8.0;
    double yaw_hp = 1.0;

    // ---- yaw washout --------------------------------------------------------
    double yaw_indifference = 1.0;  // AngularVelocityZIndifference
    double epsilon = 0.01;          // derived: 2*T*yaw_indifference (see finalize())

    // ---- optimisation weights ---------------------------------------------
    double kp_roll = 1.0, ke_roll = 1.0;
    double kp_pitch = 1.0, ke_pitch = 1.0;
    double ks_roll = 1.0, ks_pitch = 1.0;
    double l_roll = 1.0, l_pitch = 1.0;  // l_roll_k, l_pitch_k

    // ---- bounds -----------------------------------------------------------
    double roll_vel_bound = 100.0, pitch_vel_bound = 100.0, yaw_vel_bound = 750.0;
    double roll_angle_bound = 10.0, pitch_angle_bound = 10.0, yaw_angle_bound = 75.0;
    double roll_prime = 0.7, pitch_prime = 0.7, yaw_prime = 0.7;  // *AngleBoundPrime
    double roll_soft = 10.0, pitch_soft = 10.0, yaw_soft = 75.0;  // angle_*_SoftwareBound

    // ---- switches ----------------------------------------------------------
    bool using_extra_multiplier = true;       // boundary smoothing function
    bool using_original_yaw_equation = true;  // UsingOriginalYawOptimizationEquation
    bool using_angular_position_input = true; // true: SCANeR angle is the reference (final system)

    // Only used when using_angular_position_input == false (integrator mode).
    double min_roll = -0.5, max_roll = 0.5;
    double min_pitch = -0.5, max_pitch = 0.5;

    // ---- behaviour kept from version 1.9 on purpose ------------------------
    // In 1.9 the reference angle for the optimisation is read BEFORE the new
    // angle of the same cycle is stored, so it is one cycle old (flaw 7 in
    // Code_Flaws_MCA_v1.9.txt). true = identical to 1.9. Set false for the fix.
    bool one_sample_angle_lag = true;

    // Same defaults as the global variables of Motion Interface.cpp 1.9, used
    // when no configuration file is read.
    static Params legacy_defaults() { return Params(); }

    // Recompute derived values. Call after changing T or yaw_indifference.
    void finalize() { epsilon = 2.0 * T * yaw_indifference; }
};

}  // namespace mca
