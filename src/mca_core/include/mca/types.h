// mca/types.h - plain data types exchanged with the MCA core.
// No I/O, no Windows, no SCANeR in this header.
#pragma once

namespace mca {

// One sample of vehicle motion. Field names keep the SCANeR export channel
// number that fed them in the original program (Motion Interface 1.9).
struct Inputs {
    double accel_x_pitch = 0.0;  // channel 73  longitudinal acceleration -> pitch
    double accel_y_roll  = 0.0;  // channel 74  lateral acceleration      -> roll
    double angvel_roll   = 0.0;  // channel 76  roll angular velocity
    double angvel_pitch  = 0.0;  // channel 77  pitch angular velocity
    double angvel_yaw    = 0.0;  // channel 78  yaw angular velocity
    double angle_roll    = 0.0;  // channel 79  roll angle
    double angle_pitch   = 0.0;  // channel 80  pitch angle
    // false = "no new data this cycle" (original: SCANeR state != PS_RUNNING).
    // The original still ran the optimisation half of the loop on the old
    // values; step() reproduces that.
    bool valid = true;
};

// Platform command: three angles, the same three doubles the SimTools plugin
// reads from the shared memory block "SRSMotionInterface".
struct Outputs {
    double roll  = 0.0;
    double pitch = 0.0;
    double yaw   = 0.0;
};

// Iteration state of one optimisation (original struct "Optimization").
struct AngleState {
    double km1 = 0.0;      // Angle_km1
    double k = 0.0;        // Angle_k
    double kp1 = 0.0;      // Angle_kp1
    double ref_k = 0.0;    // RefAngle_k
    double ref_kp1 = 0.0;  // RefAngle_kp1
};

// Which KKT case was taken (1, 2 or 3) - index 0 unused. For diagnostics and
// for tests that need to know every branch was exercised.
struct Stats {
    unsigned long steps = 0;
    unsigned long roll_case[4]  = {0, 0, 0, 0};
    unsigned long pitch_case[4] = {0, 0, 0, 0};
    unsigned long yaw_case[4]   = {0, 0, 0, 0};
    unsigned long yaw_pre_washout = 0;  // "yaw washout filtering" block taken
    unsigned long yaw_adaptive = 0;     // adaptive yaw block taken
    unsigned long roll_adaptive = 0;    // adaptive roll block taken
    unsigned long pitch_adaptive = 0;   // adaptive pitch block taken
};

}  // namespace mca

