// mca/mca.h - the motion cueing algorithm as a self-contained object.
//
//   Inputs (7 values)  --->  Mca::step()  --->  Outputs (roll, pitch, yaw)
//
// The object owns all of its state (filters, optimisation state, previous
// samples). It does not read files, print, or know where its data comes from or
// goes to. Two Mca objects can run side by side without influencing each other
// (the original used global variables).
#pragma once
#include "mca/filter.h"
#include "mca/params.h"
#include "mca/types.h"

namespace mca {

class Mca {
public:
    explicit Mca(const Params& params);

    // Run one cycle. The cycle structure is that of the main loop of
    // Motion Interface.cpp 1.9:
    //   if (in.valid)  { filter the new inputs, update the reference angles }
    //   then always    { optimisation, adaptive filters, state transfer }
    Outputs step(const Inputs& in);

    // Back to the start-up state (filters and optimisation state zeroed).
    void reset();

    const Params& params() const { return p_; }
    const Stats& stats() const { return stats_; }

private:
    Params p_;
    Stats stats_;

    FirstOrderFilter hp_roll_, hp_pitch_, hp_yaw_, lp_roll_, lp_pitch_;

    // Optimisation state (Optimization_Roll / _Pitch / _Yaw)
    AngleState roll_, pitch_, yaw_;

    // Values the original kept in globals between cycles
    double hp_roll_y_ = 0, hp_pitch_y_ = 0, hp_yaw_y_ = 0;  // filter outputs
    double lp_roll_y_ = 0, lp_pitch_y_ = 0;
    double int_roll_out_ = 0, int_pitch_out_ = 0;  // Integrator_*_Out (the reference angles)
    // Copies taken inside the "new data" branch (AccelRe*, AngleRe*)
    double accel_re_y_hp_ = 0, accel_re_y_lp_ = 0, angle_re_x_int_ = 0;
    double accel_re_x_hp_ = 0, accel_re_x_lp_ = 0, angle_re_y_int_ = 0;

    void process_new_inputs(const Inputs& in);
    Outputs optimise();
    void integrator_step(double input, double& out, double angle, double min, double max,
                         double velocity_bound) const;
};

}  // namespace mca
