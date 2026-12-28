// mca/filter.h - first-order high-pass / low-pass filter.
//
// Replaces the Simulink-generated "Filters.cpp/.h" of version 1.9, which needs
// MATLAB R2019a headers (rtw_continuous.h, rtw_solver.h) to build. The maths is
// reproduced exactly, including one property of the generated code:
//
//   The generated Filters_step() computes the output first, but then the ODE3
//   solver calls Filters_step() again for its minor stages, and each call
//   overwrites the output. The value the caller finally sees is evaluated at the
//   state of the SECOND solver stage, not at the state at the start of the step.
//
// That behaviour is kept so results match version 1.9 bit for bit
// (tests/test_equivalence.cpp proves it against the original generated code).
#pragma once

namespace mca {

class FirstOrderFilter {
public:
    enum class Kind { HighPass, LowPass };

    FirstOrderFilter(Kind kind, double cutoff_rad_s, double dt)
        : kind_(kind), wc_(cutoff_rad_s), h_(dt) {}

    // One sample. Returns the filter output.
    double step(double u);

    void reset() { x_ = 0.0; }
    double cutoff() const { return wc_; }

private:
    Kind kind_;
    double wc_;   // "cutOffFrequency" of the original (used directly as rate)
    double h_;    // step size
    double x_ = 0.0;
};

}  // namespace mca
