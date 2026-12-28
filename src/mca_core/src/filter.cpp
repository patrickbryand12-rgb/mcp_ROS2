// Port of Filters.cpp (Simulink Coder, ert, ODE3 fixed step) for the scalar
// system  x' = -wc*x + u.   See include/mca/filter.h for the output quirk.
#include "mca/filter.h"

namespace mca {

double FirstOrderFilter::step(double u) {
    // Butcher tableau of ODE3 (Bogacki-Shampine), as in rt_ertODEUpdateContinuousStates.
    static const double A[3] = {1.0 / 2.0, 3.0 / 4.0, 1.0};  // (kept for reference)
    static const double B[3][3] = {
        {1.0 / 2.0, 0.0, 0.0},
        {0.0, 3.0 / 4.0, 0.0},
        {2.0 / 9.0, 1.0 / 3.0, 4.0 / 9.0}};
    (void)A;

    const double h = h_;
    const double y = x_;  // state at the start of the step

    // f0 = f(t, y)
    const double f0 = -wc_ * y + u;

    // stage 1
    double hB[3];
    hB[0] = h * B[0][0];
    double x = y + (f0 * hB[0]);
    const double f1 = -wc_ * x + u;

    // stage 2 - the filter output the caller sees is evaluated HERE
    hB[0] = h * B[1][0];
    hB[1] = h * B[1][1];
    x = y + (f0 * hB[0] + f1 * hB[1]);
    const double out = (kind_ == Kind::HighPass) ? (-wc_ * x + u) : (wc_ * x);
    const double f2 = -wc_ * x + u;

    // final update
    hB[0] = h * B[2][0];
    hB[1] = h * B[2][1];
    hB[2] = h * B[2][2];
    x_ = y + (f0 * hB[0] + f1 * hB[1] + f2 * hB[2]);

    return out;
}

}  // namespace mca
