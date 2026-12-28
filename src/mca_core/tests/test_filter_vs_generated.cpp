// Compares mca::FirstOrderFilter with the ORIGINAL Simulink-generated Filters.cpp
// (built with MATLAB's headers) sample by sample, for the high-pass (type 1) and the
// low-pass (type 2).
#include <cmath>
#include <cstdio>
#include <cstring>

#include "Filters.h"
#include "mca/filter.h"

int main() {
    int fails = 0;
    const double cutoffs[3] = {0.5, 4.0, 8.0};
    for (int kind = 1; kind <= 2; ++kind) {
        for (double wc : cutoffs) {
            const double T = 0.02;
            // original
            static RT_MODEL_Filters_T M;
            static X_Filters_T X;
            std::memset(&M, 0, sizeof M);
            std::memset(&X, 0, sizeof X);
            real_T u_in = 0, y_out = 0;
            M.contStates = &X;
            Filters_initialize(&M, &u_in, &y_out, T);
            M.cutOffFrequency = wc;
            // new
            mca::FirstOrderFilter f(kind == 1 ? mca::FirstOrderFilter::Kind::HighPass
                                              : mca::FirstOrderFilter::Kind::LowPass, wc, T);
            long exact = 0, n = 5000;
            double maxd = 0;
            for (long i = 0; i < n; ++i) {
                const double u = 3.0 * std::sin(0.013 * i) + 0.7 * std::cos(0.37 * i) + (i % 500 < 50 ? 9.0 : 0.0);
                Filters_step(&M, u, &y_out, kind);
                const double y_new = f.step(u);
                if (y_new == y_out) ++exact;
                const double d = std::fabs(y_new - y_out);
                if (d > maxd) maxd = d;
            }
            std::printf("%s wc=%-4g : bit-identical %ld/%ld, max |diff| %.3g\n", kind == 1 ? "high-pass" : "low-pass ",
                        wc, exact, n, maxd);
            if (maxd > 1e-12) ++fails;
        }
    }
    std::printf(fails ? "FILTER MISMATCH\n" : "filter matches the generated code\n");
    return fails;
}

