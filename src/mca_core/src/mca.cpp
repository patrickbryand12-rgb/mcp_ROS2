#include "mca/mca.h"

#include <cmath>

#include "mca/optimizer.h"

namespace mca {

namespace {
const double RT_E = 2.7182818284590452354;  // rt_defines.h
}

using FK = FirstOrderFilter::Kind;

Mca::Mca(const Params& params)
    : p_(params),
      hp_roll_(FK::HighPass, params.roll_hp, params.T),
      hp_pitch_(FK::HighPass, params.pitch_hp, params.T),
      hp_yaw_(FK::HighPass, params.yaw_hp, params.T),
      lp_roll_(FK::LowPass, params.roll_lp, params.T),
      lp_pitch_(FK::LowPass, params.pitch_lp, params.T) {
    p_.finalize();
}

void Mca::reset() {
    *this = Mca(p_);
}

// Integrator mode only (usingAngularPositionInput == 0)  [step_Integrator]
// The reset speed T/20 is the value of folder "Motion Interface - 1.9".
void Mca::integrator_step(double input, double& out, double angle, double min, double max,
                          double velocity_bound) const {
    const double T = p_.T;
    if (angle < max && angle > min) {
        if (std::fabs(out) <= velocity_bound * T / 2) {
            out = input * T + out;
        } else {
            if (out > 0) {
                out = out - velocity_bound * T / 20;
            } else {
                out = out + velocity_bound * T / 20;
            }
        }
    } else {
        out = input * T + out;
    }
}

void Mca::process_new_inputs(const Inputs& in) {
    // gains
    const double hp_roll_u = p_.roll_acc_gain * in.accel_y_roll;
    const double hp_pitch_u = p_.pitch_acc_gain * in.accel_x_pitch;
    const double hp_yaw_u = p_.yaw_gain * in.angvel_yaw;
    const double lp_roll_u = p_.roll_acc_gain * in.accel_y_roll;
    const double lp_pitch_u = p_.pitch_acc_gain * in.accel_x_pitch;
    double int_roll_in = p_.roll_vel_gain * in.angvel_roll;
    double int_pitch_in = p_.pitch_vel_gain * in.angvel_pitch;

    // washout filters
    hp_roll_y_ = hp_roll_.step(hp_roll_u);
    hp_pitch_y_ = hp_pitch_.step(hp_pitch_u);
    hp_yaw_y_ = hp_yaw_.step(hp_yaw_u);
    lp_roll_y_ = lp_roll_.step(lp_roll_u);
    lp_pitch_y_ = lp_pitch_.step(lp_pitch_u);

    accel_re_y_hp_ = hp_roll_y_;
    accel_re_y_lp_ = lp_roll_y_;
    angle_re_x_int_ = int_roll_out_;  // previous cycle's reference (see Params::one_sample_angle_lag)
    accel_re_x_hp_ = hp_pitch_y_;
    accel_re_x_lp_ = lp_pitch_y_;
    angle_re_y_int_ = int_pitch_out_;

    if (p_.using_angular_position_input) {
        // final system: the SCANeR angle itself is the reference
        int_roll_in = p_.roll_vel_gain * in.angle_roll;
        int_pitch_in = p_.pitch_vel_gain * in.angle_pitch;
        int_roll_out_ = int_roll_in;
        int_pitch_out_ = int_pitch_in;
    } else {
        // integrate the angular velocities, with the reset towards zero
        int_roll_in = p_.roll_vel_gain * in.angvel_roll;
        int_pitch_in = p_.pitch_vel_gain * in.angvel_pitch;
        integrator_step(int_roll_in, int_roll_out_, in.angle_roll, p_.min_roll, p_.max_roll,
                        p_.roll_vel_bound);
        integrator_step(int_pitch_in, int_pitch_out_, in.angle_pitch, p_.min_pitch, p_.max_pitch,
                        p_.pitch_vel_bound);
    }

    if (!p_.one_sample_angle_lag) {  // fix of flaw 7 (off by default)
        angle_re_x_int_ = int_roll_out_;
        angle_re_y_int_ = int_pitch_out_;
    }
}

Outputs Mca::optimise() {
    const double T = p_.T;
    const double g = p_.g;

    // "Calculate blocks in between"
    const double W_lateral_roll = p_.kp_roll * std::fabs(accel_re_y_hp_) *
                                  std::pow(RT_E, -p_.ke_roll * std::fabs(roll_.k));
    const double angle_kp1_hp_roll =
        (-std::pow(T, 2) / p_.l_roll) * accel_re_y_hp_ + 2 * roll_.k - roll_.km1;
    const double b_roll = angle_re_x_int_ + p_.ks_roll * accel_re_y_lp_ / g;
    const double c_roll = angle_kp1_hp_roll;

    const double W_longitudinal_pitch = p_.kp_pitch * std::fabs(accel_re_x_hp_) *
                                        std::pow(RT_E, -p_.ke_pitch * std::fabs(pitch_.k));
    const double angle_kp1_hp_pitch =
        (std::pow(T, 2) / p_.l_pitch) * accel_re_x_hp_ + 2 * pitch_.k - pitch_.km1;
    const double b_pitch = angle_re_y_int_ - p_.ks_pitch * accel_re_x_lp_ / g;
    const double c_pitch = angle_kp1_hp_pitch;

    // Yaw washout filtering: when the yaw rate is inside the dead band, push the
    // yaw angle back to zero at the indifference rate.
    if (std::fabs(hp_yaw_y_) <= p_.yaw_indifference) {
        ++stats_.yaw_pre_washout;
        if (std::signbit(yaw_.k)) {
            yaw_.kp1 = yaw_.k + p_.yaw_indifference * T;
            hp_yaw_y_ = p_.yaw_indifference;
        } else {
            yaw_.kp1 = yaw_.k - p_.yaw_indifference * T;
            hp_yaw_y_ = -p_.yaw_indifference;
        }
    }

    // Optimisation
    ++stats_.roll_case[detail::optimize_roll_pitch(roll_, b_roll, c_roll, W_lateral_roll,
                                                   p_.roll_angle_bound, p_.roll_vel_bound,
                                                   p_.roll_prime, p_.using_extra_multiplier, T)];
    ++stats_.pitch_case[detail::optimize_roll_pitch(pitch_, b_pitch, c_pitch, W_longitudinal_pitch,
                                                    p_.pitch_angle_bound, p_.pitch_vel_bound,
                                                    p_.pitch_prime, p_.using_extra_multiplier, T)];
    ++stats_.yaw_case[detail::optimize_yaw(yaw_, hp_yaw_y_, p_.yaw_angle_bound, p_.yaw_vel_bound,
                                           p_.yaw_prime, p_.using_extra_multiplier,
                                           p_.using_original_yaw_equation, T)];

    // Adaptive washout filters
    if (detail::adaptive_roll_pitch(roll_, p_.roll_soft)) ++stats_.roll_adaptive;
    if (detail::adaptive_roll_pitch(pitch_, p_.pitch_soft)) ++stats_.pitch_adaptive;
    if (detail::adaptive_yaw(yaw_, p_.yaw_soft, p_.yaw_indifference, T, p_.epsilon)) {
        ++stats_.yaw_adaptive;
    }

    // Result of this cycle (kp1 values), then shift the iteration variables
    Outputs out;
    out.roll = roll_.kp1;
    out.pitch = pitch_.kp1;
    out.yaw = yaw_.kp1;

    roll_.km1 = roll_.k;
    roll_.k = roll_.kp1;
    pitch_.km1 = pitch_.k;
    pitch_.k = pitch_.kp1;
    yaw_.k = yaw_.kp1;
    yaw_.ref_k = yaw_.ref_kp1;
    return out;
}

Outputs Mca::step(const Inputs& in) {
    if (in.valid) process_new_inputs(in);
    ++stats_.steps;
    return optimise();
}

}  // namespace mca

