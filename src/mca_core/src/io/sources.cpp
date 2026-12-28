// Input sources that need no simulator: sine test signal and record replay.
#include <cmath>
#include <fstream>

#include "mca/io.h"

namespace mca {

namespace {

class SineSource : public InputSource {
public:
    explicit SineSource(const SineSettings& s) : s_(s) {}
    bool next(Inputs& in) override {
        if (s_.steps > 0 && i_ >= s_.steps) return false;
        const double t = static_cast<double>(i_) * s_.dt;
        const double w = s_.frequency_rad_s;
        in = Inputs();
        in.accel_y_roll = s_.accel_amplitude * std::sin(w * t);
        in.accel_x_pitch = s_.accel_amplitude * std::sin(w * t + 1.5707963267948966);
        in.angle_roll = s_.angle_amplitude * std::sin(w * t);
        in.angle_pitch = s_.angle_amplitude * std::sin(w * t + 1.5707963267948966);
        in.angvel_roll = s_.angle_amplitude * w * std::cos(w * t);
        in.angvel_pitch = s_.angle_amplitude * w * std::cos(w * t + 1.5707963267948966);
        in.angvel_yaw = s_.yaw_rate_amplitude * std::sin(w * t);
        in.valid = true;
        ++i_;
        return true;
    }
    std::string describe() const override { return "sine test signal"; }

private:
    SineSettings s_;
    long i_ = 0;
};

class RecordSource : public InputSource {
public:
    explicit RecordSource(std::string path) : path_(std::move(path)), f_(path_) {}
    bool is_open() const { return f_.is_open(); }
    bool next(Inputs& in) override {
        double c[8];
        for (int j = 0; j < 8; ++j) {
            if (!(f_ >> c[j])) return false;  // end of file or malformed line
        }
        in = Inputs();
        in.angvel_yaw = c[1];
        in.angvel_pitch = c[2];
        in.angvel_roll = c[3];
        in.accel_x_pitch = c[4];
        in.accel_y_roll = c[5];
        in.angle_pitch = c[6];
        in.angle_roll = c[7];
        in.valid = true;
        return true;
    }
    std::string describe() const override { return "record file " + path_; }

private:
    std::string path_;
    std::ifstream f_;
};

}  // namespace

std::unique_ptr<InputSource> make_sine_source(const SineSettings& s) {
    return std::unique_ptr<InputSource>(new SineSource(s));
}

std::unique_ptr<InputSource> make_record_source(const std::string& path, std::string& error) {
    std::unique_ptr<RecordSource> src(new RecordSource(path));
    if (!src->is_open()) {
        error = "cannot open record file '" + path + "'";
        return nullptr;
    }
    return std::unique_ptr<InputSource>(src.release());
}

}  // namespace mca
