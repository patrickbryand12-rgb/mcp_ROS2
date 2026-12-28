// mca/io.h - where the motion data comes from (InputSource) and where the
// platform command goes (OutputSink). The core (Mca) knows neither.
//
// Add a new data source (e.g. CARLA) or a new destination (serial link to the
// Arduino, ROS 2 topic) by implementing one of these two small interfaces.
#pragma once
#include <memory>
#include <string>

#include "mca/types.h"

namespace mca {

class InputSource {
public:
    virtual ~InputSource() = default;
    // Fill 'in' with the next sample. Return false when there is no more data.
    // May block (a live source waits for the simulator).
    virtual bool next(Inputs& in) = 0;
    // Short description for the start-up message.
    virtual std::string describe() const = 0;
};

class OutputSink {
public:
    virtual ~OutputSink() = default;
    virtual bool write(const Outputs& out) = 0;
    virtual std::string describe() const = 0;
};

// ---- ready-made sources -----------------------------------------------------

// Sine test signal (no simulator needed). All channels are consistent with each
// other: the velocities are the derivatives of the angles.
struct SineSettings {
    double frequency_rad_s = 1.0;  // "sineWaveFrequency" of the test harness
    double accel_amplitude = 1.0;  // m/s^2 on channels 73 and 74
    double angle_amplitude = 0.1;  // roll / pitch angle (same unit as the SCANeR export)
    double yaw_rate_amplitude = 1.0;
    double dt = 0.02;              // seconds between samples
    long steps = 2000;             // number of samples, <= 0: endless
};
std::unique_ptr<InputSource> make_sine_source(const SineSettings& s);

// Replays a record file written by the test harness / WriteMatrixToTextFile.m:
// 8 columns per line  [time yawRate pitchRate rollRate accelX accelY pitchAngle rollAngle].
// Returns nullptr and sets 'error' if the file cannot be opened.
std::unique_ptr<InputSource> make_record_source(const std::string& path, std::string& error);

// Live SCANeR source (export channels 73..80). Only available when the program
// is built with MCA_WITH_SCANER and the SCANeR API; otherwise returns nullptr.
std::unique_ptr<InputSource> make_scaner_source(int argc, char** argv, std::string& error);

// ---- ready-made sinks ---------------------------------------------------------

// Shared memory block "SRSMotionInterface" read by the SimTools plugin
// (3 doubles: roll, pitch, yaw). Windows only; nullptr elsewhere.
std::unique_ptr<OutputSink> make_shared_memory_sink(std::string& error);

// One line per sample "roll<TAB>pitch<TAB>yaw", full double precision.
std::unique_ptr<OutputSink> make_csv_sink(const std::string& path, std::string& error);

}  // namespace mca
