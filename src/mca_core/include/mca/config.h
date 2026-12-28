// mca/config.h - reads the legacy "ConfigurationMotionInterfaceSoftware*.txt" file.
//
// Format of version 1.9: 39 lines, each "name = value;alternative;alternative..."
// Only the FIRST number of a line is used; the rest are remembered alternatives.
// The lines are matched by POSITION, not by name (as in the original), so the
// order must not change. Unlike the original this loader:
//   * reports a missing file instead of silently using defaults,
//   * requires exactly 39 numeric lines,
//   * checks that the values are usable (finite, non-zero where divided by...),
//   * never reads outside its array.
#pragma once
#include <string>
#include <vector>

#include "mca/params.h"

namespace mca {

struct ConfigResult {
    bool ok = false;
    std::string error;                 // set when ok == false
    std::vector<std::string> warnings; // e.g. a line whose name differs from the expected one
    std::vector<double> raw;           // the 39 numbers as read
};

// Fills p from the file. T (the time step) is not part of the file; it is left
// as it is in p and p.finalize() is called at the end.
//
// legacy_numbers: false (default) = exact decimal conversion. true = convert numbers the way
// 1.9 did (digit by digit, number + pow(0.1,k)*digit), which is off by about one bit for
// values such as 0.7 -> 0.7000000000000001. Only needed to reproduce 1.9 results bit for bit.
ConfigResult load_legacy_config(const std::string& path, Params& p, bool legacy_numbers = false);

// Same, from text already in memory (used by the tests).
ConfigResult parse_legacy_config(const std::string& text, Params& p, bool legacy_numbers = false);

// Names of the 39 lines in order, as used in the original file.
const std::vector<std::string>& legacy_config_names();

}  // namespace mca

