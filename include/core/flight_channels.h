#pragma once

#include <string>
#include <vector>

// One display channel of the flight view. Which source feeds it (the `key`)
// is bound by the GUI layer; core only parses the display definition.
struct FlightChannel {
    std::string key;       // binding key, e.g. "dist", "conf", "x"
    std::string label;     // shown label (Chinese ok, no spaces)
    std::string unit;      // shown unit, e.g. "m", "%", "°"
    int         decimals = 2;   // decimal places 0..4
    bool        hero     = false;  // big "primary" card
    bool        enabled  = true;   // shown on the flight view
};

/// Parse a flight_channels.txt-style definition file. Returns true if at
/// least one channel was parsed; malformed rows are skipped with a warning.
bool read_flight_channels(const std::string& filepath,
                          std::vector<FlightChannel>& channels);
