// SPDX-License-Identifier: MIT
//
// A device model that generates clocks (a programmable clock generator, a
// PLL inside a transceiver). A board asks it for the frequency of an output
// and follows the changes, so the simulated clocks are the ones the host
// software has programmed.

#ifndef VSIM_CORE_CLOCK_SOURCE_H
#define VSIM_CORE_CLOCK_SOURCE_H

#include <functional>

namespace vsim {

class ClockSource {
public:
    virtual ~ClockSource() {}

    // Frequency of output `n` in Hz; 0: the output is off.
    virtual double output_hz(unsigned n) const = 0;

    // The board installs a callback that is called after the outputs change.
    void on_change(std::function<void()> cb) { cb_ = cb; }

protected:
    void outputs_changed() { if (cb_) cb_(); }

private:
    std::function<void()> cb_;
};

}

#endif
