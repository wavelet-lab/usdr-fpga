// SPDX-License-Identifier: MIT
//
// LMS6002D style sample interface: one 12-bit bus per direction, I and Q
// multiplexed on consecutive clocks and marked by IQSEL. One complex sample
// takes two clocks, so the sample rate is half of the port clock. The level
// of IQSEL that marks I is a setting of the chip; each port takes the level
// its side of the gateware expects.
//
// The RX port plays a SampleSource into the design, the TX port collects
// what the design sends to the DAC. Attach each to the clock of its
// direction.

#ifndef VSIM_STREAM_LMS6_PORT_H
#define VSIM_STREAM_LMS6_PORT_H

#include "../core/sim.h"
#include "sample_source.h"

namespace vsim {

struct Lms6RxPins {
    uint16_t* data;     // 12 bit, design input
    uint8_t*  iqsel;    // design input
};

class Lms6RxPort : public Component {
public:
    // i_sel: level of IQSEL while I is on the bus
    Lms6RxPort(const Lms6RxPins& pins, bool i_sel);

    void set_source(std::unique_ptr<SampleSource> src) { src_ = std::move(src); }

    uint64_t samples() const { return count_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    Lms6RxPins pins_;
    bool     i_sel_;
    std::unique_ptr<SampleSource> src_;
    Iq       cur_;
    bool     sel_;      // true: I is on the bus
    uint64_t count_;
};

struct Lms6TxPins {
    const uint16_t* data;     // 12 bit, design output
    const uint8_t*  iqsel;    // design output
    const uint8_t*  enable;   // design output: TX is streaming
};

class Lms6TxPort : public Component {
public:
    // i_sel: level of IQSEL while I is on the bus
    Lms6TxPort(const Lms6TxPins& pins, bool i_sel);

    void set_sink(std::unique_ptr<SampleSink> sink) { sink_ = std::move(sink); }

    uint64_t samples() const { return count_; }

    void sample() override;
    void drive() override {}
    void reset() override;

private:
    Lms6TxPins pins_;
    bool     i_sel_;
    std::unique_ptr<SampleSink> sink_;
    int16_t  i_;
    bool     have_i_;
    uint64_t count_;
};

}

#endif
