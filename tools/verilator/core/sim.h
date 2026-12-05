// SPDX-License-Identifier: MIT
//
// Simulation kernel: clock generation and the order in which the models
// around the Verilated design run.
//
// Every model (PCIe bridge, bus engine, sample port) is a Component bound to
// one clock. On each rising edge of that clock the kernel calls
//
//   1. sample()  - before the edge: read the design outputs and decide the
//                  next state, exactly what a register clocked by this edge
//                  would see;
//   2. (the design is evaluated with the clock high)
//   3. drive()   - after the edge: write the new values to the design inputs.
//
// So a model behaves as synchronous logic in that clock domain with an ideal
// hold time, and an AXI-Stream transfer happens on an edge when valid and
// ready were both high in sample().

#ifndef VSIM_CORE_SIM_H
#define VSIM_CORE_SIM_H

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace vsim {

typedef uint64_t ps_t;

class Clock;

class Component {
public:
    virtual ~Component() {}

    virtual void sample() = 0;
    virtual void drive() = 0;

    // Called while the design is in reset, before the clocks run again.
    virtual void reset() {}
};

class Clock {
public:
    Clock(const std::string& name, uint8_t* pin, double freq_hz);

    void attach(Component* c) { comps_.push_back(c); }

    const std::string& name() const { return name_; }
    double   freq_hz() const { return freq_hz_; }
    uint64_t cycles() const { return cycles_; }

    // Takes effect on the next edge.
    void set_freq(double freq_hz);
    void set_running(bool on) { running_ = on; }
    bool running() const { return running_; }

private:
    friend class Kernel;

    std::string name_;
    uint8_t*    pin_;
    double      freq_hz_;
    ps_t        half_ps_;
    ps_t        next_ps_;
    bool        running_;
    uint64_t    cycles_;
    std::vector<Component*> comps_;
};

class Kernel {
public:
    explicit Kernel(std::function<void()> eval);

    Clock* add_clock(const std::string& name, uint8_t* pin, double freq_hz);

    // Evaluate the design without moving time (initial blocks, input changes).
    void settle() { eval_(); }

    // Advance to the next clock edge(s).
    void step();

    // Run until `clk` has made `cycles` more rising edges.
    void run_cycles(Clock* clk, uint64_t cycles);

    void reset_components();

    // Called after every evaluation with the simulation time (waveform dump).
    void set_dump(std::function<void(ps_t)> dump) { dump_ = dump; }

    ps_t now() const { return now_ps_; }

private:
    std::function<void()> eval_;
    std::function<void(ps_t)> dump_;
    std::vector<Clock*>   clocks_;
    std::vector<Clock*>   rising_;
    ps_t                  now_ps_;
};

}

#endif
