// SPDX-License-Identifier: MIT

#include "sim.h"
#include "log.h"

namespace vsim {

static ps_t half_period(double freq_hz)
{
    ps_t half = (ps_t)(0.5e12 / freq_hz + 0.5);
    return half ? half : 1;
}

Clock::Clock(const std::string& name, uint8_t* pin, double freq_hz)
    : name_(name)
    , pin_(pin)
    , freq_hz_(freq_hz)
    , half_ps_(half_period(freq_hz))
    , next_ps_(half_ps_)
    , running_(true)
    , cycles_(0)
{
    *pin_ = 0;
}

void Clock::set_freq(double freq_hz)
{
    freq_hz_ = freq_hz;
    half_ps_ = half_period(freq_hz);
}

Kernel::Kernel(std::function<void()> eval)
    : eval_(eval)
    , now_ps_(0)
{
}

Clock* Kernel::add_clock(const std::string& name, uint8_t* pin, double freq_hz)
{
    Clock* c = new Clock(name, pin, freq_hz);
    c->next_ps_ = now_ps_ + c->half_ps_;
    clocks_.push_back(c);
    return c;
}

void Kernel::step()
{
    ps_t t = ~(ps_t)0;
    for (Clock* c : clocks_) {
        if (c->next_ps_ < t)
            t = c->next_ps_;
    }

    now_ps_ = t;
    g_log_time_ps = t;
    rising_.clear();

    for (Clock* c : clocks_) {
        if (c->next_ps_ != t)
            continue;

        c->next_ps_ += c->half_ps_;
        if (!c->running_ && !*c->pin_)
            continue;

        if (!*c->pin_) {
            rising_.push_back(c);
            for (Component* m : c->comps_)
                m->sample();
        }
        *c->pin_ = !*c->pin_;
    }

    eval_();
    if (dump_)
        dump_(t);

    for (Clock* c : rising_) {
        c->cycles_++;
        for (Component* m : c->comps_)
            m->drive();
    }
}

void Kernel::run_cycles(Clock* clk, uint64_t cycles)
{
    uint64_t end = clk->cycles() + cycles;
    while (clk->cycles() < end)
        step();
}

void Kernel::reset_components()
{
    for (Clock* c : clocks_) {
        for (Component* m : c->comps_)
            m->reset();
    }
}

}
