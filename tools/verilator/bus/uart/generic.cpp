// SPDX-License-Identifier: MIT
//
// Simple UART devices.
//
//   echo      sends every received byte back
//   console   prints what the design sends, line by line, to the daemon log
//   nmea      GPS receiver: sends a $GPRMC / $GPGGA pair every period.
//             Options: period=<ms of simulation time> (default 20; a real
//             receiver uses 1000, which is a long wall-clock wait in the
//             simulator)

#include "uart_bus.h"
#include "../../core/log.h"

#include <cstdio>

namespace {

class Echo : public vsim::UartDevice {
public:
    explicit Echo(const vsim::Params&) {}

    void received(uint8_t byte) override { send(byte); }
};

class Console : public vsim::UartDevice {
public:
    explicit Console(const vsim::Params&) {}

    void received(uint8_t byte) override
    {
        if (byte == '\n' || line_.size() >= 200) {
            VINFO("UART", "%s: %s", name().c_str(), line_.c_str());
            line_.clear();
        } else if (byte != '\r') {
            line_ += (byte >= 0x20 && byte < 0x7f) ? (char)byte : '.';
        }
    }

    void reset() override { line_.clear(); }

private:
    std::string line_;
};

class Nmea : public vsim::UartDevice {
public:
    explicit Nmea(const vsim::Params& p)
        : period_us_((uint64_t)p.num("period", 20) * 1000)
        , next_us_(0)
        , fix_(0)
    {
    }

    void reset() override
    {
        next_us_ = 0;
        fix_ = 0;
    }

    void poll(uint64_t time_us) override
    {
        if (time_us < next_us_ || pending())
            return;
        next_us_ = time_us + period_us_;

        unsigned s = fix_++;
        char body[96];

        snprintf(body, sizeof(body), "GPRMC,%02u%02u%02u.00,A,5231.200,N,01324.300,E,0.0,0.0,010125,,,A",
                 (s / 3600) % 24, (s / 60) % 60, s % 60);
        sentence(body);
        snprintf(body, sizeof(body), "GPGGA,%02u%02u%02u.00,5231.200,N,01324.300,E,1,08,0.9,34.0,M,42.0,M,,",
                 (s / 3600) % 24, (s / 60) % 60, s % 60);
        sentence(body);
    }

private:
    void sentence(const char* body)
    {
        unsigned sum = 0;
        for (const char* p = body; *p; p++)
            sum ^= (unsigned char)*p;

        char line[128];
        snprintf(line, sizeof(line), "$%s*%02X\r\n", body, sum);
        send(std::string(line));
    }

    uint64_t period_us_;
    uint64_t next_us_;
    unsigned fix_;
};

VSIM_REGISTER_UART_DEVICE("echo", Echo, "sends every received byte back")
VSIM_REGISTER_UART_DEVICE("console", Console, "prints the text the design sends")
VSIM_REGISTER_UART_DEVICE("nmea", Nmea, "GPS receiver sending NMEA sentences (period=<ms>)")

}
