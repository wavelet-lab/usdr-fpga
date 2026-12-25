// SPDX-License-Identifier: MIT
//
// UART model (8N1) and the base class of mocked UART devices.
//
// UartBus receives what the design sends on TXD and hands whole bytes to the
// device; bytes the device queues with send() are shifted into RXD of the
// design.
//
// Writing a device
// ----------------
//     class Echo : public vsim::UartDevice {
//     public:
//         explicit Echo(const vsim::Params&) {}
//         void received(uint8_t byte) override { send(byte); }
//     };
//     VSIM_REGISTER_UART_DEVICE("echo", Echo, "sends every byte back")
//
// poll() is called once per bit time with the simulation time, for devices
// that talk without being asked (a GPS receiver for example).

#ifndef VSIM_BUS_UART_BUS_H
#define VSIM_BUS_UART_BUS_H

#include "../../core/pins.h"
#include "../../core/registry.h"
#include "../../core/sim.h"

#include <deque>
#include <memory>
#include <string>

namespace vsim {

class UartDevice {
public:
    virtual ~UartDevice() {}

    // One byte from the design.
    virtual void received(uint8_t byte) { (void)byte; }

    // Called every bit time. `time_us`: simulation time.
    virtual void poll(uint64_t time_us) { (void)time_us; }

    virtual void reset() {}

    const std::string& name() const { return name_; }
    void set_name(const std::string& n) { name_ = n; }

    // Queue bytes for the design.
    void send(uint8_t byte) { txq_.push_back(byte); }
    void send(const std::string& text) { txq_.insert(txq_.end(), text.begin(), text.end()); }

    // Bytes not sent yet.
    size_t pending() const { return txq_.size(); }

private:
    friend class UartBus;

    std::string name_;
    std::deque<uint8_t> txq_;
};

struct UartPins {
    PinRef txd;     // design output
    PinRef txd_oe;  // optional: the design drives TXD (else the line idles high)
    PinRef rxd;     // design input
};

class UartBus : public Component {
public:
    // clk_hz: frequency of the clock the bus is attached to.
    UartBus(const std::string& name, const UartPins& pins, double clk_hz, unsigned baud);

    void attach(std::unique_ptr<UartDevice> dev);
    bool attach(const std::string& model, const Params& params);

    void set_time_source(const Kernel* k) { kernel_ = k; }
    const std::string& name() const { return name_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    std::string name_;
    UartPins    pins_;
    double      clk_per_bit_;
    const Kernel* kernel_;
    std::unique_ptr<UartDevice> dev_;

    // receiver (design TXD)
    bool     rx_prev_;
    bool     rx_busy_;
    double   rx_next_;
    unsigned rx_bits_;
    unsigned rx_shift_;

    // transmitter (design RXD)
    bool     tx_busy_;
    double   tx_next_;
    unsigned tx_bits_;
    unsigned tx_shift_;
    bool     tx_level_;

    double   clk_;
    double   poll_next_;
};

#define VSIM_REGISTER_UART_DEVICE(model, Class, description) \
    VSIM_REGISTER_DEVICE(::vsim::UartDevice, model, Class, description)

}

#endif
