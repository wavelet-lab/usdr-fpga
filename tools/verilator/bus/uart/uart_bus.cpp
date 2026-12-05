// SPDX-License-Identifier: MIT

#include "uart_bus.h"
#include "../../core/log.h"

namespace vsim {

UartBus::UartBus(const std::string& name, const UartPins& pins, double clk_hz, unsigned baud)
    : name_(name)
    , pins_(pins)
    , clk_per_bit_(clk_hz / baud)
    , kernel_(nullptr)
{
    reset();
}

void UartBus::attach(std::unique_ptr<UartDevice> dev)
{
    if (dev->name().empty())
        dev->set_name(name_);
    dev->reset();
    dev_ = std::move(dev);
}

bool UartBus::attach(const std::string& model, const Params& params)
{
    std::unique_ptr<UartDevice> dev = Registry<UartDevice>::create(model, params);
    if (!dev)
        return false;

    dev->set_name(name_ + ":" + model);
    attach(std::move(dev));
    return true;
}

void UartBus::reset()
{
    rx_prev_ = true;
    rx_busy_ = false;
    rx_next_ = 0;
    rx_bits_ = 0;
    rx_shift_ = 0;
    tx_busy_ = false;
    tx_next_ = 0;
    tx_bits_ = 0;
    tx_shift_ = 0;
    tx_level_ = true;
    clk_ = 0;
    poll_next_ = 0;

    if (dev_) {
        dev_->txq_.clear();
        dev_->reset();
    }
    pins_.rxd.set(true);
}

void UartBus::sample()
{
    clk_ += 1.0;

    // Receiver: start bit, then sample the middle of the 8 data bits and the stop bit
    bool txd = pins_.txd.get() || (pins_.txd_oe.connected() && !pins_.txd_oe.get());
    if (!rx_busy_) {
        if (rx_prev_ && !txd) {
            rx_busy_ = true;
            rx_bits_ = 0;
            rx_shift_ = 0;
            rx_next_ = clk_ + 1.5 * clk_per_bit_;
        }
    } else if (clk_ >= rx_next_) {
        if (rx_bits_ < 8) {
            rx_shift_ |= (txd ? 1u : 0u) << rx_bits_;
            rx_bits_++;
            rx_next_ += clk_per_bit_;
        } else {
            rx_busy_ = false;
            if (!txd)
                VDBG("UART", "%s: framing error", name_.c_str());
            else if (dev_)
                dev_->received((uint8_t)rx_shift_);
        }
    }
    rx_prev_ = txd;

    if (!dev_)
        return;

    if (clk_ >= poll_next_) {
        poll_next_ = clk_ + clk_per_bit_;
        dev_->poll(kernel_ ? kernel_->now() / 1000000 : 0);
    }

    // Transmitter: start bit, 8 data bits LSB first, stop bit
    if (!tx_busy_) {
        if (!dev_->txq_.empty()) {
            tx_shift_ = 0x200u | ((unsigned)dev_->txq_.front() << 1);
            dev_->txq_.pop_front();
            tx_bits_ = 0;
            tx_busy_ = true;
            tx_next_ = clk_;
        }
    }
    if (tx_busy_ && clk_ >= tx_next_) {
        if (tx_bits_ < 10) {
            tx_level_ = (tx_shift_ >> tx_bits_) & 1;
            tx_bits_++;
            tx_next_ += clk_per_bit_;
        } else {
            tx_busy_ = false;
        }
    }
}

void UartBus::drive()
{
    pins_.rxd.set(tx_level_);
}

}
