// SPDX-License-Identifier: MIT

#include "spi_bus.h"
#include "../../core/log.h"

namespace vsim {

////////////////////////////////////////////////////////////////////////////////
// SpiRegDevice

SpiRegDevice::SpiRegDevice(unsigned addr_bits, unsigned data_bits, bool write_flag)
    : addr_bits_(addr_bits)
    , data_bits_(data_bits)
    , write_flag_(write_flag)
    , wr_(false)
    , addr_(0)
    , data_(0)
    , out_(0)
{
}

uint32_t SpiRegDevice::reg_read(uint32_t reg)
{
    auto it = regs_.find(reg);
    return it == regs_.end() ? 0 : it->second;
}

void SpiRegDevice::reg_write(uint32_t reg, uint32_t value)
{
    regs_[reg] = value;
}

void SpiRegDevice::reset()
{
    regs_ = defaults_;
}

void SpiRegDevice::begin()
{
    wr_ = false;
    addr_ = 0;
    data_ = 0;
    out_ = ~0u;
}

void SpiRegDevice::bit_in(unsigned n, bool mosi)
{
    if (n == 0) {
        wr_ = (mosi == write_flag_);
    } else if (n <= addr_bits_) {
        addr_ = (addr_ << 1) | (mosi ? 1 : 0);
        if (n == addr_bits_ && !wr_) {
            out_ = reg_read(addr_);
            VDBG("SPI", "%s: reg[%0*x] => %0*x", name().c_str(), (addr_bits_ + 3) / 4, addr_,
                 (data_bits_ + 3) / 4, out_);
        }
    } else if (n <= addr_bits_ + data_bits_) {
        data_ = (data_ << 1) | (mosi ? 1 : 0);
    }
}

bool SpiRegDevice::bit_out(unsigned n)
{
    if (wr_ || n <= addr_bits_ || n > addr_bits_ + data_bits_)
        return false;

    return (out_ >> (addr_bits_ + data_bits_ - n)) & 1;
}

void SpiRegDevice::end(unsigned nbits)
{
    if (nbits == 0)
        return;     // chip select toggled without a clock (reset of the master)
    if (nbits != 1 + addr_bits_ + data_bits_) {
        VWARN("SPI", "%s: frame of %u bits ignored, %u expected", name().c_str(), nbits,
              1 + addr_bits_ + data_bits_);
        return;
    }
    if (wr_) {
        VDBG("SPI", "%s: reg[%0*x] <= %0*x", name().c_str(), (addr_bits_ + 3) / 4, addr_,
             (data_bits_ + 3) / 4, data_);
        reg_write(addr_, data_);
    }
}

////////////////////////////////////////////////////////////////////////////////
// SpiBus

SpiBus::SpiBus(const std::string& name, const SpiPins& pins)
    : name_(name)
    , pins_(pins)
{
    reset();
}

void SpiBus::attach(std::unique_ptr<SpiDevice> dev)
{
    if (dev->name().empty())
        dev->set_name(name_);
    dev->reset();
    dev_ = std::move(dev);
}

bool SpiBus::attach(const std::string& model, const Params& params)
{
    std::unique_ptr<SpiDevice> dev = Registry<SpiDevice>::create(model, params);
    if (!dev)
        return false;

    dev->set_name(name_ + ":" + model);
    attach(std::move(dev));
    return true;
}

void SpiBus::reset()
{
    prev_sclk_ = false;
    prev_sen_ = true;
    bits_ = 0;
    miso_ = true;
    if (dev_)
        dev_->reset();
    pins_.miso.set(true);
}

void SpiBus::sample()
{
    bool sen = pins_.sen.get();
    bool sclk = pins_.sclk.get();

    if (dev_) {
        if (prev_sen_ && !sen) {
            bits_ = 0;
            dev_->begin();
            miso_ = dev_->bit_out(0);
        } else if (!sen) {
            if (sclk && !prev_sclk_) {
                dev_->bit_in(bits_, pins_.mosi.get());
                bits_++;
            } else if (!sclk && prev_sclk_) {
                miso_ = dev_->bit_out(bits_);
            }
        } else if (!prev_sen_ && sen) {
            dev_->end(bits_);
            miso_ = true;
        }
    }

    prev_sen_ = sen;
    prev_sclk_ = sclk;
}

void SpiBus::drive()
{
    pins_.miso.set(miso_);
}

}
