// SPDX-License-Identifier: MIT

#include "i2c_bus.h"
#include "../../core/log.h"

namespace vsim {

////////////////////////////////////////////////////////////////////////////////
// I2cRegDevice

I2cRegDevice::I2cRegDevice(unsigned addr_bytes, unsigned data_bytes, bool msb_first, bool auto_increment)
    : addr_bytes_(addr_bytes)
    , data_bytes_(data_bytes)
    , msb_first_(msb_first)
    , auto_inc_(auto_increment)
    , ptr_(0)
    , addr_cnt_(0)
    , data_cnt_(0)
    , shift_(0)
    , rd_value_(0)
{
}

uint32_t I2cRegDevice::reg_read(uint32_t reg)
{
    auto it = regs_.find(reg);
    return it == regs_.end() ? 0 : it->second;
}

void I2cRegDevice::reg_write(uint32_t reg, uint32_t value)
{
    regs_[reg] = value;
}

void I2cRegDevice::reset()
{
    regs_ = defaults_;
    ptr_ = 0;
    addr_cnt_ = 0;
    data_cnt_ = 0;
}

bool I2cRegDevice::start(bool read)
{
    if (!read)
        addr_cnt_ = 0;
    data_cnt_ = 0;
    shift_ = 0;
    return true;
}

bool I2cRegDevice::write(uint8_t data)
{
    if (addr_cnt_ < addr_bytes_) {
        ptr_ = (addr_cnt_ == 0) ? data : ((ptr_ << 8) | data);
        addr_cnt_++;
        return true;
    }

    if (msb_first_)
        shift_ = (shift_ << 8) | data;
    else
        shift_ |= (uint32_t)data << (8 * data_cnt_);

    if (++data_cnt_ == data_bytes_) {
        VDBG("I2C", "%s: reg[%02x] <= %0*x", name().c_str(), ptr_, data_bytes_ * 2, shift_);
        reg_write(ptr_, shift_);
        data_cnt_ = 0;
        shift_ = 0;
        if (auto_inc_)
            ptr_++;
    }
    return true;
}

uint8_t I2cRegDevice::read()
{
    if (data_cnt_ == 0) {
        rd_value_ = reg_read(ptr_);
        VDBG("I2C", "%s: reg[%02x] => %0*x", name().c_str(), ptr_, data_bytes_ * 2, rd_value_);
    }

    unsigned idx = msb_first_ ? data_bytes_ - 1 - data_cnt_ : data_cnt_;
    uint8_t v = (uint8_t)(rd_value_ >> (8 * idx));

    if (++data_cnt_ == data_bytes_) {
        data_cnt_ = 0;
        if (auto_inc_)
            ptr_++;
    }
    return v;
}

////////////////////////////////////////////////////////////////////////////////
// I2cBus

I2cBus::I2cBus(const std::string& name, const I2cPins& pins)
    : name_(name)
    , pins_(pins)
{
    reset();
}

void I2cBus::attach(uint8_t addr, std::unique_ptr<I2cDevice> dev)
{
    if (dev->name().empty())
        dev->set_name(name_ + "@" + std::to_string(addr));
    dev->reset();
    devs_[addr & 0x7f] = std::move(dev);
}

bool I2cBus::attach(uint8_t addr, const std::string& model, const Params& params)
{
    std::unique_ptr<I2cDevice> dev = Registry<I2cDevice>::create(model, params);
    if (!dev)
        return false;

    char name[64];
    snprintf(name, sizeof(name), "%s@%02x:%s", name_.c_str(), addr & 0x7f, model.c_str());
    dev->set_name(name);
    attach(addr, std::move(dev));
    return true;
}

I2cDevice* I2cBus::device(uint8_t addr)
{
    auto it = devs_.find(addr & 0x7f);
    return it == devs_.end() ? nullptr : it->second.get();
}

void I2cBus::reset()
{
    state_ = ST_IDLE;
    addr_phase_ = false;
    cur_ = nullptr;
    bits_ = 0;
    shift_ = 0;
    ack_ = false;
    master_ack_ = false;
    pull_sda_ = false;
    prev_scl_ = true;
    prev_sda_ = true;

    for (auto& d : devs_)
        d.second->reset();

    pins_.scl_in.set(true);
    pins_.sda_in.set(true);
}

void I2cBus::sample()
{
    bool scl = !pins_.scl_oe.get();
    bool sda = !pins_.sda_oe.get() && !pull_sda_;

    // START / STOP: SDA changes while SCL stays high. Only the master does that.
    if (scl && prev_scl_ && sda != prev_sda_ && !pull_sda_) {
        if (!sda) {
            VTRACE("I2C", "%s: START", name_.c_str());
            state_ = ST_RX;
            addr_phase_ = true;
            bits_ = 0;
            shift_ = 0;
        } else {
            VTRACE("I2C", "%s: STOP", name_.c_str());
            if (cur_)
                cur_->stop();
            cur_ = nullptr;
            state_ = ST_IDLE;
        }
        pull_sda_ = false;
    } else if (scl && !prev_scl_) {
        // rising edge: data is valid
        switch (state_) {
        case ST_RX:
            shift_ = (uint8_t)((shift_ << 1) | (sda ? 1 : 0));
            if (++bits_ == 8) {
                if (addr_phase_) {
                    auto it = devs_.find(shift_ >> 1);
                    cur_ = (it == devs_.end()) ? nullptr : it->second.get();
                    ack_ = cur_ && cur_->start(shift_ & 1);
                    if (!cur_)
                        VDBG("I2C", "%s: no device at address %02x", name_.c_str(), shift_ >> 1);
                } else {
                    ack_ = cur_ && cur_->write(shift_);
                }
            }
            break;
        case ST_TX_ACK:
            master_ack_ = !sda;
            break;
        default:
            break;
        }
    } else if (!scl && prev_scl_) {
        // falling edge: the slave may change SDA
        switch (state_) {
        case ST_RX:
            if (bits_ == 8) {
                pull_sda_ = ack_;
                state_ = ST_RX_ACK;
            }
            break;
        case ST_RX_ACK:
            pull_sda_ = false;
            bits_ = 0;
            if (!ack_) {
                state_ = ST_IGNORE;
            } else if (addr_phase_ && (shift_ & 1)) {
                shift_ = cur_->read();
                pull_sda_ = !(shift_ & 0x80);
                bits_ = 1;
                state_ = ST_TX;
            } else {
                state_ = ST_RX;
            }
            addr_phase_ = false;
            shift_ = (state_ == ST_TX) ? shift_ : 0;
            break;
        case ST_TX:
            if (bits_ < 8) {
                pull_sda_ = !((shift_ << bits_) & 0x80);
                bits_++;
            } else {
                pull_sda_ = false;
                state_ = ST_TX_ACK;
            }
            break;
        case ST_TX_ACK:
            if (master_ack_) {
                shift_ = cur_->read();
                pull_sda_ = !(shift_ & 0x80);
                bits_ = 1;
                state_ = ST_TX;
            } else {
                pull_sda_ = false;
                state_ = ST_IGNORE;
            }
            break;
        default:
            break;
        }
    }

    prev_scl_ = scl;
    prev_sda_ = !pins_.sda_oe.get() && !pull_sda_;
}

void I2cBus::drive()
{
    pins_.scl_in.set(!pins_.scl_oe.get());
    pins_.sda_in.set(!pins_.sda_oe.get() && !pull_sda_);
}

}
