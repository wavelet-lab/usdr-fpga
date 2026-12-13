// SPDX-License-Identifier: MIT

#include "rffe_bus.h"
#include "../../core/log.h"

#include <cstdio>

namespace vsim {

////////////////////////////////////////////////////////////////////////////////
// RffeDevice

RffeDevice::RffeDevice()
    : usid_(0)
    , por_usid_(0)
    , gsid_(0)
{
}

uint32_t RffeDevice::reg_read(uint32_t reg)
{
    auto it = regs_.find(reg);
    return it == regs_.end() ? 0 : it->second;
}

void RffeDevice::reg_write(uint32_t reg, uint32_t value)
{
    regs_[reg] = value;
}

void RffeDevice::reg0_write(uint32_t value)
{
    reg_write(0, value & 0x7f);
}

void RffeDevice::reset()
{
    regs_ = defaults_;
    usid_ = por_usid_;
    gsid_ = 0;
}

////////////////////////////////////////////////////////////////////////////////
// RffeBus

// Every frame ends with a parity bit that makes the number of ones odd
static bool odd_parity(uint32_t frame)
{
    return __builtin_parity(frame);
}

RffeBus::RffeBus(const std::string& name, const RffePins& pins)
    : name_(name)
    , pins_(pins)
    , owned_(false)
    , idle_in_(false)
{
    reset();
}

void RffeBus::attach(uint8_t usid, std::unique_ptr<RffeDevice> dev)
{
    usid &= 0xf;
    if (dev->name().empty())
        dev->set_name(name_ + "@" + std::to_string(usid));
    if (!dev->power_on_usid())
        dev->set_power_on_usid(usid);
    dev->reset();

    idle();
    devs_[usid] = std::move(dev);
}

bool RffeBus::attach(uint8_t usid, const std::string& model, const Params& params)
{
    std::unique_ptr<RffeDevice> dev = Registry<RffeDevice>::create(model, params);
    if (!dev)
        return false;

    char name[64];
    snprintf(name, sizeof(name), "%s@%x:%s", name_.c_str(), usid & 0xf, model.c_str());
    dev->set_name(name);
    attach(usid, std::move(dev));
    return true;
}

void RffeBus::detach(uint8_t usid)
{
    idle();
    devs_.erase(usid & 0xf);
}

RffeDevice* RffeBus::device(uint8_t usid)
{
    auto it = devs_.find(usid & 0xf);
    return it == devs_.end() ? nullptr : it->second.get();
}

void RffeBus::idle()
{
    state_ = ST_IDLE;
    sel_.clear();
    rd_dev_ = nullptr;
    read_ = false;
    bits_ = 0;
    shift_ = 0;
    addr_ = 0;
    left_ = 0;
    ssc_ = false;
    drive_ = false;
    level_ = false;
}

void RffeBus::reset()
{
    idle();
    prev_sclk_ = false;
    prev_sdata_ = false;

    for (auto& d : devs_)
        d.second->reset();

    // A shared pin goes back to its other function
    if (owned_)
        pins_.sdata_in.set(idle_in_);
    owned_ = false;
}

// The sequence ends here for the devices it was meant for; the bus waits for
// the next sequence start.
void RffeBus::fail(RffeError what, const char* text)
{
    VDBG("RFFE", "%s: %s", name_.c_str(), text);
    for (RffeDevice* dev : sel_)
        dev->error(what);

    state_ = ST_IGNORE;
    drive_ = false;
}

// Command frame: SA[3:0], 8 command bits, parity
void RffeBus::command()
{
    uint8_t sa = (shift_ >> 9) & 0xf;
    uint8_t cmd = (shift_ >> 1) & 0xff;
    bool ok = odd_parity(shift_ & 0x1fff);

    sel_.clear();
    rd_dev_ = nullptr;
    for (auto& d : devs_) {
        RffeDevice* dev = d.second.get();
        if (sa && dev->usid() == sa && !rd_dev_)
            rd_dev_ = dev;
        if (!sa || dev->usid() == sa || dev->gsid() == sa)
            sel_.push_back(dev);
    }

    VTRACE("RFFE", "%s: USID %x, command %02x", name_.c_str(), sa, cmd);

    read_ = false;
    bits_ = 0;
    shift_ = 0;

    if (!ok) {
        fail(RFFE_ERR_CMD_PARITY, "parity error in the command frame");
    } else if (sel_.empty()) {
        VDBG("RFFE", "%s: no device with USID %x", name_.c_str(), sa);
        state_ = ST_IGNORE;
    } else if (cmd & 0x80) {
        // Register 0 Write
        for (RffeDevice* dev : sel_) {
            VDBG("RFFE", "%s: reg[00] <= %02x (Register 0 Write)", dev->name().c_str(), cmd & 0x7f);
            dev->reg0_write(cmd & 0x7f);
        }
        state_ = ST_PARK;
    } else if ((cmd & 0xe0) == 0x40) {
        // Register Write
        addr_ = cmd & 0x1f;
        left_ = 1;
        state_ = ST_WR;
    } else if ((cmd & 0xe0) == 0x60) {
        // Register Read
        addr_ = cmd & 0x1f;
        left_ = 1;
        read_ = true;
        state_ = ST_PARK;
    } else if ((cmd & 0xd0) == 0x00) {
        // Extended Register Write / Read: the address frame is next
        left_ = (cmd & 0x0f) + 1;
        read_ = cmd & 0x20;
        state_ = ST_ADDR;
    } else {
        fail(RFFE_ERR_UNSUPPORTED, "command not supported");
    }

    if (read_ && !rd_dev_)
        fail(RFFE_ERR_READ_GROUP, "read with the broadcast or a group id");
}

// Address or data frame from the master: 8 bits, parity
void RffeBus::frame()
{
    uint8_t data = (shift_ >> 1) & 0xff;
    bool ok = odd_parity(shift_ & 0x1ff);

    bits_ = 0;
    shift_ = 0;

    if (state_ == ST_ADDR) {
        if (!ok) {
            fail(RFFE_ERR_ADDR_PARITY, "parity error in the address frame");
            return;
        }
        addr_ = data;
        state_ = read_ ? ST_PARK : ST_WR;
        return;
    }

    if (!ok) {
        fail(RFFE_ERR_DATA_PARITY, "parity error in a data frame");
        return;
    }
    for (RffeDevice* dev : sel_) {
        VDBG("RFFE", "%s: reg[%02x] <= %02x", dev->name().c_str(), addr_, data);
        dev->reg_write(addr_, data);
    }
    addr_ = (addr_ + 1) & 0xff;
    if (--left_ == 0)
        state_ = ST_PARK;
}

// Next data frame for the master: 8 bits, parity
void RffeBus::read_next()
{
    uint32_t value = rd_dev_->reg_read(addr_) & 0xff;

    VDBG("RFFE", "%s: reg[%02x] => %02x", rd_dev_->name().c_str(), addr_, value);
    shift_ = (value << 1) | (odd_parity(value) ? 0 : 1);
    bits_ = 0;
    addr_ = (addr_ + 1) & 0xff;
}

void RffeBus::sample()
{
    if (pins_.active.connected() && !pins_.active.get()) {
        // The pins have their other function: nothing on them is RFFE
        if (state_ != ST_IDLE || ssc_)
            idle();
        prev_sclk_ = false;
        prev_sdata_ = false;
        return;
    }

    bool sclk = pins_.sclk.get();
    // What the slaves get: a released line is low (pull-down)
    bool sdata = pins_.sdata_oe.get() && pins_.sdata_out.get();

    if (!sclk && !prev_sclk_) {
        // Sequence start: SDATA goes high and low again while SCLK stays low
        if (sdata && !prev_sdata_) {
            ssc_ = true;
        } else if (ssc_ && !sdata) {
            VTRACE("RFFE", "%s: sequence start", name_.c_str());
            if (state_ == ST_CMD || state_ == ST_ADDR || state_ == ST_WR)
                fail(RFFE_ERR_CMD_LENGTH, "sequence cut short by a new sequence start");
            idle();
            state_ = ST_CMD;
        }
    } else if (!sclk && prev_sclk_) {
        // falling edge: the slave takes SDATA
        switch (state_) {
        case ST_CMD:
            shift_ = (shift_ << 1) | (sdata ? 1 : 0);
            if (++bits_ == 13)
                command();
            break;
        case ST_ADDR:
        case ST_WR:
            shift_ = (shift_ << 1) | (sdata ? 1 : 0);
            if (++bits_ == 9)
                frame();
            break;
        case ST_PARK:
            // The master has parked the bus; for a read it now belongs to the slave
            if (read_) {
                read_next();
                state_ = ST_RD;
            } else {
                state_ = ST_IDLE;
            }
            break;
        case ST_RD:
            if (bits_ == 9) {
                if (--left_)
                    read_next();
                else
                    state_ = ST_PARK_SLAVE;
            }
            break;
        case ST_PARK_SLAVE:
            drive_ = false;
            state_ = ST_IDLE;
            break;
        default:
            break;
        }
    } else if (sclk && !prev_sclk_) {
        // rising edge: the slave may change SDATA
        ssc_ = false;
        switch (state_) {
        case ST_RD:
            drive_ = true;
            level_ = (shift_ >> (8 - bits_)) & 1;
            bits_++;
            break;
        case ST_PARK_SLAVE:
            level_ = false;
            break;
        default:
            break;
        }
    }

    prev_sclk_ = sclk;
    prev_sdata_ = sdata;
}

void RffeBus::drive()
{
    bool active = !pins_.active.connected() || pins_.active.get();

    if (active != owned_) {
        // A shared pin reads as its other function left it, before and after RFFE
        if (active)
            idle_in_ = pins_.sdata_in.get();
        else
            pins_.sdata_in.set(idle_in_);
        owned_ = active;
    }

    // The master, else the slave, else the pull-down
    if (owned_)
        pins_.sdata_in.set(pins_.sdata_oe.get() ? pins_.sdata_out.get() : drive_ && level_);
}

}
