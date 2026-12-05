// SPDX-License-Identifier: MIT
//
// Generic I2C devices for chips that have no model yet.
//
//   regs     register file: acknowledges everything and reads back what was
//            written. Options: abytes=<1|2> register address bytes (1),
//            dbytes=<1..4> bytes per register (1), lsb (LSB byte first),
//            r<reg>=<value> initial value of a register, e.g. r0x0f=0x33
//   eeprom   AT24 style memory: abytes=<1|2> (1), size=<bytes> (256),
//            fill=<byte> (0xff)

#include "i2c_bus.h"

#include <cctype>
#include <cstdlib>
#include <vector>

namespace {

class RegFile : public vsim::I2cRegDevice {
public:
    explicit RegFile(const vsim::Params& p)
        : I2cRegDevice((unsigned)p.num("abytes", 1), (unsigned)p.num("dbytes", 1), !p.has("lsb"))
    {
        for (const auto& kv : p.all()) {
            if (kv.first.size() > 1 && kv.first[0] == 'r' && isdigit((unsigned char)kv.first[1]))
                set_default((uint32_t)strtoul(kv.first.c_str() + 1, nullptr, 0),
                            (uint32_t)strtoul(kv.second.c_str(), nullptr, 0));
        }
    }
};

class Eeprom : public vsim::I2cDevice {
public:
    explicit Eeprom(const vsim::Params& p)
        : abytes_((unsigned)p.num("abytes", 1))
        , mem_((size_t)p.num("size", 256), (uint8_t)p.num("fill", 0xff))
        , ptr_(0)
        , acnt_(0)
    {
    }

    bool start(bool read) override
    {
        if (!read)
            acnt_ = 0;
        return true;
    }

    bool write(uint8_t data) override
    {
        if (acnt_ < abytes_) {
            ptr_ = (acnt_ == 0) ? data : ((ptr_ << 8) | data);
            acnt_++;
        } else {
            mem_[ptr_ % mem_.size()] = data;
            ptr_++;
        }
        return true;
    }

    uint8_t read() override
    {
        return mem_[ptr_++ % mem_.size()];
    }

private:
    unsigned abytes_;
    std::vector<uint8_t> mem_;
    size_t   ptr_;
    unsigned acnt_;
};

VSIM_REGISTER_I2C_DEVICE("regs", RegFile, "generic register file (abytes=, dbytes=, lsb, r<reg>=<value>)")
VSIM_REGISTER_I2C_DEVICE("eeprom", Eeprom, "AT24 style EEPROM (abytes=, size=, fill=)")

}
