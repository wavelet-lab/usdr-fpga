// SPDX-License-Identifier: MIT
//
// LP8758 four-output buck converter (PMIC of the SDR boards).
//
// Options:
//   otp=<n>   OTP revision register (default 0xe0: LP8758-E0; 0xe3 for the
//             variant of sSDR PRO)
//   nopg      power good never comes (to test the error path of the host)

#include "i2c_bus.h"
#include "../../core/log.h"

namespace {

enum {
    DEV_REV       = 0x00,
    OTP_REV       = 0x01,
    BUCK0_CTRL1   = 0x02,
    BUCK0_VOUT    = 0x0a,
    BUCK_0_1_STAT = 0x1c,
    BUCK_2_3_STAT = 0x1d,
};

class Lp8758 : public vsim::I2cRegDevice {
public:
    explicit Lp8758(const vsim::Params& p)
        : I2cRegDevice(1, 1)
        , nopg_(p.has("nopg"))
    {
        set_default(DEV_REV, 0x01);
        set_default(OTP_REV, (uint32_t)p.num("otp", 0xe0));
    }

    uint32_t reg_read(uint32_t reg) override
    {
        // BUCKx_STAT / BUCKx_PG_STAT follow the enable bit of BUCKx_CTRL1
        if (reg == BUCK_0_1_STAT)
            return stat(0) | (stat(1) << 4);
        if (reg == BUCK_2_3_STAT)
            return stat(2) | (stat(3) << 4);
        return I2cRegDevice::reg_read(reg);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg == DEV_REV || reg == OTP_REV)
            return;

        if (reg >= BUCK0_VOUT && reg < BUCK0_VOUT + 8 && !(reg & 1))
            VINFO("PMIC", "%s: BUCK%u VOUT = %u mV", name().c_str(), (reg - BUCK0_VOUT) / 2, millivolts(value));
        I2cRegDevice::reg_write(reg, value);
    }

private:
    uint32_t stat(unsigned ch)
    {
        bool en = I2cRegDevice::reg_read(BUCK0_CTRL1 + 2 * ch) & 0x80;
        return (en ? 0x08 : 0) | (en && !nopg_ ? 0x04 : 0);
    }

    static unsigned millivolts(uint32_t code)
    {
        if (code >= 0x9d)
            return 1400 + (code - 0x9d) * 20;
        if (code >= 0x18)
            return 730 + (code - 0x18) * 5;
        return 500 + code * 10;
    }

    bool nopg_;
};

VSIM_REGISTER_I2C_DEVICE("lp8758", Lp8758, "LP8758 4-channel buck converter (otp=<rev>, nopg)")

}
