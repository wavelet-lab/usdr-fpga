// SPDX-License-Identifier: MIT
//
// DAC80501 16-bit DAC (TCXO tuning): 16-bit registers, MSB first.

#include "i2c_bus.h"
#include "../../core/log.h"

namespace {

enum {
    DEVID   = 0x01,
    SYNC    = 0x02,
    CONFIG  = 0x03,
    GAIN    = 0x04,
    TRIGGER = 0x05,
    STATUS  = 0x07,
    DAC     = 0x08,
};

class Dac80501 : public vsim::I2cRegDevice {
public:
    explicit Dac80501(const vsim::Params& p)
        : I2cRegDevice(1, 2)
    {
        set_default(DEVID, (uint32_t)p.num("id", 0x0115));
        set_default(GAIN, 0x0001);
        set_default(DAC, 0x8000);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg == DEVID || reg == STATUS)
            return;
        if (reg == TRIGGER && (value & 0xf) == 0xa) {
            reset();        // soft reset
            return;
        }
        if (reg == DAC)
            VINFO("DAC", "%s: output code %04x", name().c_str(), value);
        I2cRegDevice::reg_write(reg, value);
    }
};

VSIM_REGISTER_I2C_DEVICE("dac80501", Dac80501, "DAC80501 16-bit DAC (id=<devid>)")

}
