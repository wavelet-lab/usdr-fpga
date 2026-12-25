// SPDX-License-Identifier: MIT
//
// TPS63810 / TPS63811 buck-boost converter.

#include "i2c_bus.h"
#include "../../core/log.h"

namespace {

enum {
    CONTROL = 0x01,
    STATUS  = 0x02,
    DEVID   = 0x03,
    VOUT1   = 0x04,
    VOUT2   = 0x05,
};

class Tps6381x : public vsim::I2cRegDevice {
public:
    explicit Tps6381x(const vsim::Params& p)
        : I2cRegDevice(1, 1)
    {
        set_default(DEVID, (uint32_t)p.num("id", 0x04));
        set_default(VOUT1, 0x3c);
        set_default(VOUT2, 0x42);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg == DEVID || reg == STATUS)
            return;
        if (reg == VOUT1 || reg == VOUT2)
            VINFO("DCDC", "%s: VOUT%u = %u mV", name().c_str(), reg - VOUT1 + 1, 1800 + value * 25);
        I2cRegDevice::reg_write(reg, value);
    }
};

VSIM_REGISTER_I2C_DEVICE("tps6381x", Tps6381x, "TPS63810/TPS63811 buck-boost converter (id=<devid>)")

}
