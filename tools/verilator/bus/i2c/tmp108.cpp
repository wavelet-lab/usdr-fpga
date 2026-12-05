// SPDX-License-Identifier: MIT
//
// TMP108 temperature sensor: 16-bit registers, MSB first, 12-bit result.
//
// Options:
//   temp=<deg C>   reported temperature (default 36.6)

#include "i2c_bus.h"

#include <cmath>

namespace {

class Tmp108 : public vsim::I2cRegDevice {
public:
    explicit Tmp108(const vsim::Params& p)
        : I2cRegDevice(1, 2)
    {
        // 0.0625 deg C per LSB, left justified
        set_default(0x00, (uint16_t)(lrint(p.real("temp", 36.6) * 16.0) << 4));
        set_default(0x01, 0x2210);
        set_default(0x02, 0x4b00);
        set_default(0x03, 0x5000);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg >= 1 && reg <= 3)
            I2cRegDevice::reg_write(reg, value);
    }
};

VSIM_REGISTER_I2C_DEVICE("tmp108", Tmp108, "TMP108 temperature sensor (temp=<deg C>)")

}
