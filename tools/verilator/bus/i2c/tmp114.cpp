// SPDX-License-Identifier: MIT
//
// TMP114 temperature sensor: 16-bit registers, MSB first.
//
// Options:
//   temp=<deg C>   reported temperature (default 36.6)

#include "i2c_bus.h"

#include <cmath>

namespace {

enum {
    TEMP_RESULT   = 0x00,
    CONFIGURATION = 0x03,
    TLOW_LIMIT    = 0x04,
    THIGH_LIMIT   = 0x05,
    HYSTERESIS    = 0x06,
    SLEW_LIMIT    = 0x07,
    UNIQUE_ID1    = 0x08,
    DEVICE_ID     = 0x0b,
};

class Tmp114 : public vsim::I2cRegDevice {
public:
    explicit Tmp114(const vsim::Params& p)
        : I2cRegDevice(1, 2)
    {
        // 0.0078125 deg C per LSB
        set_default(TEMP_RESULT, (uint16_t)lrint(p.real("temp", 36.6) * 128.0));
        set_default(CONFIGURATION, 0x0004);
        set_default(TLOW_LIMIT, 0xf380);
        set_default(THIGH_LIMIT, 0x2a80);
        set_default(HYSTERESIS, 0x0a0a);
        set_default(SLEW_LIMIT, 0x0500);
        set_default(UNIQUE_ID1 + 0, 0x5653);
        set_default(UNIQUE_ID1 + 1, 0x494d);
        set_default(UNIQUE_ID1 + 2, 0x0001);
        set_default(DEVICE_ID, 0x1114);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg >= CONFIGURATION && reg <= SLEW_LIMIT)
            I2cRegDevice::reg_write(reg, value);
    }
};

VSIM_REGISTER_I2C_DEVICE("tmp114", Tmp114, "TMP114 temperature sensor (temp=<deg C>)")

}
