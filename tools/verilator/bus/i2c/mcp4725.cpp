// SPDX-License-Identifier: MIT
//
// MCP4725 12-bit DAC with EEPROM (TCXO tuning on XTRX). No register
// pointer: a write is a command, a read returns status, DAC register and
// EEPROM content.

#include "i2c_bus.h"
#include "../../core/log.h"

namespace {

class Mcp4725 : public vsim::I2cDevice {
public:
    explicit Mcp4725(const vsim::Params&) { reset(); }

    void reset() override
    {
        dac_ = eeprom_ = 0x800;
        pd_ = 0;
        cnt_ = 0;
    }

    bool start(bool read) override
    {
        (void)read;
        cnt_ = 0;
        return true;
    }

    bool write(uint8_t data) override
    {
        if (cnt_ < 3)
            buf_[cnt_] = data;
        cnt_++;

        if (!(buf_[0] & 0xc0)) {
            // Fast mode: {0, 0, PD[1:0], D[11:8]}, {D[7:0]}
            if (cnt_ == 2) {
                pd_ = (buf_[0] >> 4) & 3;
                dac_ = ((unsigned)(buf_[0] & 0xf) << 8) | buf_[1];
                cnt_ = 0;
                VINFO("DAC", "%s: output code %03x", name().c_str(), dac_);
            }
        } else if (cnt_ == 3) {
            // {C2, C1, C0, x, x, PD[1:0], x}, {D[11:4]}, {D[3:0], x}
            pd_ = (buf_[0] >> 1) & 3;
            dac_ = ((unsigned)buf_[1] << 4) | (buf_[2] >> 4);
            if ((buf_[0] >> 5) == 3)
                eeprom_ = dac_;
            cnt_ = 0;
            VINFO("DAC", "%s: output code %03x", name().c_str(), dac_);
        }
        return true;
    }

    uint8_t read() override
    {
        // {RDY, POR, x, x, x, PD[1:0], x}, DAC[11:4], {DAC[3:0], x}, {x, PD, x, x, EE[11:8]}, EE[7:0]
        const uint8_t out[5] = {
            (uint8_t)(0xc0 | (pd_ << 1)), (uint8_t)(dac_ >> 4), (uint8_t)(dac_ << 4),
            (uint8_t)((pd_ << 5) | (eeprom_ >> 8)), (uint8_t)eeprom_,
        };
        uint8_t v = out[cnt_ % 5];
        cnt_++;
        return v;
    }

private:
    unsigned dac_, eeprom_, pd_;
    unsigned cnt_;
    uint8_t  buf_[3] = { 0, 0, 0 };
};

VSIM_REGISTER_I2C_DEVICE("mcp4725", Mcp4725, "MCP4725 12-bit DAC")

}
