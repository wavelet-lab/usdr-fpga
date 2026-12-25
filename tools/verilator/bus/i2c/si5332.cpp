// SPDX-License-Identifier: MIT
//
// Si5332 clock generator.
//
// A register file that also works out the output frequencies from the
// frequency plan the host writes (PLL feedback divider IDPA, prescaler,
// high speed dividers HSDIVn, output multiplexers and output dividers). The
// board takes the clocks of its sample ports from them (vsim::ClockSource),
// so they run at the rate the host library has set.
//
// Options:
//   fin=<Hz>   reference clock at the XA/XB or CLKIN pins (default 26e6)
//
// Not modelled: the fractional output dividers ID0 / ID1, spread spectrum,
// and the B set of the divider registers (the A set is always used).

#include "i2c_bus.h"
#include "../../core/clock_source.h"
#include "../../core/log.h"

namespace {

enum {
    VDD_OK        = 0x05,
    USYS_CTRL     = 0x06,
    USYS_STAT     = 0x07,
    DEVICE_PN     = 0x0d,
    DEVICE_REV    = 0x0e,
    DEVICE_GRADE  = 0x0f,
    IMUX_SEL      = 0x24,
    OMUX0_SEL10   = 0x25,
    HSDIV0A_DIV   = 0x2b,
    IDPA_INTG     = 0x67,
    IDPA_RES      = 0x69,
    IDPA_DEN      = 0x6b,
    PDIV_DIV      = 0x75,
    OUT3210_OE    = 0xb6,
    OUT54_OE      = 0xb7,
    BLOCK_DIS_PLL = 0xb9,
    BLOCK_DIS_HSDIV = 0xba,
    BLOCK_DIS_OMUX  = 0xbb,
    BLOCK_DIS_OUT30 = 0xbc,
    BLOCK_DIS_OUT54 = 0xbd,

    USYS_READY    = 0x01,
    USYS_ACTIVE   = 0x02,

    OUTPUTS       = 6,
};

// Per output: divider register, bit in the output enable and block disable registers
static const struct {
    uint8_t div_reg;
    uint8_t oe_reg, oe_bit;
    uint8_t dis_reg, dis_bit;
} s_out[OUTPUTS] = {
    { 0x7b, OUT3210_OE, 0, BLOCK_DIS_OUT30, 0 },
    { 0x80, OUT3210_OE, 1, BLOCK_DIS_OUT30, 1 },
    { 0x8a, OUT3210_OE, 3, BLOCK_DIS_OUT30, 3 },
    { 0x99, OUT3210_OE, 6, BLOCK_DIS_OUT30, 6 },
    { 0xa8, OUT54_OE,   1, BLOCK_DIS_OUT54, 1 },
    { 0xad, OUT54_OE,   2, BLOCK_DIS_OUT54, 2 },
};

class Si5332 : public vsim::I2cRegDevice, public vsim::ClockSource {
public:
    explicit Si5332(const vsim::Params& p)
        : I2cRegDevice(1, 1)
        , fin_(p.real("fin", 26e6))
    {
        set_default(VDD_OK, 0xff);
        set_default(USYS_CTRL, USYS_ACTIVE);
        set_default(DEVICE_PN, 0x32);
        set_default(DEVICE_REV, 0x03);
        set_default(DEVICE_GRADE, 0x01);
        set_default(IMUX_SEL, 1);
        set_default(PDIV_DIV, 1);

        // Blank part: every output follows the reference clock
        for (unsigned n = 0; n < OUTPUTS; n++) {
            set_default(OMUX0_SEL10 + n, 0x70);
            set_default(s_out[n].div_reg, 1);
        }
        set_default(OUT3210_OE, 0xff);
        set_default(OUT54_OE, 0xff);
    }

    uint32_t reg_read(uint32_t reg) override
    {
        // The state the host asked for is reached at once
        if (reg == USYS_STAT)
            return I2cRegDevice::reg_read(USYS_CTRL);
        return I2cRegDevice::reg_read(reg);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg == VDD_OK || reg == USYS_STAT || (reg >= DEVICE_PN && reg <= DEVICE_GRADE))
            return;

        I2cRegDevice::reg_write(reg, value);

        // A new plan takes effect when the device goes to ACTIVE; output
        // enables act at once
        if ((reg == USYS_CTRL && value == USYS_ACTIVE) || reg == OUT3210_OE || reg == OUT54_OE)
            apply();
    }

    void reset() override
    {
        I2cRegDevice::reset();
        apply();
    }

    double output_hz(unsigned n) const override
    {
        return n < OUTPUTS ? out_hz_[n] : 0;
    }

private:
    uint32_t r(uint32_t reg) { return I2cRegDevice::reg_read(reg); }

    // 15/16-bit fields of the PLL feedback divider. The byte order is taken
    // as the one that puts the VCO into its valid range (2.375 .. 2.625 GHz).
    double vco_hz(bool swap)
    {
        auto f16 = [this, swap](uint32_t reg) {
            uint32_t a = r(reg), b = r(reg + 1);
            return swap ? ((a << 8) | b) : ((b << 8) | a);
        };
        unsigned pdiv = r(PDIV_DIV) ? r(PDIV_DIV) : 1;
        unsigned den = f16(IDPA_DEN);
        double mult = f16(IDPA_INTG) + (den ? (double)f16(IDPA_RES) / den : 0.0);

        return fin_ / pdiv * mult / 128.0;
    }

    void apply()
    {
        double vco = vco_hz(false);
        if (vco < 2.3e9 || vco > 2.7e9) {
            double alt = vco_hz(true);
            if (alt >= 2.3e9 && alt <= 2.7e9)
                vco = alt;
        }
        bool pll_on = !(r(BLOCK_DIS_PLL) & 0x20) && vco >= 2.3e9 && vco <= 2.7e9;
        unsigned pdiv = r(PDIV_DIV) ? r(PDIV_DIV) : 1;
        bool changed = false;

        for (unsigned n = 0; n < OUTPUTS; n++) {
            unsigned omux = r(OMUX0_SEL10 + n);
            unsigned sel0 = omux & 3;
            unsigned sel1 = (omux >> 4) & 7;
            unsigned odiv = r(s_out[n].div_reg) & 0x3f;
            double f = 0;

            if (sel1 <= 4) {
                unsigned hsdiv = r(HSDIV0A_DIV + 2 * sel1);
                if (pll_on && hsdiv && !(r(BLOCK_DIS_HSDIV) & (1u << sel1)))
                    f = vco / hsdiv;
            } else if (sel1 == 7) {
                // PLL reference, before or after the prescaler
                f = (sel0 == 1) ? fin_ / pdiv : fin_;
            }

            if (!odiv || !(r(s_out[n].oe_reg) & (1u << s_out[n].oe_bit)) ||
                (r(s_out[n].dis_reg) & (1u << s_out[n].dis_bit)) || (r(BLOCK_DIS_OMUX) & (1u << n)))
                f = 0;
            else
                f /= odiv;

            if (f != out_hz_[n]) {
                out_hz_[n] = f;
                changed = true;
            }
        }

        if (changed) {
            VINFO("CLKGEN", "%s: VCO %.3f MHz, OUT0..5 = %.4f %.4f %.4f %.4f %.4f %.4f MHz", name().c_str(),
                  pll_on ? vco / 1e6 : 0.0, out_hz_[0] / 1e6, out_hz_[1] / 1e6, out_hz_[2] / 1e6,
                  out_hz_[3] / 1e6, out_hz_[4] / 1e6, out_hz_[5] / 1e6);
            outputs_changed();
        }
    }

    double fin_;
    double out_hz_[OUTPUTS] = { 0, 0, 0, 0, 0, 0 };
};

VSIM_REGISTER_I2C_DEVICE("si5332", Si5332, "Si5332 clock generator, drives the sample port clocks (fin=<Hz>)")

}
