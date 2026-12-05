// SPDX-License-Identifier: MIT
//
// LMS7002M transceiver, SPI side: 32-bit frame {W, addr[14:0], data[15:0]}.
//
// A register file with:
//   - channel banking: registers 0x0100 and up exist once per channel and
//     are selected by MAC (0x0020[1:0]: 1 = A, 2 = B, 3 = write both);
//   - chip version (0x002f: VER 7, REV 1, MASK 1);
//   - VCO comparators of the clock generator (0x008c) and of the two
//     synthesizers (0x0123): they follow the capacitor code CSW written to
//     0x008b / 0x0121, so the tuning search of the host finds a lock window;
//   - the sample rates that follow from the clock generator and TSP
//     settings (vsim::ClockSource: output 0 = RX, output 1 = TX samples per
//     second and channel). A board takes the clocks of its sample ports
//     from them.
//
// Options:
//   fref=<Hz>           reference clock (default 26e6)
//   cswlo=<n>,cswhi=<n> CSW lock window of every VCO (default 100 .. 140)
//   nolock              the VCOs never lock

#include "spi_bus.h"
#include "../../core/clock_source.h"
#include "../../core/log.h"

#include <cmath>

namespace {

enum {
    LML_MAC        = 0x0020,
    LML_VER        = 0x002f,
    CGEN_CFG       = 0x0086,
    CGEN_FRAC_L    = 0x0087,
    CGEN_INT       = 0x0088,
    CGEN_DIV       = 0x0089,
    CGEN_CSW       = 0x008b,
    CGEN_CMP       = 0x008c,
    SXX_CSW        = 0x0121,
    SXX_CMP        = 0x0123,
    TXTSP_HBI      = 0x0203,
    RXTSP_HBD      = 0x0403,

    BANKED         = 0x0100,
};

class Lms7002m : public vsim::SpiRegDevice, public vsim::ClockSource {
public:
    explicit Lms7002m(const vsim::Params& p)
        : SpiRegDevice(15, 16)
        , fref_(p.real("fref", 26e6))
        , csw_lo_((unsigned)p.num("cswlo", 100))
        , csw_hi_((unsigned)p.num("cswhi", 140))
        , nolock_(p.has("nolock"))
    {
        set_default(LML_MAC, 0xffff);
        set_default(LML_VER, (7u << 11) | (1u << 6) | 1u);
        set_default(CGEN_CFG, 0x4901);
        set_default(CGEN_FRAC_L, 0x0400);
        set_default(CGEN_INT, 0x0780);
        set_default(CGEN_DIV, 0x0020);
        set_default(CGEN_CSW, 0x1900);
        // Channel registers, both banks: HBD / HBI bypassed until the host sets them
        for (uint32_t bank : { 0u, 0x10000u }) {
            set_default(bank | TXTSP_HBI, 0x7000);
            set_default(bank | RXTSP_HBD, 0x7000);
        }
    }

    uint32_t reg_read(uint32_t reg) override
    {
        uint32_t v = SpiRegDevice::reg_read(key(reg, mac() == 2));

        if (reg == CGEN_CMP) {
            unsigned csw = (SpiRegDevice::reg_read(CGEN_CSW) >> 1) & 0xff;
            return (v & ~0x3000u) | (compare(csw) << 12);
        }
        if (reg == SXX_CMP) {
            unsigned csw = (SpiRegDevice::reg_read(key(SXX_CSW, mac() == 2)) >> 3) & 0xff;
            return (v & ~0x3000u) | (compare(csw) << 12);
        }
        return v;
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg == LML_VER)
            return;

        if (reg >= BANKED) {
            unsigned m = mac();
            if (m & 1)
                SpiRegDevice::reg_write(key(reg, false), value);
            if (m & 2)
                SpiRegDevice::reg_write(key(reg, true), value);
        } else {
            SpiRegDevice::reg_write(reg, value);
        }

        if ((reg >= CGEN_CFG && reg <= CGEN_DIV) || reg == TXTSP_HBI || reg == RXTSP_HBD)
            update_rates();
    }

    void reset() override
    {
        SpiRegDevice::reset();
        rate_[0] = rate_[1] = 0;
    }

    double output_hz(unsigned n) const override
    {
        return n < 2 ? rate_[n] : 0;
    }

private:
    unsigned mac() { return SpiRegDevice::reg_read(LML_MAC) & 3; }

    static uint32_t key(uint32_t reg, bool chan_b)
    {
        return (reg >= BANKED && chan_b) ? (reg | 0x10000u) : reg;
    }

    // {VCO_CMPHO, VCO_CMPLO}: 0 below the window, 2 locked, 3 above
    unsigned compare(unsigned csw) const
    {
        if (nolock_ || csw < csw_lo_)
            return 0;
        return csw > csw_hi_ ? 3 : 2;
    }

    void update_rates()
    {
        uint32_t frac = SpiRegDevice::reg_read(CGEN_FRAC_L) |
                        ((SpiRegDevice::reg_read(CGEN_INT) & 0xf) << 16);
        uint32_t nint = ((SpiRegDevice::reg_read(CGEN_INT) >> 4) & 0x3ff) + 1;
        uint32_t div = SpiRegDevice::reg_read(CGEN_DIV);
        unsigned div_outch = (div >> 3) & 0xff;
        unsigned clkh_ov_clkl = (div >> 11) & 3;
        bool adc_clkl = SpiRegDevice::reg_read(CGEN_CFG) & (1u << 11);     // EN_ADCCLKH_CLKGN

        double cgen = fref_ * (nint + frac / 1048576.0) / (2.0 * (div_outch + 1));
        double clkl = cgen / (1u << clkh_ov_clkl);

        // Converter rates, then the half band decimation / interpolation of the TSPs
        double adc = (adc_clkl ? clkl : cgen) / 4.0;
        double dac = adc_clkl ? cgen : clkl;
        unsigned hbd = (SpiRegDevice::reg_read(RXTSP_HBD) >> 12) & 7;
        unsigned hbi = (SpiRegDevice::reg_read(TXTSP_HBI) >> 12) & 7;

        double rx = (hbd == 7) ? adc : adc / (2u << hbd);
        double tx = (hbi == 7) ? dac : dac / (2u << hbi);

        if (rx != rate_[0] || tx != rate_[1]) {
            rate_[0] = rx;
            rate_[1] = tx;
            VINFO("LMS7", "%s: CGEN %.4f MHz, ADC %.4f MHz, DAC %.4f MHz, sample rate RX %.4f / TX %.4f Msps",
                  name().c_str(), cgen / 1e6, adc / 1e6, dac / 1e6, rx / 1e6, tx / 1e6);
            outputs_changed();
        }
    }

    double   fref_;
    unsigned csw_lo_;
    unsigned csw_hi_;
    bool     nolock_;
    double   rate_[2] = { 0, 0 };
};

VSIM_REGISTER_SPI_DEVICE("lms7002m", Lms7002m, "LMS7002M transceiver (fref=<Hz>, cswlo=, cswhi=, nolock)")

}
