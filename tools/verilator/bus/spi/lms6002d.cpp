// SPDX-License-Identifier: MIT
//
// LMS6002D transceiver, SPI side: 16-bit frame {W, addr[6:0], data[7:0]}.
//
// The model is a register file with the few read-only fields the host
// library relies on:
//   - chip version / revision (register 0x04);
//   - VTUNE comparators of both PLLs (0x1a TX, 0x2a RX): they follow the
//     VCOCAP field of 0x19 / 0x29, so the capacitor search of the host finds
//     a lock window;
//   - DC calibration of the four calibration modules (0x00, 0x30, 0x50,
//     0x60): done at once, result in the middle of the range.
//
// Options:
//   ver=<n>            register 0x04 (default 0x22)
//   caplo=<n>,caphi=<n> VCOCAP lock window (default 20 .. 40)
//   nolock             the PLLs never lock (VTUNE always high)

#include "spi_bus.h"

namespace {

enum {
    TOP_CHIPID  = 0x04,
    TXPLL_BASE  = 0x10,
    RXPLL_BASE  = 0x20,
    PLL_VCOCAP  = 0x09,
    PLL_VTUNE   = 0x0a,
};

class Lms6002d : public vsim::SpiRegDevice {
public:
    explicit Lms6002d(const vsim::Params& p)
        : SpiRegDevice(7, 8)
        , cap_lo_((unsigned)p.num("caplo", 20))
        , cap_hi_((unsigned)p.num("caphi", 40))
        , nolock_(p.has("nolock"))
    {
        set_default(TOP_CHIPID, (uint32_t)p.num("ver", 0x22));
        // Power-on values of the registers the host reads before it writes them
        set_default(0x05, 0x32);
        set_default(0x09, 0x40);
        set_default(0x0b, 0x08);
        for (unsigned base : { TXPLL_BASE, RXPLL_BASE }) {
            set_default(base + 0x00, 0x41);
            set_default(base + 0x05, 0xe0);
            set_default(base + 0x06, 0x8c);
            set_default(base + 0x07, 0xe3);
            set_default(base + 0x08, 0x40);
            set_default(base + 0x09, 0x94);
        }
    }

    uint32_t reg_read(uint32_t reg) override
    {
        if (reg == TXPLL_BASE + PLL_VTUNE || reg == RXPLL_BASE + PLL_VTUNE) {
            unsigned cap = SpiRegDevice::reg_read(reg - PLL_VTUNE + PLL_VCOCAP) & 0x3f;
            unsigned cmp;               // {VTUNE_H, VTUNE_L}
            if (nolock_ || cap < cap_lo_)
                cmp = 2;
            else if (cap > cap_hi_)
                cmp = 1;
            else
                cmp = 0;
            return (cmp << 6) | (SpiRegDevice::reg_read(reg) & 0x3f);
        }

        // DC calibration modules: +0 DC_REGVAL, +1 {DC_LOCK[2:0], DC_CLBR_DONE, DC_UD}
        if (is_dc_module(reg & 0x70)) {
            if ((reg & 0x0f) == 0)
                return 0x10;
            if ((reg & 0x0f) == 1)
                return 0x05 << 2;
        }
        return SpiRegDevice::reg_read(reg);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg == TOP_CHIPID)
            return;
        SpiRegDevice::reg_write(reg, value);
    }

private:
    static bool is_dc_module(unsigned base)
    {
        return base == 0x00 || base == 0x30 || base == 0x50 || base == 0x60;
    }

    unsigned cap_lo_;
    unsigned cap_hi_;
    bool     nolock_;
};

VSIM_REGISTER_SPI_DEVICE("lms6002d", Lms6002d, "LMS6002D transceiver (ver=, caplo=, caphi=, nolock)")

}
