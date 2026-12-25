// SPDX-License-Identifier: MIT

#include "lms7_port.h"
#include "../core/log.h"

namespace vsim {

static int16_t sext12(uint64_t v)
{
    return (int16_t)((v & 0x800) ? (int)(v & 0xfff) - 0x1000 : (int)(v & 0xfff));
}

////////////////////////////////////////////////////////////////////////////////

Lms7RxPort::Lms7RxPort(const Lms7RxPins& pins)
    : pins_(pins)
{
    reset();
}

void Lms7RxPort::reset()
{
    cur_[0] = cur_[1] = Iq{ 0, 0 };
    valid_ = false;
    count_ = 0;
    for (auto& s : src_) {
        if (s)
            s->rewind();
    }
    *pins_.data = 0;
    *pins_.valid = 0;
}

void Lms7RxPort::sample()
{
    valid_ = !*pins_.phy_rst;
    if (!valid_)
        return;

    for (unsigned ch = 0; ch < 2; ch++)
        cur_[ch] = src_[ch] ? src_[ch]->next() : Iq{ 0, 0 };
    count_++;
}

void Lms7RxPort::drive()
{
    *pins_.valid = valid_;
    *pins_.data =
        ((uint64_t)((cur_[1].q >> 4) & 0xfff) << 36) |
        ((uint64_t)((cur_[1].i >> 4) & 0xfff) << 24) |
        ((uint64_t)((cur_[0].q >> 4) & 0xfff) << 12) |
        ((uint64_t)((cur_[0].i >> 4) & 0xfff) << 0);
}

////////////////////////////////////////////////////////////////////////////////

Lms7TxPort::Lms7TxPort(const Lms7TxPins& pins)
    : pins_(pins)
{
    reset();
}

void Lms7TxPort::reset()
{
    count_ = 0;
}

void Lms7TxPort::sample()
{
    if (!*pins_.valid)
        return;

    uint64_t d = *pins_.data;
    count_++;
    for (unsigned ch = 0; ch < 2; ch++) {
        if (sink_[ch]) {
            sink_[ch]->put(Iq{ (int16_t)(sext12(d >> (24 * ch)) * 16),
                               (int16_t)(sext12(d >> (24 * ch + 12)) * 16) });
        }
    }
}

////////////////////////////////////////////////////////////////////////////////
// Register numbers: hw/xsdr/ddr_reciver.v (RX) and hw/xsdr/xlnx_lml_phy.v (TX)

enum {
    RX_BANK_CTRL    = 0,
    RX_BANK_MMCM    = 1,
    RX_BANK_CLKMEAS = 2,
    RX_BANK_LFSRCHK = 3,
    RX_BANK_CAPTURE = 5,

    RX_CTRL_DESER   = 0,

    TX_REG_PORT_CTRL = 0,
    TX_REG_MMCM_DRP  = 1,
    TX_REG_MMCM_CTRL = 2,
};

Lms7Phy::Lms7Phy(const Lms7PhyPins& pins)
    : pins_(pins)
    , clk_meas_(0)
{
    reset();
}

void Lms7Phy::reset()
{
    rx_ctrl_deser_ = 0x07;
    rx_rb_addr_ = 0;
    tx_enable_ = false;
    tx_mmcm_off_ = true;
    tx_drp_ = 0;
    for (uint16_t& r : tx_drp_regs_)
        r = 0;

    *pins_.wready = 3;
    *pins_.rvalid = 3;
    *pins_.rdata = 0;
    *pins_.rx_phy_rst = 1;
    *pins_.tx_phy_rst = 1;
}

void Lms7Phy::sample()
{
    if (*pins_.cfg_rst) {
        rx_ctrl_deser_ = 0x07;
        rx_rb_addr_ = 0;
        tx_enable_ = false;
        set_tx_mmcm_off(true);
        return;
    }

    uint32_t w = *pins_.wdata;

    if (*pins_.wvalid & 1) {
        unsigned bank = (w >> 24) & 0x7f;
        unsigned baddr = (w >> 16) & 0xff;

        if (!(w >> 31)) {
            rx_rb_addr_ = (bank << 8) | baddr;
        } else if (bank == RX_BANK_CTRL && baddr == RX_CTRL_DESER) {
            rx_ctrl_deser_ = w & 0x3f;
            VDBG("LMS7", "RX PHY control %02x", rx_ctrl_deser_);
        }
    }

    if (*pins_.wvalid & 2) {
        unsigned addr = w >> 24;

        if (addr == TX_REG_PORT_CTRL) {
            tx_enable_ = w & 1;
            VDBG("LMS7", "TX PHY %s", tx_enable_ ? "enabled" : "disabled");
        } else if (addr == TX_REG_MMCM_CTRL) {
            // {input select, power down, reset}
            set_tx_mmcm_off((w & 3) != 0);
        } else if (addr == TX_REG_MMCM_DRP) {
            // {DWE, DADDR[6:0], DI[15:0]}
            unsigned daddr = (w >> 16) & 0x7f;
            if (w & (1u << 23))
                tx_drp_regs_[daddr] = (uint16_t)w;
            tx_drp_ = tx_drp_regs_[daddr];
        }
    }
}

void Lms7Phy::set_tx_mmcm_off(bool off)
{
    if (off == tx_mmcm_off_)
        return;

    tx_mmcm_off_ = off;
    VDBG("LMS7", "TX PHY MMCM %s", off ? "stopped" : "running");
    if (tx_cb_)
        tx_cb_();
}

void Lms7Phy::drive()
{
    uint32_t rx;
    switch (rx_rb_addr_ >> 8) {
    case RX_BANK_MMCM:    rx = 0xffffffffu; break;
    case RX_BANK_LFSRCHK: rx = 0; break;            // no errors
    case RX_BANK_CAPTURE: rx = 0; break;
    case RX_BANK_CTRL:    rx = 0; break;
    default:              rx = clk_meas_; break;
    }

    // {MODE_MMCM, 2'b00, psbusy, fbstopped, instopped, drp_busy, mmcm_ready}
    uint32_t tx = (tx_drp_ << 16) | ((tx_mmcm_off_ ? 0x80u : 0x81u) << 8);

    *pins_.rdata = ((uint64_t)tx << 32) | rx;
    *pins_.wready = 3;
    *pins_.rvalid = 3;
    *pins_.rx_phy_rst = rx_ctrl_deser_ & 1;
    *pins_.tx_phy_rst = !tx_enable_;
}

}
