// SPDX-License-Identifier: MIT
//
// LMS7002M style sample interface, at the point where the LML PHY of the
// board hands the samples to the application core: four 12-bit values
// {BQ, BI, AQ, AI} of the two MIMO channels per clock, with a valid strobe.
//
// Lms7RxPort plays one SampleSource per channel into the design, Lms7TxPort
// collects the DAC samples. Lms7Phy stands in for the configuration ports of
// the two PHY halves (ddr_reciver.v for RX, xlnx_lml_phy.v for TX): it keeps
// their enable bits, which gate the sample ports, and answers the status
// reads with a locked, error free link.

#ifndef VSIM_STREAM_LMS7_PORT_H
#define VSIM_STREAM_LMS7_PORT_H

#include "../core/sim.h"
#include "sample_source.h"

#include <functional>

namespace vsim {

struct Lms7RxPins {
    uint64_t*       data;     // 48 bit, design input
    uint8_t*        valid;    // design input
    const uint8_t*  phy_rst;  // level driven by Lms7Phy: PHY is held in reset
};

class Lms7RxPort : public Component {
public:
    explicit Lms7RxPort(const Lms7RxPins& pins);

    // ch: 0 = A, 1 = B
    void set_source(unsigned ch, std::unique_ptr<SampleSource> src) { src_[ch & 1] = std::move(src); }

    uint64_t samples() const { return count_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    Lms7RxPins pins_;
    std::unique_ptr<SampleSource> src_[2];
    Iq       cur_[2];
    bool     valid_;
    uint64_t count_;
};

struct Lms7TxPins {
    const uint64_t* data;     // 48 bit, design output
    const uint8_t*  valid;    // design output
};

class Lms7TxPort : public Component {
public:
    explicit Lms7TxPort(const Lms7TxPins& pins);

    void set_sink(unsigned ch, std::unique_ptr<SampleSink> sink) { sink_[ch & 1] = std::move(sink); }

    uint64_t samples() const { return count_; }

    void sample() override;
    void drive() override {}
    void reset() override;

private:
    Lms7TxPins pins_;
    std::unique_ptr<SampleSink> sink_[2];
    uint64_t count_;
};

struct Lms7PhyPins {
    const uint8_t*  cfg_rst;
    const uint8_t*  wvalid;   // [1:0]: 0 = RX PHY, 1 = TX PHY
    uint8_t*        wready;
    const uint32_t* wdata;
    uint8_t*        rvalid;
    const uint8_t*  rready;
    uint64_t*       rdata;    // {TX PHY, RX PHY}
    uint8_t*        rx_phy_rst;
    uint8_t*        tx_phy_rst;
};

class Lms7Phy : public Component {
public:
    explicit Lms7Phy(const Lms7PhyPins& pins);

    // Value the RX clock measurement register reports (clock cycles per period of the board counter)
    void set_rx_clk_meas(uint32_t v) { clk_meas_ = v; }

    // The MMCM of the TX half is out of reset and power-down: the TX sample
    // clock exists.
    bool tx_clock_on() const { return !tx_mmcm_off_; }

    // Called when tx_clock_on() changes.
    void on_tx_clock(std::function<void()> cb) { tx_cb_ = cb; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    void set_tx_mmcm_off(bool off);

    Lms7PhyPins pins_;

    uint32_t rx_ctrl_deser_;
    uint32_t rx_rb_addr_;
    bool     tx_enable_;
    bool     tx_mmcm_off_;
    uint16_t tx_drp_regs_[128];     // MMCM registers: read back what was written
    uint32_t tx_drp_;
    uint32_t clk_meas_;
    std::function<void()> tx_cb_;
};

}

#endif
