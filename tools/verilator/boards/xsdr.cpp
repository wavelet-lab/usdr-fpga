// SPDX-License-Identifier: MIT
//
// xSDR board (LMS7002M, 7-Series PCIe): rtl/vsim_xsdr.v with its chips. The
// LML PHY of the board is not simulated; Lms7Phy and the LMS7 sample ports
// stand in for it.
//
//   I2C 0   LP8758 PMIC (0x60), TMP114 temperature sensor (0x4e),
//           DAC80501 TCXO tuning DAC (0x4b)
//   I2C 1   second bus pins, empty
//   SPI 0   LMS7002M
//   UART 0  GPS receiver
//   USB     ULPI PHY and high / full speed host (USB startup mode only)

#include "board_common.h"
#include "../core/clock_source.h"
#include "../core/log.h"
#include "../stream/lms7_port.h"

#include "Vvsim_xsdr.h"

#include <cstdio>

namespace vsim {

static const uint8_t s_uuid_xsdr[16] = {
    0x12, 0xc7, 0xdc, 0x11, 0xc4, 0x05, 0x46, 0xd9, 0x83, 0x08, 0x9b, 0xc6, 0x8a, 0xcd, 0x2c, 0x6c
};

class XsdrBoard : public Board {
public:
    ~XsdrBoard() override
    {
        if (top_)
            top_->final();
    }

    const char* name() const override { return "xsdr"; }
    const uint8_t* uuid() const override { return s_uuid_xsdr; }

    std::string stream_status() const override
    {
        char buf[96];
        snprintf(buf, sizeof(buf), "rx samples in %llu, tx samples out %llu",
                 (unsigned long long)rx_->samples(), (unsigned long long)tx_->samples());
        return buf;
    }

protected:
    void set_reset(bool on) override { top_->reset = on; }

    bool build(const BoardOptions& opt, std::string* error) override
    {
        top_.reset(new Vvsim_xsdr());
        Vvsim_xsdr* t = top_.get();

        kernel_.reset(new Kernel([t]() { t->eval(); }));
        if (!wave_.open(t, kernel_.get(), opt, error))
            return false;

        // The sample clocks come from the LMS7002M (MCLK through the LML PHY),
        // one clock per sample of a channel. They follow the transceiver
        // model unless a fixed frequency is given on the command line.
        master_ = kernel_->add_clock("master", &t->clk_master, 125e6);
        rx_clk_ = kernel_->add_clock("rx", &t->rx_clk, opt.rx_clk_hz > 0 ? opt.rx_clk_hz : 10e6);
        tx_clk_ = kernel_->add_clock("tx", &t->tx_clk, opt.tx_clk_hz > 0 ? opt.tx_clk_hz : 10e6);
        kernel_->add_clock("dsp", &t->clk_dsp, 5e6);
        fixed_rx_ = opt.rx_clk_hz > 0;
        fixed_tx_ = opt.tx_clk_hz > 0;

        // USB: the PHY supplies 60 MHz. In PCIe mode the PHY stays in reset.
        Clock* phy_clk = kernel_->add_clock("usb_phy", &t->usb_phy_clk, 60e6);
        phy_clk->set_running(opt.usb);
        t->usb_mode = opt.usb;
        t->usb_phy_dir = 1;

        UlpiPins ul;
        ul.link_do = &t->usb_phy_do;
        ul.link_doe = &t->usb_phy_doe;
        ul.stp = &t->usb_phy_stp;
        ul.dir = &t->usb_phy_dir;
        ul.nxt = &t->usb_phy_nxt;
        ul.di = &t->usb_phy_di;
        ulpi_.reset(new UlpiPhy(ul));
        usb_.reset(new UsbHost(ulpi_.get()));
        phy_clk->attach(ulpi_.get());
        phy_clk->attach(usb_.get());

        t->reset = 1;
        t->usr_access2 = usr_access_timestamp();
        t->user_gpio_in = 0x3ffff;      // pull-ups
        t->uart_rxd = 1;
        t->flash_din = 0xf;
        t->sda_in = 3;
        t->scl_in = 3;

        pcie_.reset(new Pcie7Bridge(bind_pcie7(t), mem_, log_));
        if (!opt.usb) {
            master_->attach(pcie_.get());
        } else {
            // No PCIe link in USB mode: what the application sends that way goes nowhere
            t->pcie_tx_tready = 1;
        }

        // I2C: two pin pairs of one controller
        for (unsigned n = 0; n < 2; n++) {
            I2cPins ip;
            ip.scl_oe = PinRef(&t->scl_out_oe, n);
            ip.sda_oe = PinRef(&t->sda_out_oe, n);
            ip.scl_in = PinRef(&t->scl_in, n);
            ip.sda_in = PinRef(&t->sda_in, n);
            I2cBus* bus = new I2cBus(n ? "i2c1" : "i2c0", ip);
            comps_.emplace_back(bus);
            master_->attach(bus);
            add_i2c(bus, n ? "second bus pins" : "on-board chips");
        }
        populate_i2c(0, 0x60, "lp8758");
        populate_i2c(0, 0x4e, "tmp114");
        populate_i2c(0, 0x4b, "dac80501");

        // SPI 0: LMS7002M
        SpiPins sp;
        sp.sclk = PinRef(&t->spi_sclk);
        sp.sen = PinRef(&t->spi_sen);
        sp.mosi = PinRef(&t->spi_mosi);
        sp.miso = PinRef(&t->spi_miso);
        spi0_ = new SpiBus("spi0", sp);
        comps_.emplace_back(spi0_);
        master_->attach(spi0_);
        add_spi(spi0_, "RF transceiver");
        populate_spi(0, "lms7002m");

        // UART: GPS receiver
        UartPins up;
        up.txd = PinRef(&t->uart_txd);
        up.rxd = PinRef(&t->uart_rxd);
        UartBus* uart0 = new UartBus("uart0", up, 125e6, 9600);
        uart0->set_time_source(kernel_.get());
        comps_.emplace_back(uart0);
        master_->attach(uart0);
        add_uart(uart0, "9600 baud, GPS receiver");
        populate_uart(0, "nmea");

        // LML PHY configuration ports
        Lms7PhyPins cp;
        cp.cfg_rst = &t->phy_cfg_rst;
        cp.wvalid = &t->phy_cfg_wvalid;
        cp.wready = &t->phy_cfg_wready;
        cp.wdata = &t->phy_cfg_wdata;
        cp.rvalid = &t->phy_cfg_rvalid;
        cp.rready = &t->phy_cfg_rready;
        cp.rdata = &t->phy_cfg_rdata;
        cp.rx_phy_rst = &t->rx_phy_rst;
        cp.tx_phy_rst = &t->tx_phy_rst;
        phy_ = new Lms7Phy(cp);
        comps_.emplace_back(phy_);
        master_->attach(phy_);

        // Sample ports
        Lms7RxPins rp;
        rp.data = &t->rxd;
        rp.valid = &t->rxd_valid;
        rp.phy_rst = &t->rx_phy_rst;
        rx_ = new Lms7RxPort(rp);
        comps_.emplace_back(rx_);
        rx_clk_->attach(rx_);

        for (unsigned ch = 0; ch < 2; ch++) {
            std::unique_ptr<SampleSource> src = SampleSource::create(opt.rx_spec[ch], ch, error);
            if (!src)
                return false;
            rx_->set_source(ch, std::move(src));
        }

        Lms7TxPins tp;
        tp.data = &t->txd;
        tp.valid = &t->txd_valid;
        tx_ = new Lms7TxPort(tp);
        comps_.emplace_back(tx_);
        tx_clk_->attach(tx_);

        if (!opt.tx_dump.empty()) {
            std::unique_ptr<FileSink> sink(new FileSink());
            if (!sink->open(opt.tx_dump)) {
                *error = "unable to create " + opt.tx_dump;
                return false;
            }
            tx_->set_sink(0, std::move(sink));
        }
        return true;
    }

    // Called after the command line has changed the bus population
    void connect_clocks() override
    {
        ClockSource* gen = dynamic_cast<ClockSource*>(spi0_->device());
        if (!gen) {
            VWARN("BOARD", "no clock source model on SPI 0: the sample port clocks stay at %.3f / %.3f MHz",
                  rx_clk_->freq_hz() / 1e6, tx_clk_->freq_hz() / 1e6);
            return;
        }

        gen->on_change([this, gen]() { follow(gen); });
        phy_->on_tx_clock([this, gen]() { follow(gen); });
        follow(gen);
    }

    void follow(ClockSource* gen)
    {
        if (!fixed_rx_)
            set_clock(rx_clk_, gen->output_hz(0), "RX");

        // The TX sample clock comes out of the MMCM of the TX PHY half: no
        // clock while the host keeps that MMCM in reset
        if (!fixed_tx_)
            set_clock(tx_clk_, phy_->tx_clock_on() ? gen->output_hz(1) : 0, "TX");
    }

    static void set_clock(Clock* clk, double hz, const char* name)
    {
        bool run = hz > 0;
        if (run == clk->running() && (!run || hz == clk->freq_hz()))
            return;

        // A new frequency is worth a line; gating the same clock is not
        VLOG(run && hz != clk->freq_hz() ? LOG_INFO : LOG_DEBUG, "BOARD", "%s sample clock: %.4f MHz", name, hz / 1e6);
        clk->set_running(run);
        if (run)
            clk->set_freq(hz);
    }

private:
    std::unique_ptr<Vvsim_xsdr> top_;
    WaveDump<Vvsim_xsdr> wave_;
    Lms7RxPort* rx_ = nullptr;
    Lms7TxPort* tx_ = nullptr;
    SpiBus*     spi0_ = nullptr;
    Lms7Phy*    phy_ = nullptr;
    Clock*      rx_clk_ = nullptr;
    Clock*      tx_clk_ = nullptr;
    bool        fixed_rx_ = false;
    bool        fixed_tx_ = false;
};

Board* create_board()
{
    return new XsdrBoard();
}

}
