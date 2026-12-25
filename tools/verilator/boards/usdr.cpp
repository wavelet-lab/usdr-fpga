// SPDX-License-Identifier: MIT
//
// uSDR board (LMS6002D, 7-Series PCIe): rtl/vsim_usdr.v with its chips.
//
//   I2C 0   LP8758 PMIC (0x60), Si5332 clock generator (0x6a),
//           TPS63811 buck-boost (0x75), TMP114 temperature sensor (0x4e)
//   I2C 1   M.2 front-end connector (user GPIO 16/17), empty
//   SPI 0   LMS6002D
//   UART 0  alternate function of user GPIO 3 (TXD) / 4 (RXD), nothing attached
//   RFFE 0  SKY13638 antenna switch (USID 0xa); SDATA0 on user GPIO 12
//   RFFE 1  SDATA1 on user GPIO 1, empty
//   RFFE 2  SDATA2 on user GPIO 10, empty
//   RFFE 3  SDATA3 on its own pin, empty
//           (SCLK of all four: user GPIO 11; alternate functions the host selects)
//   USB     ULPI PHY and high / full speed host (USB startup mode only)

#include "board_common.h"
#include "../core/clock_source.h"
#include "../core/log.h"
#include "../stream/lms6_port.h"

#include "Vvsim_usdr.h"

#include <cstdio>

namespace vsim {

static const uint8_t s_uuid_usdr[16] = {
    0x1f, 0x09, 0xe2, 0x53, 0xc8, 0xad, 0x42, 0xa1, 0x81, 0xab, 0x96, 0x0f, 0x73, 0xeb, 0x3c, 0x62
};

class UsdrBoard : public Board {
public:
    UsdrBoard() : rx_(nullptr), tx_(nullptr) {}

    ~UsdrBoard() override
    {
        if (top_)
            top_->final();
    }

    const char* name() const override { return "usdr"; }
    const uint8_t* uuid() const override { return s_uuid_usdr; }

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
        top_.reset(new Vvsim_usdr());
        Vvsim_usdr* t = top_.get();

        kernel_.reset(new Kernel([t]() { t->eval(); }));

        if (!wave_.open(t, kernel_.get(), opt, error))
            return false;

        // The LMS6002D sample clocks come from the Si5332 (OUT1: RX, OUT2: TX,
        // both twice the sample rate). They follow the clock generator model
        // unless a fixed frequency is given on the command line.
        master_ = kernel_->add_clock("master", &t->clk_master, 125e6);
        rx_clk_ = kernel_->add_clock("rx", &t->rx_clk, opt.rx_clk_hz > 0 ? opt.rx_clk_hz : 26e6);
        tx_clk_ = kernel_->add_clock("tx", &t->tx_clk, opt.tx_clk_hz > 0 ? opt.tx_clk_hz : 26e6);
        Clock* rx_clk = rx_clk_;
        Clock* tx_clk = tx_clk_;
        // Nothing but reset synchronizers runs on the DSP clock in this configuration
        kernel_->add_clock("dsp", &t->clk_dsp, 5e6);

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

        // PCIe
        pcie_.reset(new Pcie7Bridge(bind_pcie7(t), mem_, log_));
        if (!opt.usb) {
            master_->attach(pcie_.get());
        } else {
            // No PCIe link in USB mode: what the application sends that way goes nowhere
            t->pcie_tx_tready = 1;
        }

        // I2C 0: on-board chips
        I2cPins i0;
        i0.scl_oe = PinRef(&t->scl_out_oe);
        i0.sda_oe = PinRef(&t->sda_out_oe);
        i0.scl_in = PinRef(&t->scl_in);
        i0.sda_in = PinRef(&t->sda_in);
        I2cBus* i2c0 = new I2cBus("i2c0", i0);
        comps_.emplace_back(i2c0);
        master_->attach(i2c0);
        add_i2c(i2c0, "on-board chips");

        // I2C 1: front-end connector, on the user GPIO 16 (SDA) / 17 (SCL)
        I2cPins i1;
        i1.sda_oe = PinRef::of(&t->user_gpio_oe, 16);
        i1.scl_oe = PinRef::of(&t->user_gpio_oe, 17);
        i1.sda_in = PinRef::of(&t->user_gpio_in, 16);
        i1.scl_in = PinRef::of(&t->user_gpio_in, 17);
        I2cBus* i2c1 = new I2cBus("i2c1", i1);
        comps_.emplace_back(i2c1);
        master_->attach(i2c1);
        add_i2c(i2c1, "front-end connector (user GPIO 16/17)");

        populate_i2c(0, 0x60, "lp8758");
        populate_i2c(0, 0x6a, "si5332");
        populate_i2c(0, 0x75, "tps6381x");
        populate_i2c(0, 0x4e, "tmp114");

        // SPI 0: LMS6002D
        SpiPins sp;
        sp.sclk = PinRef(&t->spi_sclk);
        sp.sen = PinRef(&t->spi_sen);
        sp.mosi = PinRef(&t->spi_mosi);
        sp.miso = PinRef(&t->spi_miso);
        SpiBus* spi0 = new SpiBus("spi0", sp);
        comps_.emplace_back(spi0);
        master_->attach(spi0);
        add_spi(spi0, "RF transceiver");
        populate_spi(0, "lms6002d");

        // UART
        // UART: an alternate function of the user GPIO (the dedicated pins are not bonded out)
        UartPins up;
        up.txd = PinRef::of(&t->user_gpio_out, 3);
        up.txd_oe = PinRef::of(&t->user_gpio_oe, 3);
        up.rxd = PinRef::of(&t->user_gpio_in, 4);
        UartBus* uart0 = new UartBus("uart0", up, 125e6, 9600);
        uart0->set_time_source(kernel_.get());
        comps_.emplace_back(uart0);
        master_->attach(uart0);
        add_uart(uart0, "9600 baud, user GPIO 3 (TXD) / 4 (RXD)");

        // RFFE: four buses on one SCLK. SCLK and SDATA 0..2 are alternate
        // functions of the user GPIO; the bus models leave the pins alone
        // until the host has selected them (rffe_mode_active).
        static const struct {
            int         gpio;       // -1: pin of its own
            const char* note;
        } rffe_sdata[4] = {
            { 12, "user GPIO 12 (SDATA0) / 11 (SCLK)" },
            { 1,  "user GPIO 1 (SDATA1) / 11 (SCLK)" },
            { 10, "user GPIO 10 (SDATA2) / 11 (SCLK)" },
            { -1, "SDATA3 pin / user GPIO 11 (SCLK)" },
        };
        for (unsigned n = 0; n < 4; n++) {
            RffePins rf;
            rf.sclk = PinRef::of(&t->user_gpio_out, 11);
            rf.active = PinRef(&t->rffe_mode_active);
            if (rffe_sdata[n].gpio >= 0) {
                rf.sdata_out = PinRef::of(&t->user_gpio_out, rffe_sdata[n].gpio);
                rf.sdata_oe = PinRef::of(&t->user_gpio_oe, rffe_sdata[n].gpio);
                rf.sdata_in = PinRef::of(&t->user_gpio_in, rffe_sdata[n].gpio);
            } else {
                rf.sdata_out = PinRef(&t->rffe_sdata3_out);
                rf.sdata_oe = PinRef(&t->rffe_sdata3_oe);
                rf.sdata_in = PinRef(&t->rffe_sdata3_in);
            }
            RffeBus* rffe = new RffeBus("rffe" + std::to_string(n), rf);
            comps_.emplace_back(rffe);
            master_->attach(rffe);
            add_rffe(rffe, rffe_sdata[n].note);
        }
        populate_rffe(0, 0xa, "sky13638");

        // LMS6002D sample ports
        Lms6RxPins rp;
        rp.data = &t->rxd;
        rp.iqsel = &t->rxiqsel;
        // usdr_rx_chain_ex takes I while IQSEL is low (NEG_POLARITY), usdr_tx_chain_ex sends I with IQSEL high
        rx_ = new Lms6RxPort(rp, false);
        comps_.emplace_back(rx_);
        rx_clk->attach(rx_);

        std::unique_ptr<SampleSource> src = SampleSource::create(opt.rx_spec[0], 0, error);
        if (!src)
            return false;
        rx_->set_source(std::move(src));

        Lms6TxPins tp;
        tp.data = &t->txd;
        tp.iqsel = &t->txiqsel;
        tp.enable = &t->tx_enable;
        tx_ = new Lms6TxPort(tp, true);
        comps_.emplace_back(tx_);
        tx_clk->attach(tx_);

        if (!opt.tx_dump.empty()) {
            std::unique_ptr<FileSink> sink(new FileSink());
            if (!sink->open(opt.tx_dump)) {
                *error = "unable to create " + opt.tx_dump;
                return false;
            }
            tx_->set_sink(std::move(sink));
        }

        fixed_rx_ = opt.rx_clk_hz > 0;
        fixed_tx_ = opt.tx_clk_hz > 0;
        i2c0_ = i2c0;
        return true;
    }

    // Called after the command line has changed the bus population
    void connect_clocks() override
    {
        ClockSource* gen = dynamic_cast<ClockSource*>(i2c0_->device(0x6a));
        if (!gen) {
            VWARN("BOARD", "no clock generator model at I2C 0x6a: the sample port clocks stay at %.3f / %.3f MHz",
                  rx_clk_->freq_hz() / 1e6, tx_clk_->freq_hz() / 1e6);
            return;
        }

        gen->on_change([this, gen]() { follow(gen); });
        follow(gen);
    }

    void follow(ClockSource* gen)
    {
        if (!fixed_rx_)
            set_clock(rx_clk_, gen->output_hz(1), "RX");
        if (!fixed_tx_)
            set_clock(tx_clk_, gen->output_hz(2), "TX");
    }

    static void set_clock(Clock* clk, double hz, const char* name)
    {
        bool run = hz > 0;
        if (run == clk->running() && (!run || hz == clk->freq_hz()))
            return;

        // A new frequency is worth a line; gating the same clock is not
        VLOG(run && hz != clk->freq_hz() ? LOG_INFO : LOG_DEBUG, "BOARD", "%s sample clock: %.4f MHz (%.4f Msps)", name, hz / 1e6, hz / 2e6);
        clk->set_running(run);
        if (run)
            clk->set_freq(hz);
    }

private:
    std::unique_ptr<Vvsim_usdr> top_;
    WaveDump<Vvsim_usdr> wave_;
    Lms6RxPort* rx_;
    Lms6TxPort* tx_;
    I2cBus*     i2c0_ = nullptr;
    Clock*      rx_clk_ = nullptr;
    Clock*      tx_clk_ = nullptr;
    bool        fixed_rx_ = false;
    bool        fixed_tx_ = false;
};

Board* create_board()
{
    return new UsdrBoard();
}

}
