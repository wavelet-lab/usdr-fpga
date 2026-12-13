// SPDX-License-Identifier: MIT
//
// A simulated board: the Verilated application core of one SDR board plus
// the models around it (PCIe bridge, bus engines with their devices, sample
// ports). One executable is built per board; the board source file defines
// vsim::create_board().
//
// Adding a board: derive from Board, create the Verilated model in build(),
// bind its pins to a Pcie7Bridge (and, for a board with USB, to a UlpiPhy
// with its UsbHost) and to the bus engines, attach the default
// devices and register the buses with add_i2c() / add_spi() / add_uart() /
// add_rffe() so that they can be repopulated from the command line.

#ifndef VSIM_SERVER_BOARD_H
#define VSIM_SERVER_BOARD_H

#include "../bus/i2c/i2c_bus.h"
#include "../bus/rffe/rffe_bus.h"
#include "../bus/spi/spi_bus.h"
#include "../bus/uart/uart_bus.h"
#include "../core/sim.h"
#include "../pcie/pcie7_bridge.h"
#include "../usb/usb_host.h"

#include <memory>
#include <string>
#include <vector>

namespace vsim {

struct BoardOptions {
    std::string rx_spec[2];     // sample source of RX channel A / B
    std::string tx_dump;        // file for the TX samples of channel A (empty: none)
    double      rx_clk_hz;      // RX port clock; 0: board default
    double      tx_clk_hz;      // TX port clock; 0: board default
    std::string wave;           // waveform (FST) file; needs a build with -DVSIM_TRACE=ON
    double      wave_from_ms;   // dump window in simulation time
    double      wave_len_ms;    // 0: until the end
    Pcie7Config pcie;

    bool        usb;            // the board starts in USB mode (no PCIe link)
    std::string usb_dump;       // file for the USB transaction log (empty: none)
    bool usb_dump_append = false; // continue the log of a previous board (re-attach)
    bool usb_full_speed = false;  // the host port has no USB 2.0 capability: full speed only
    UsbInject usb_inject;         // faults the host puts on the bus (default: none)

    // Bus population changes: "BUS:ADDR=model[,options]" (I2C),
    // "BUS=model[,options]" (SPI, UART), "BUS:USID=model[,options]" (RFFE).
    // Model "none" removes a device.
    std::vector<std::string> i2c;
    std::vector<std::string> spi;
    std::vector<std::string> uart;
    std::vector<std::string> rffe;

    BoardOptions() : rx_clk_hz(0), tx_clk_hz(0), wave_from_ms(0), wave_len_ms(0), usb(false) {}
};

class Board {
public:
    virtual ~Board();

    virtual const char* name() const = 0;

    // Device identifier the host library selects its driver with.
    virtual const uint8_t* uuid() const = 0;

    // Builds the board. False: `error` says why.
    bool init(const BoardOptions& opt, HostMemory* mem, TlpLog* log, std::string* error);

    // Reset pulse on the PCIe user reset, models back to power-on state.
    void power_on_reset();

    Kernel&      kernel() { return *kernel_; }
    Clock*       master_clock() { return master_; }
    Pcie7Bridge& pcie() { return *pcie_; }

    // The USB host the board is plugged into; nullptr: the board has no USB.
    UsbHost*     usb() { return usb_.get(); }
    UlpiPhy*     usb_phy() { return ulpi_.get(); }

    // One line with the sample counters of the data ports.
    virtual std::string stream_status() const { return ""; }

    // Buses and their default devices, for --help.
    std::string describe_buses() const;

protected:
    Board();

    virtual bool build(const BoardOptions& opt, std::string* error) = 0;

    // Called once all devices are in place: connect clocks to clock generator models.
    virtual void connect_clocks() {}

    // Level of the reset input of the design.
    virtual void set_reset(bool on) = 0;

    void add_i2c(I2cBus* bus, const std::string& note);
    void add_spi(SpiBus* bus, const std::string& note);
    void add_uart(UartBus* bus, const std::string& note);
    void add_rffe(RffeBus* bus, const std::string& note);

    // Default population; noted for describe_buses().
    bool populate_i2c(unsigned bus, uint8_t addr, const std::string& model, const std::string& params = "");
    bool populate_spi(unsigned bus, const std::string& model, const std::string& params = "");
    bool populate_uart(unsigned bus, const std::string& model, const std::string& params = "");
    bool populate_rffe(unsigned bus, uint8_t usid, const std::string& model, const std::string& params = "");

    std::unique_ptr<Kernel>      kernel_;
    Clock*                       master_;
    std::unique_ptr<Pcie7Bridge> pcie_;
    std::unique_ptr<UlpiPhy>     ulpi_;
    std::unique_ptr<UsbHost>     usb_;
    HostMemory*                  mem_;
    TlpLog*                      log_;

    // Models owned by the board
    std::vector<std::unique_ptr<Component>> comps_;

private:
    bool apply_overrides(const BoardOptions& opt, std::string* error);

    struct BusNote {
        std::string name;
        std::string note;
        std::vector<std::string> devices;
    };

    std::vector<I2cBus*>  i2c_;
    std::vector<SpiBus*>  spi_;
    std::vector<UartBus*> uart_;
    std::vector<RffeBus*> rffe_;
    std::vector<BusNote>  i2c_notes_, spi_notes_, uart_notes_, rffe_notes_;
};

// Defined by the board source file linked into the executable.
Board* create_board();

// Bitstream build time in the format of the Xilinx USR_ACCESS TIMESTAMP value.
uint32_t usr_access_timestamp();

}

#endif
