// SPDX-License-Identifier: MIT
//
// SPI bus model and the base classes of mocked SPI devices.
//
// SpiBus watches SCLK / SEN / MOSI of the design (SPI mode 0: both sides
// sample on the rising edge of SCLK and change data on the falling edge, SEN
// is active low) and drives MISO from the selected device.
//
// Writing a device
// ----------------
// Chips with a "read/write flag, address, data" frame derive from
// SpiRegDevice and override reg_read() / reg_write():
//
//     class Lms6002d : public vsim::SpiRegDevice {
//     public:
//         explicit Lms6002d(const vsim::Params& p) : SpiRegDevice(7, 8) {}
//         uint32_t reg_read(uint32_t reg) override { ... }
//         void reg_write(uint32_t reg, uint32_t value) override { ... }
//     };
//     VSIM_REGISTER_SPI_DEVICE("lms6002d", Lms6002d, "LMS6002D transceiver")
//
// Any other protocol derives from SpiDevice and handles single bits.

#ifndef VSIM_BUS_SPI_BUS_H
#define VSIM_BUS_SPI_BUS_H

#include "../../core/pins.h"
#include "../../core/registry.h"
#include "../../core/sim.h"

#include <map>
#include <memory>
#include <string>

namespace vsim {

class SpiDevice {
public:
    virtual ~SpiDevice() {}

    // Chip select asserted.
    virtual void begin() {}

    // Bit `n` (0 = first bit of the frame) sampled from MOSI.
    virtual void bit_in(unsigned n, bool mosi) = 0;

    // Level of MISO while the master samples bit `n`.
    virtual bool bit_out(unsigned n) { (void)n; return true; }

    // Chip select released after `nbits` clock pulses.
    virtual void end(unsigned nbits) { (void)nbits; }

    // Power-on state; also called when the board resets the chip.
    virtual void reset() {}

    const std::string& name() const { return name_; }
    void set_name(const std::string& n) { name_ = n; }

private:
    std::string name_;
};

// Frame: [W/R flag][addr_bits address][data_bits data], MSB first. The flag is
// 1 for a write (write_flag = true) or 1 for a read (write_flag = false). On a
// read the device returns the register in the data bits.
class SpiRegDevice : public SpiDevice {
public:
    SpiRegDevice(unsigned addr_bits, unsigned data_bits, bool write_flag = true);

    virtual uint32_t reg_read(uint32_t reg);
    virtual void     reg_write(uint32_t reg, uint32_t value);

    void begin() override;
    void bit_in(unsigned n, bool mosi) override;
    bool bit_out(unsigned n) override;
    void end(unsigned nbits) override;
    void reset() override;

protected:
    // Default storage; reg_read() / reg_write() of the base class use it.
    std::map<uint32_t, uint32_t> regs_;

    // Power-on values, restored by reset().
    void set_default(uint32_t reg, uint32_t value) { defaults_[reg] = value; regs_[reg] = value; }

private:
    unsigned addr_bits_;
    unsigned data_bits_;
    bool     write_flag_;

    std::map<uint32_t, uint32_t> defaults_;
    bool     wr_;
    uint32_t addr_;
    uint32_t data_;
    uint32_t out_;
};

struct SpiPins {
    PinRef sclk;    // design output
    PinRef sen;     // design output, active low
    PinRef mosi;    // design output
    PinRef miso;    // design input
};

class SpiBus : public Component {
public:
    SpiBus(const std::string& name, const SpiPins& pins);

    void attach(std::unique_ptr<SpiDevice> dev);
    bool attach(const std::string& model, const Params& params);

    SpiDevice* device() { return dev_.get(); }
    const std::string& name() const { return name_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    std::string name_;
    SpiPins     pins_;
    std::unique_ptr<SpiDevice> dev_;

    bool     prev_sclk_;
    bool     prev_sen_;
    unsigned bits_;
    bool     miso_;
};

#define VSIM_REGISTER_SPI_DEVICE(model, Class, description) \
    VSIM_REGISTER_DEVICE(::vsim::SpiDevice, model, Class, description)

}

#endif
