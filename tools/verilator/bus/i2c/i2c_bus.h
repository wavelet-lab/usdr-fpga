// SPDX-License-Identifier: MIT
//
// I2C bus model and the base classes of mocked I2C devices.
//
// I2cBus watches the SCL/SDA pins of the design (open drain: the design only
// reports "I pull the line low"), decodes the protocol and calls the device
// that owns the addressed 7-bit address. Unknown addresses are not
// acknowledged, as on a real bus.
//
// Writing a device
// ----------------
// Most chips are a register file behind a register pointer. Derive from
// I2cRegDevice and override reg_read() / reg_write():
//
//     class Tmp114 : public vsim::I2cRegDevice {
//     public:
//         explicit Tmp114(const vsim::Params& p) : I2cRegDevice(1, 2) {}
//         uint32_t reg_read(uint32_t reg) override { return reg == 0x0b ? 0x1114 : regs_[reg]; }
//     };
//     VSIM_REGISTER_I2C_DEVICE("tmp114", Tmp114, "TMP114 temperature sensor")
//
// A chip with another protocol derives from I2cDevice and handles the bytes
// itself.

#ifndef VSIM_BUS_I2C_BUS_H
#define VSIM_BUS_I2C_BUS_H

#include "../../core/pins.h"
#include "../../core/registry.h"
#include "../../core/sim.h"

#include <map>
#include <memory>
#include <string>

namespace vsim {

class I2cDevice {
public:
    virtual ~I2cDevice() {}

    // The device was addressed (after START or repeated START). Return false to NAK.
    virtual bool start(bool read) { (void)read; return true; }

    // One byte from the master. Return false to NAK.
    virtual bool write(uint8_t data) = 0;

    // Next byte for the master.
    virtual uint8_t read() = 0;

    // STOP condition.
    virtual void stop() {}

    // Power-on state.
    virtual void reset() {}

    const std::string& name() const { return name_; }
    void set_name(const std::string& n) { name_ = n; }

private:
    std::string name_;
};

// Register file device: the first `addr_bytes` written after START set the
// register pointer, every following byte is register data. A register is
// `data_bytes` wide, sent MSB first (or LSB first with msb_first = false).
// The pointer moves to the next register after each complete register.
class I2cRegDevice : public I2cDevice {
public:
    I2cRegDevice(unsigned addr_bytes, unsigned data_bytes, bool msb_first = true, bool auto_increment = true);

    virtual uint32_t reg_read(uint32_t reg);
    virtual void     reg_write(uint32_t reg, uint32_t value);

    bool    start(bool read) override;
    bool    write(uint8_t data) override;
    uint8_t read() override;
    void    reset() override;

protected:
    // Default storage; reg_read() / reg_write() of the base class use it.
    std::map<uint32_t, uint32_t> regs_;

    // Power-on values, restored by reset().
    void set_default(uint32_t reg, uint32_t value) { defaults_[reg] = value; regs_[reg] = value; }

    uint32_t pointer() const { return ptr_; }

private:
    unsigned addr_bytes_;
    unsigned data_bytes_;
    bool     msb_first_;
    bool     auto_inc_;

    std::map<uint32_t, uint32_t> defaults_;
    uint32_t ptr_;
    unsigned addr_cnt_;
    unsigned data_cnt_;
    uint32_t shift_;
    uint32_t rd_value_;
};

struct I2cPins {
    PinRef scl_oe;     // design output: 1 = SCL pulled low
    PinRef sda_oe;     // design output: 1 = SDA pulled low
    PinRef scl_in;     // design input: SCL level
    PinRef sda_in;     // design input: SDA level
};

class I2cBus : public Component {
public:
    I2cBus(const std::string& name, const I2cPins& pins);

    // 7-bit address. Replaces a device already at that address.
    void attach(uint8_t addr, std::unique_ptr<I2cDevice> dev);
    bool attach(uint8_t addr, const std::string& model, const Params& params);

    // Device at a 7-bit address, or nullptr.
    I2cDevice* device(uint8_t addr);

    const std::string& name() const { return name_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    enum State { ST_IDLE, ST_RX, ST_RX_ACK, ST_TX, ST_TX_ACK, ST_IGNORE };

    std::string name_;
    I2cPins     pins_;
    std::map<uint8_t, std::unique_ptr<I2cDevice>> devs_;

    State      state_;
    bool       addr_phase_;
    I2cDevice* cur_;
    unsigned   bits_;
    uint8_t    shift_;
    bool       ack_;
    bool       master_ack_;
    bool       pull_sda_;
    bool       prev_scl_;
    bool       prev_sda_;
};

#define VSIM_REGISTER_I2C_DEVICE(model, Class, description) \
    VSIM_REGISTER_DEVICE(::vsim::I2cDevice, model, Class, description)

}

#endif
