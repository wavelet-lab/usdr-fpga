// SPDX-License-Identifier: MIT
//
// MIPI RFFE bus model and the base class of mocked RFFE devices.
//
// RffeBus watches SCLK and one SDATA of the design (the slave takes SDATA on
// the falling edge of SCLK and changes it on the rising edge), decodes the
// command sequences, checks the parity of every frame and calls the device
// with the addressed USID. A master with several SDATA lines on one SCLK has
// one RffeBus per line, all on the same SCLK pin. Nobody drives SDATA for an
// unknown USID: the master reads the pull-down, as on a real bus.
//
//   sequence                 command    frames after it       frames read
//   Register 0 Write         1DDDDDDD   -                     -
//   Register Write           010AAAAA   data                  -
//   Register Read            011AAAAA   -                     data
//   Extended Register Write  0000CCCC   address, C + 1 data   -
//   Extended Register Read   0010CCCC   address               C + 1 data
//
// Writes to USID 0 (broadcast) and to the group id of a device go to every
// device they address; a read needs the USID.
//
// Writing a device
// ----------------
// An RFFE slave is a file of 8-bit registers. Derive from RffeDevice and
// override reg_read() / reg_write():
//
//     class MySwitch : public vsim::RffeDevice {
//     public:
//         explicit MySwitch(const vsim::Params& p) { set_default(0x1d, 0x42); }
//         uint32_t reg_read(uint32_t reg) override { ... }
//         void reg_write(uint32_t reg, uint32_t value) override { ... }
//     };
//     VSIM_REGISTER_RFFE_DEVICE("myswitch", MySwitch, "example antenna switch")
//
// The registers 0x00..0x1f are reached by Register Read / Write, all of them
// by the extended commands.

#ifndef VSIM_BUS_RFFE_BUS_H
#define VSIM_BUS_RFFE_BUS_H

#include "../../core/pins.h"
#include "../../core/registry.h"
#include "../../core/sim.h"

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vsim {

// What the bus found wrong in a sequence addressed to a device
enum RffeError {
    RFFE_ERR_CMD_PARITY,    // parity of the command frame
    RFFE_ERR_CMD_LENGTH,    // a new sequence started before this one was complete
    RFFE_ERR_ADDR_PARITY,   // parity of the address frame of an extended command
    RFFE_ERR_DATA_PARITY,   // parity of a data frame from the master
    RFFE_ERR_UNSUPPORTED,   // command the bus model does not decode (0001xxxx, 0011xxxx)
    RFFE_ERR_READ_GROUP,    // read with the broadcast or a group id
};

class RffeDevice {
public:
    RffeDevice();
    virtual ~RffeDevice() {}

    virtual uint32_t reg_read(uint32_t reg);
    virtual void     reg_write(uint32_t reg, uint32_t value);

    // Register 0 Write: 7 bits. Register 0 gets them with bit 7 cleared.
    virtual void     reg0_write(uint32_t value);

    // A sequence addressed to the device was broken; nothing was read or
    // written by the broken part.
    virtual void     error(RffeError what) { (void)what; }

    // Power-on state.
    virtual void reset();

    // USID the device answers to. It powers up with the USID of its place on
    // the bus unless the model has set one itself; a model with a
    // programmable USID changes it with set_usid().
    uint8_t usid() const { return usid_; }
    void    set_usid(uint8_t usid) { usid_ = usid & 0xf; }

    uint8_t power_on_usid() const { return por_usid_; }
    void    set_power_on_usid(uint8_t usid) { por_usid_ = usid_ = usid & 0xf; }

    // Group id the device takes writes for; 0: none.
    uint8_t gsid() const { return gsid_; }
    void    set_gsid(uint8_t gsid) { gsid_ = gsid & 0xf; }

    const std::string& name() const { return name_; }
    void set_name(const std::string& n) { name_ = n; }

protected:
    // Default storage; reg_read() / reg_write() of the base class use it.
    std::map<uint32_t, uint32_t> regs_;

    // Power-on values, restored by reset().
    void set_default(uint32_t reg, uint32_t value) { defaults_[reg] = value; regs_[reg] = value; }

private:
    std::string name_;
    std::map<uint32_t, uint32_t> defaults_;
    uint8_t     usid_;
    uint8_t     por_usid_;
    uint8_t     gsid_;
};

struct RffePins {
    PinRef sclk;        // design output, common to all buses of the master
    PinRef sdata_out;   // design output
    PinRef sdata_oe;    // design output: 1 = the master drives SDATA
    PinRef sdata_in;    // design input: SDATA level
    PinRef active;      // optional design output: 1 = the pins carry RFFE
};

class RffeBus : public Component {
public:
    RffeBus(const std::string& name, const RffePins& pins);

    // USID 1..15: the place on the bus and the USID the device powers up
    // with. Replaces a device already at that place.
    void attach(uint8_t usid, std::unique_ptr<RffeDevice> dev);
    bool attach(uint8_t usid, const std::string& model, const Params& params);

    // Takes the device at that place off the bus.
    void detach(uint8_t usid);

    // Device at a place on the bus, or nullptr.
    RffeDevice* device(uint8_t usid);

    const std::string& name() const { return name_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    enum State { ST_IDLE, ST_CMD, ST_ADDR, ST_WR, ST_PARK, ST_RD, ST_PARK_SLAVE, ST_IGNORE };

    void idle();
    void command();
    void frame();
    void read_next();
    void fail(RffeError what, const char* text);

    std::string name_;
    RffePins    pins_;
    std::map<uint8_t, std::unique_ptr<RffeDevice>> devs_;

    State    state_;
    std::vector<RffeDevice*> sel_;  // devices the sequence is for
    RffeDevice* rd_dev_;            // the one that answers a read
    bool     read_;
    unsigned bits_;
    uint32_t shift_;
    uint32_t addr_;
    unsigned left_;                 // data frames still to come
    bool     ssc_;                  // first half of a sequence start seen
    bool     drive_;                // a device drives SDATA
    bool     level_;
    bool     prev_sclk_;
    bool     prev_sdata_;

    // Pins shared with other functions: SDATA level found when RFFE took the pin
    bool     owned_;
    bool     idle_in_;
};

#define VSIM_REGISTER_RFFE_DEVICE(model, Class, description) \
    VSIM_REGISTER_DEVICE(::vsim::RffeDevice, model, Class, description)

}

#endif
