// SPDX-License-Identifier: MIT
//
// SKY13638-700LF SP10T antenna switch (MIPI RFFE 2.0, USID 0xa): the
// register map of the datasheet (204586F, table 10) and the switch states
// of table 9. The path MODE_CTRL selects goes to the log whenever it changes.
//
// Not modelled: the triggers. MODE_CTRL takes a write at once, whatever the
// trigger masks are; the trigger bits read 0.
//
// Options:
//   usid=<n>   USID the chip powers up with (default: its place on the bus)
//   prod=<id>  PRODUCT_ID (default 0x0a), to test a failed presence check

#include "rffe_bus.h"
#include "../../core/log.h"

#include <cstdio>

namespace {

enum {
    MODE_CTRL       = 0x00,
    PM_TRIGGER      = 0x1c,
    PRODUCT_ID      = 0x1d,
    MANUFACTURER_ID = 0x1e,
    MAN_USID        = 0x1f,
    EXT_PROD_ID     = 0x20,
    REV_ID          = 0x21,
    GROUP_SID       = 0x22,
    SOFTWARE_RESET  = 0x23,
    ERR_SUM         = 0x24,
    BUS_LD          = 0x2b,
    TEST_PATT       = 0x2c,
};

enum {
    // PM_TRIGGER
    PWR_MODE_LOW      = 0x80,   // PWR_MODE[1]: low power
    PWR_MODE_RESET    = 0x40,   // PWR_MODE[0]: powered reset
    TRIGGER_MASKS     = 0x38,

    // SOFTWARE_RESET
    UDR_RST           = 0x80,

    // ERR_SUM
    ERR_CMD_PARITY    = 0x40,
    ERR_CMD_LENGTH    = 0x20,
    ERR_ADDR_PARITY   = 0x10,
    ERR_DATA_PARITY   = 0x08,
    ERR_READ_UNUSED   = 0x04,
    ERR_WRITE_UNUSED  = 0x02,
    ERR_READ_GROUP    = 0x01,
};

// MANUFACTURER_ID[9:0] of Skyworks
const unsigned MANUFACTURER = 0x1a5;

class Sky13638 : public vsim::RffeDevice {
public:
    explicit Sky13638(const vsim::Params& p)
        : err_(0)
    {
        if (p.has("usid"))
            set_power_on_usid((uint8_t)p.num("usid"));

        set_default(MODE_CTRL, 0x00);
        set_default(PM_TRIGGER, 0x00);
        set_default(PRODUCT_ID, (uint32_t)p.num("prod", 0x0a) & 0xff);
        set_default(MANUFACTURER_ID, MANUFACTURER & 0xff);
        set_default(EXT_PROD_ID, 0x03);
        set_default(REV_ID, 0x00);
        set_default(BUS_LD, 0x00);
        set_default(TEST_PATT, 0xd2);
    }

    uint32_t reg_read(uint32_t reg) override
    {
        uint32_t value;

        switch (reg) {
        case MODE_CTRL:
        case PM_TRIGGER:
        case PRODUCT_ID:
        case MANUFACTURER_ID:
        case EXT_PROD_ID:
        case REV_ID:
        case BUS_LD:
        case TEST_PATT:
            return RffeDevice::reg_read(reg);
        case MAN_USID:
            return ((MANUFACTURER >> 8) << 4) | usid();
        case GROUP_SID:
            return (uint32_t)gsid() << 4;
        case SOFTWARE_RESET:
            return 0;                               // UDR_RST clears itself
        case ERR_SUM:
            value = err_;
            err_ = 0;                               // cleared by the read
            return value;
        default:
            err_ |= ERR_READ_UNUSED;
            return 0;
        }
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        switch (reg) {
        case MODE_CTRL:
            set_mode(value & 0xff);
            break;
        case PM_TRIGGER:
            if (value & PWR_MODE_RESET) {
                // Powered reset: everything as after power-on, the USID included
                VINFO("RFSW", "%s: powered reset", name().c_str());
                reset();
                break;
            }
            if ((value ^ RffeDevice::reg_read(PM_TRIGGER)) & PWR_MODE_LOW)
                VINFO("RFSW", "%s: %s", name().c_str(), value & PWR_MODE_LOW ? "low power mode" : "active mode");
            RffeDevice::reg_write(reg, value & (PWR_MODE_LOW | TRIGGER_MASKS));
            break;
        case MAN_USID:
            if ((value & 0xf) != usid()) {
                VINFO("RFSW", "%s: USID %x -> %x", name().c_str(), usid(), value & 0xf);
                set_usid(value & 0xf);
            }
            break;
        case GROUP_SID:
            set_gsid((value >> 4) & 0xf);
            break;
        case SOFTWARE_RESET:
            // The user defined registers go back to their defaults
            if (value & UDR_RST)
                set_mode(0x00);
            break;
        case BUS_LD:
            RffeDevice::reg_write(reg, value & 0x03);
            break;
        case PRODUCT_ID:
        case MANUFACTURER_ID:
        case EXT_PROD_ID:
        case REV_ID:
        case ERR_SUM:
        case TEST_PATT:
            break;                                  // read-only
        default:
            err_ |= ERR_WRITE_UNUSED;
            break;
        }
    }

    void error(vsim::RffeError what) override
    {
        switch (what) {
        case vsim::RFFE_ERR_CMD_PARITY:  err_ |= ERR_CMD_PARITY; break;
        case vsim::RFFE_ERR_CMD_LENGTH:  err_ |= ERR_CMD_LENGTH; break;
        case vsim::RFFE_ERR_ADDR_PARITY: err_ |= ERR_ADDR_PARITY; break;
        case vsim::RFFE_ERR_DATA_PARITY: err_ |= ERR_DATA_PARITY; break;
        case vsim::RFFE_ERR_READ_GROUP:  err_ |= ERR_READ_GROUP; break;
        default: break;                             // ERR_SUM has no bit for it
        }
    }

    void reset() override
    {
        uint32_t mode = RffeDevice::reg_read(MODE_CTRL);

        RffeDevice::reset();
        err_ = 0;
        if (mode != RffeDevice::reg_read(MODE_CTRL))
            log_path();
    }

private:
    void set_mode(uint32_t mode)
    {
        if (mode == RffeDevice::reg_read(MODE_CTRL))
            return;

        RffeDevice::reg_write(MODE_CTRL, mode);
        log_path();
    }

    void log_path()
    {
        uint32_t mode = RffeDevice::reg_read(MODE_CTRL);

        VINFO("RFSW", "%s: MODE_CTRL = %02x: %s", name().c_str(), mode, path(mode).c_str());
    }

    // Table 9, D6..D0. D7 is don't care for one port and has to be 0 for two.
    static std::string path(uint32_t mode)
    {
        static const uint8_t one[10] = { 0x02, 0x0a, 0x0e, 0x0b, 0x01, 0x09, 0x06, 0x04, 0x0c, 0x08 };
        unsigned code = mode & 0x7f;
        char text[32];

        if (code == 0x00)
            return "isolation";

        for (unsigned n = 0; n < 10; n++) {
            if (code == one[n]) {
                snprintf(text, sizeof(text), "ANT-TRX%u", n + 1);
                return text;
            }
        }

        // Two ports (carrier aggregation): 0x10 TRX1 + TRX2, 0x11 TRX1 + TRX3,
        // ... 0x18 TRX1 + TRX10, 0x19 TRX2 + TRX3, ... 0x3c TRX9 + TRX10
        unsigned next = 0x10;
        for (unsigned a = 1; a < 10 && !(mode & 0x80); a++) {
            for (unsigned b = a + 1; b <= 10; b++, next++) {
                if (code == next) {
                    snprintf(text, sizeof(text), "ANT-TRX%u + TRX%u", a, b);
                    return text;
                }
            }
        }

        snprintf(text, sizeof(text), "undefined state 0x%02x", mode);
        return text;
    }

    uint32_t err_;
};

VSIM_REGISTER_RFFE_DEVICE("sky13638", Sky13638, "SKY13638-700LF SP10T antenna switch (usid=<n>, prod=<id>)")

}
