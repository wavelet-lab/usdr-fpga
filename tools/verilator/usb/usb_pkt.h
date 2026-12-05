// SPDX-License-Identifier: MIT
//
// USB packet basics shared by the wire model and the host: PIDs and CRCs.

#ifndef VSIM_USB_USB_PKT_H
#define VSIM_USB_USB_PKT_H

#include <cstddef>
#include <cstdint>

namespace vsim {

enum UsbPid {
    PID_OUT = 0x1, PID_IN = 0x9, PID_SOF = 0x5, PID_SETUP = 0xd,
    PID_DATA0 = 0x3, PID_DATA1 = 0xb, PID_DATA2 = 0x7, PID_MDATA = 0xf,
    PID_ACK = 0x2, PID_NAK = 0xa, PID_STALL = 0xe, PID_NYET = 0x6,
    PID_PING = 0x4,
};

// PID with its check field
static inline uint8_t usb_pid_byte(unsigned pid)
{
    return (uint8_t)(((~pid & 0xf) << 4) | pid);
}

// CRC5 over the 11 bits of a token (address + endpoint, or frame number)
static inline unsigned usb_crc5(unsigned d11)
{
    unsigned c = 0x1f;
    for (unsigned i = 0; i < 11; i++)
        c = ((c ^ (d11 >> i)) & 1) ? ((c >> 1) ^ 0x14) : (c >> 1);
    return ~c & 0x1f;
}

// CRC16 over the payload of a DATA packet
static inline uint16_t usb_crc16(const uint8_t* p, size_t n)
{
    uint16_t c = 0xffff;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (unsigned k = 0; k < 8; k++)
            c = (c & 1) ? (uint16_t)((c >> 1) ^ 0xa001) : (uint16_t)(c >> 1);
    }
    return (uint16_t)~c;
}

}

#endif
