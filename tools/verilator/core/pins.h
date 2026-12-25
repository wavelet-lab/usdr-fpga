// SPDX-License-Identifier: MIT
//
// One bit of a Verilated port (ports up to 8 bits wide are uint8_t).

#ifndef VSIM_CORE_PINS_H
#define VSIM_CORE_PINS_H

#include <cstdint>

namespace vsim {

struct PinRef {
    uint8_t* port;
    uint8_t  bit;

    PinRef() : port(nullptr), bit(0) {}
    PinRef(uint8_t* p, unsigned b = 0) : port(p), bit((uint8_t)b) {}

    // Bit of a wider port (the simulator runs on little-endian hosts only).
    static PinRef of(uint16_t* p, unsigned b) { return PinRef((uint8_t*)p + b / 8, b % 8); }
    static PinRef of(uint32_t* p, unsigned b) { return PinRef((uint8_t*)p + b / 8, b % 8); }

    bool connected() const { return port != nullptr; }
    bool get() const { return (*port >> bit) & 1; }
    void set(bool v) { *port = (uint8_t)((*port & ~(1u << bit)) | ((v ? 1u : 0u) << bit)); }
};

}

#endif
