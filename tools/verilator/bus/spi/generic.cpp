// SPDX-License-Identifier: MIT
//
// Generic SPI register file for chips that have no model yet: reads back
// what was written.
//
// Options: abits=<n> address bits (7), dbits=<n> data bits (8),
//          rdflag (the first bit is 1 for a read instead of a write),
//          r<reg>=<value> initial value of a register

#include "spi_bus.h"

#include <cctype>
#include <cstdlib>

namespace {

class SpiRegFile : public vsim::SpiRegDevice {
public:
    explicit SpiRegFile(const vsim::Params& p)
        : SpiRegDevice((unsigned)p.num("abits", 7), (unsigned)p.num("dbits", 8), !p.has("rdflag"))
    {
        for (const auto& kv : p.all()) {
            if (kv.first.size() > 1 && kv.first[0] == 'r' && isdigit((unsigned char)kv.first[1]))
                set_default((uint32_t)strtoul(kv.first.c_str() + 1, nullptr, 0),
                            (uint32_t)strtoul(kv.second.c_str(), nullptr, 0));
        }
    }
};

VSIM_REGISTER_SPI_DEVICE("regs", SpiRegFile, "generic register file (abits=, dbits=, rdflag, r<reg>=<value>)")

}
