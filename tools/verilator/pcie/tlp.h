// SPDX-License-Identifier: MIT
//
// PCIe transaction layer packets as the 7-Series integrated block presents
// them on its 64-bit AXI-Stream user interface (PG054): DW n of the packet is
// in tdata[32 * (n % 2) +: 32] of beat n / 2, and byte 0 of every DW (the
// byte that goes first on the link) is in bits [31:24].
//
// So a header DW is a plain number in the layout of the PCIe specification,
// and a payload DW is the byte-swapped value of the 32-bit little-endian word
// in host memory.

#ifndef VSIM_PCIE_TLP_H
#define VSIM_PCIE_TLP_H

#include <cstdint>
#include <string>
#include <vector>

namespace vsim {

enum TlpKind {
    TLP_MRD32 = 0x00,
    TLP_MRD64 = 0x20,
    TLP_MWR32 = 0x40,
    TLP_MWR64 = 0x60,
    TLP_CPL   = 0x0a,
    TLP_CPLD  = 0x4a,
};

struct Tlp {
    std::vector<uint32_t> dw;    // header + payload DWs

    unsigned fmt_type() const { return (dw[0] >> 24) & 0x7f; }
    bool     has_data() const { return (dw[0] >> 30) & 1; }
    bool     is_4dw() const { return (dw[0] >> 29) & 1; }
    unsigned hdr_dws() const { return is_4dw() ? 4 : 3; }
    unsigned length_dw() const { unsigned l = dw[0] & 0x3ff; return l ? l : 1024; }

    // Memory requests
    uint16_t requester_id() const { return dw[1] >> 16; }
    uint8_t  tag() const { return dw[1] >> 8; }
    uint8_t  last_be() const { return (dw[1] >> 4) & 0xf; }
    uint8_t  first_be() const { return dw[1] & 0xf; }
    uint64_t address() const
    {
        return is_4dw() ? (((uint64_t)dw[2] << 32) | (dw[3] & ~3u)) : (dw[2] & ~3u);
    }

    // Completions
    unsigned cpl_status() const { return (dw[1] >> 13) & 7; }
    unsigned cpl_byte_count() const { unsigned b = dw[1] & 0xfff; return b ? b : 4096; }
    uint8_t  cpl_tag() const { return dw[2] >> 8; }
    unsigned cpl_lower_addr() const { return dw[2] & 0x7f; }

    const uint32_t* payload() const { return dw.data() + hdr_dws(); }
    unsigned payload_dws() const { return dw.size() > hdr_dws() ? (unsigned)(dw.size() - hdr_dws()) : 0; }

    static Tlp mem_write32(uint16_t req_id, uint32_t addr, const uint32_t* data_dw, unsigned n);
    static Tlp mem_read32(uint16_t req_id, uint8_t tag, uint32_t addr, unsigned n);
    static Tlp completion(uint16_t cpl_id, uint16_t req_id, uint8_t tag, unsigned status,
                          unsigned byte_count, unsigned lower_addr,
                          const uint32_t* data_dw, unsigned n);

    const char* kind_name() const;

    // One line with the decoded header fields.
    std::string describe() const;
};

static inline uint32_t tlp_bswap32(uint32_t v)
{
    return __builtin_bswap32(v);
}

// Number of bytes selected by the first / last byte enables of an n-DW request.
unsigned tlp_be_bytes(unsigned n_dw, uint8_t first_be, uint8_t last_be, unsigned* first_offset);

}

#endif
