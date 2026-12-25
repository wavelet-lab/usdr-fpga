// SPDX-License-Identifier: MIT

#include "tlp.h"

#include <cstdio>

namespace vsim {

static uint8_t dw_be(unsigned n, bool last)
{
    if (n == 1)
        return last ? 0x0 : 0xf;
    return 0xf;
}

Tlp Tlp::mem_write32(uint16_t req_id, uint32_t addr, const uint32_t* data_dw, unsigned n)
{
    Tlp t;
    t.dw.reserve(3 + n);
    t.dw.push_back(((uint32_t)TLP_MWR32 << 24) | (n & 0x3ff));
    t.dw.push_back(((uint32_t)req_id << 16) | (dw_be(n, true) << 4) | dw_be(n, false));
    t.dw.push_back(addr & ~3u);
    for (unsigned i = 0; i < n; i++)
        t.dw.push_back(data_dw[i]);
    return t;
}

Tlp Tlp::mem_read32(uint16_t req_id, uint8_t tag, uint32_t addr, unsigned n)
{
    Tlp t;
    t.dw.push_back(((uint32_t)TLP_MRD32 << 24) | (n & 0x3ff));
    t.dw.push_back(((uint32_t)req_id << 16) | ((uint32_t)tag << 8) | (dw_be(n, true) << 4) | dw_be(n, false));
    t.dw.push_back(addr & ~3u);
    return t;
}

Tlp Tlp::completion(uint16_t cpl_id, uint16_t req_id, uint8_t tag, unsigned status,
                    unsigned byte_count, unsigned lower_addr,
                    const uint32_t* data_dw, unsigned n)
{
    Tlp t;
    t.dw.reserve(3 + n);
    t.dw.push_back(((uint32_t)(n ? TLP_CPLD : TLP_CPL) << 24) | (n & 0x3ff));
    t.dw.push_back(((uint32_t)cpl_id << 16) | ((status & 7) << 13) | (byte_count & 0xfff));
    t.dw.push_back(((uint32_t)req_id << 16) | ((uint32_t)tag << 8) | (lower_addr & 0x7f));
    for (unsigned i = 0; i < n; i++)
        t.dw.push_back(data_dw[i]);
    return t;
}

const char* Tlp::kind_name() const
{
    switch (fmt_type()) {
    case TLP_MRD32: return "MRd32";
    case TLP_MRD64: return "MRd64";
    case TLP_MWR32: return "MWr32";
    case TLP_MWR64: return "MWr64";
    case TLP_CPL:   return "Cpl";
    case TLP_CPLD:  return "CplD";
    }
    return "Other";
}

std::string Tlp::describe() const
{
    char buf[160];

    if (dw.size() < 3) {
        snprintf(buf, sizeof(buf), "truncated");
        return buf;
    }

    switch (fmt_type()) {
    case TLP_MRD32:
    case TLP_MRD64:
    case TLP_MWR32:
    case TLP_MWR64:
        if (dw.size() < hdr_dws()) {
            snprintf(buf, sizeof(buf), "truncated");
            break;
        }
        snprintf(buf, sizeof(buf), "addr=%08llx len=%u req=%04x tag=%02x be=%x/%x",
                 (unsigned long long)address(), length_dw(), requester_id(), tag(), first_be(), last_be());
        break;
    case TLP_CPL:
    case TLP_CPLD:
        snprintf(buf, sizeof(buf), "len=%u cpl=%04x req=%04x tag=%02x st=%u bytes=%u lower=%02x",
                 has_data() ? length_dw() : 0, dw[1] >> 16, dw[2] >> 16, cpl_tag(), cpl_status(),
                 cpl_byte_count(), cpl_lower_addr());
        break;
    default:
        snprintf(buf, sizeof(buf), "fmt_type=%02x", fmt_type());
        break;
    }
    return buf;
}

unsigned tlp_be_bytes(unsigned n_dw, uint8_t first_be, uint8_t last_be, unsigned* first_offset)
{
    unsigned lead = 0;
    unsigned trail = 0;

    if (first_be == 0) {
        // zero length request
        *first_offset = 0;
        return 0;
    }

    while (lead < 4 && !(first_be & (1u << lead)))
        lead++;

    uint8_t end_be = (n_dw == 1) ? first_be : last_be;
    while (trail < 4 && !(end_be & (0x8u >> trail)))
        trail++;

    *first_offset = lead;
    return n_dw * 4 - lead - trail;
}

}
