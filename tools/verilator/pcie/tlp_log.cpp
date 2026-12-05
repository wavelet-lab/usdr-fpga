// SPDX-License-Identifier: MIT

#include "tlp_log.h"

#include <cstdarg>

namespace vsim {

TlpLog::TlpLog()
    : f_(nullptr)
{
}

TlpLog::~TlpLog()
{
    close();
}

bool TlpLog::open(const std::string& path)
{
    close();
    f_ = fopen(path.c_str(), "w");
    if (!f_)
        return false;

    setvbuf(f_, nullptr, _IOLBF, 0);
    fprintf(f_, "# cycle: PCIe user clock cycle of the last beat; beats: clock cycles from the first to the last beat\n");
    fprintf(f_, "# H>D: host to device, D>H: device to host. hdr: header DWs as in the PCIe specification\n");
    fprintf(f_, "#%11s %15s %3s %-6s %5s  %-35s  %s\n", "cycle", "time_ps", "dir", "type", "beats", "hdr", "fields");
    return true;
}

void TlpLog::close()
{
    if (f_) {
        fclose(f_);
        f_ = nullptr;
    }
}

void TlpLog::record(const char* dir, uint64_t first_cycle, uint64_t cycle, uint64_t time_ps, const Tlp& tlp)
{
    if (!f_)
        return;

    char hdr[48] = "";
    unsigned n = tlp.dw.size() >= 3 ? tlp.hdr_dws() : (unsigned)tlp.dw.size();
    unsigned off = 0;
    for (unsigned i = 0; i < n && i < tlp.dw.size(); i++)
        off += snprintf(hdr + off, sizeof(hdr) - off, "%s%08x", i ? " " : "", tlp.dw[i]);

    fprintf(f_, "%12llu %15llu %3s %-6s %5llu  %-35s  %s\n",
            (unsigned long long)cycle, (unsigned long long)time_ps, dir, tlp.kind_name(),
            (unsigned long long)(cycle - first_cycle + 1), hdr, tlp.describe().c_str());
}

void TlpLog::note(uint64_t cycle, uint64_t time_ps, const char* fmt, ...)
{
    if (!f_)
        return;

    va_list ap;
    fprintf(f_, "%12llu %15llu --- ", (unsigned long long)cycle, (unsigned long long)time_ps);
    va_start(ap, fmt);
    vfprintf(f_, fmt, ap);
    va_end(ap);
    fputc('\n', f_);
}

}
