// SPDX-License-Identifier: MIT
//
// TLP header trace.
//
// One text line per TLP that crosses the PCIe user interface, stamped with
// the logical time of the simulation: the PCIe user clock cycle of the last
// beat and the simulation time. The trace does not depend on the speed of
// the machine, so latency and throughput of the gateware can be measured
// from it.

#ifndef VSIM_PCIE_TLP_LOG_H
#define VSIM_PCIE_TLP_LOG_H

#include "tlp.h"

#include <cstdio>
#include <string>

namespace vsim {

class TlpLog {
public:
    TlpLog();
    ~TlpLog();

    // False: the file cannot be created.
    bool open(const std::string& path);
    void close();
    bool active() const { return f_ != nullptr; }

    // dir: "H>D" host to device, "D>H" device to host. first_cycle: cycle of
    // the first beat, cycle: cycle of the last beat.
    void record(const char* dir, uint64_t first_cycle, uint64_t cycle, uint64_t time_ps, const Tlp& tlp);

    // Events that are not TLPs but matter for timing (MSI, session start).
    void note(uint64_t cycle, uint64_t time_ps, const char* fmt, ...) __attribute__((format(printf, 4, 5)));

private:
    FILE* f_;
};

}

#endif
