// SPDX-License-Identifier: MIT
//
// Transaction level model of the 7-Series PCIe integrated block, seen from
// its user interface: the 64-bit TLP streams, the MSI request port and the
// configuration outputs the application core uses.
//
// Host side: the daemon queues register accesses (mem_write / mem_read);
// they become MemWr / MemRd TLPs to BAR0. Completions and MSI go back
// through the Pcie7Listener.
//
// Device side: MemWr and MemRd TLPs from the application core (DMA and event
// records) are performed on HostMemory. Reads are answered with CplD TLPs
// after `cpl_delay` clock cycles, split at Max_Payload_Size boundaries.
//
// Timing of the host: the simulated host is the real host library, which
// answers within microseconds of wall-clock time, that is within a few clock
// cycles of simulation time. Two delays keep its pace realistic: `host_gap`
// between register accesses and `irq_latency` between an MSI and the moment
// the host learns about it.

#ifndef VSIM_PCIE_PCIE7_BRIDGE_H
#define VSIM_PCIE_PCIE7_BRIDGE_H

#include "../core/sim.h"
#include "host_memory.h"
#include "tlp.h"
#include "tlp_log.h"

#include <deque>

namespace vsim {

struct Pcie7Pins {
    // core -> application
    uint64_t*       rx_tdata;
    uint8_t*        rx_tkeep;
    uint8_t*        rx_tlast;
    uint8_t*        rx_tvalid;
    const uint8_t*  rx_tready;
    uint8_t*        rx_bar0_hit;

    // application -> core
    const uint64_t* tx_tdata;
    const uint8_t*  tx_tkeep;
    const uint8_t*  tx_tlast;
    const uint8_t*  tx_tvalid;
    uint8_t*        tx_tready;

    uint16_t*       cfg_completer_id;
    uint8_t*        cfg_max_payload_size;
    uint8_t*        cfg_max_read_req_size;
    uint8_t*        cfg_interrupt_msienable;
    uint8_t*        cfg_interrupt_mmenable;
    const uint8_t*  cfg_interrupt;
    const uint8_t*  cfg_interrupt_di;
    uint8_t*        cfg_interrupt_rdy;
};

class Pcie7Listener {
public:
    virtual ~Pcie7Listener() {}

    // Completion of mem_read(): `mem_dw` is the memory image (as a CPU read
    // of little-endian words returns it). ok = false: unsuccessful completion.
    virtual void on_read_done(uint8_t tag, const uint32_t* mem_dw, unsigned n, bool ok) = 0;
    virtual void on_msi(unsigned vector) = 0;
};

struct Pcie7Config {
    uint16_t completer_id;       // bus/device/function of the simulated endpoint
    uint16_t host_id;            // requester ID of the root complex
    unsigned max_payload;        // bytes: 128, 256, 512 ...
    unsigned max_read_req;       // bytes
    unsigned cpl_delay;          // clock cycles from a device MemRd to its first completion
    unsigned msi_delay;          // clock cycles from cfg_interrupt to cfg_interrupt_rdy
    unsigned irq_latency;        // clock cycles from the MSI to the reaction of the host
    unsigned host_gap;           // clock cycles between two register accesses of the host
    unsigned tx_stall_permille;  // how often tx_tready is low (application -> core back-pressure)

    Pcie7Config()
        : completer_id(0x0100), host_id(0x0000), max_payload(256), max_read_req(512)
        , cpl_delay(8), msi_delay(4), irq_latency(250), host_gap(30), tx_stall_permille(0) {}
};

struct Pcie7Stats {
    uint64_t host_wr, host_rd, cpl_to_host;
    uint64_t dev_wr, dev_wr_bytes, dev_rd, dev_rd_bytes, cpl_to_dev;
    uint64_t msi, errors;
};

class Pcie7Bridge : public Component {
public:
    Pcie7Bridge(const Pcie7Pins& pins, HostMemory* mem, TlpLog* log);

    void configure(const Pcie7Config& cfg);
    void set_listener(Pcie7Listener* l) { listener_ = l; }
    void set_time_source(const Kernel* k) { kernel_ = k; }

    // Register access from the host. `mem_dw`: the words the CPU stores.
    void mem_write(uint32_t addr, const uint32_t* mem_dw, unsigned n);
    void mem_read(uint32_t addr, unsigned n, uint8_t tag);

    // Nothing queued and nothing on the wires.
    bool idle() const;

    uint64_t cycle() const { return cycle_; }
    const Pcie7Stats& stats() const { return stats_; }
    TlpLog* log() { return log_; }

    void sample() override;
    void drive() override;
    void reset() override;

private:
    struct OutTlp {
        Tlp      tlp;
        bool     bar0;
        uint64_t not_before;    // earliest cycle of the first beat
    };

    void handle_device_tlp(const Tlp& tlp);
    void device_write(const Tlp& tlp);
    void device_read(const Tlp& tlp);
    void host_completion(const Tlp& tlp);
    void queue(const Tlp& tlp, bool bar0, uint64_t not_before);
    ps_t now() const { return kernel_ ? kernel_->now() : 0; }

    Pcie7Pins      pins_;
    HostMemory*    mem_;
    TlpLog*        log_;
    Pcie7Listener* listener_;
    const Kernel*  kernel_;
    Pcie7Config    cfg_;
    Pcie7Stats     stats_;

    uint64_t cycle_;

    // core -> application
    std::deque<OutTlp> outq_;
    bool      out_valid_;
    unsigned  out_beat_;
    uint64_t  out_first_cycle_;
    uint64_t  host_next_;         // earliest cycle of the next host request

    // application -> core
    Tlp       in_tlp_;
    uint64_t  in_first_cycle_;
    bool      in_ready_;
    bool      in_ready_next_;
    uint32_t  lfsr_;

    // Host reads waiting for their completion: expected DWs per tag
    struct PendingRead {
        bool     active;
        unsigned n;
        std::vector<uint32_t> data;
    };
    PendingRead pending_[256];

    // MSI: {cycle to tell the host, vector}
    std::deque<std::pair<uint64_t, unsigned>> msi_pending_;
    unsigned  msi_cnt_;
    bool      msi_rdy_;
    bool      msi_rdy_next_;
};

}

#endif
