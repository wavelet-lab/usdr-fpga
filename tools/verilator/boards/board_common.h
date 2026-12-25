// SPDX-License-Identifier: MIT
//
// Glue shared by the board files: the simulation tops in rtl/ use the same
// port names for the PCIe user interface, so one template binds them all.

#ifndef VSIM_BOARDS_BOARD_COMMON_H
#define VSIM_BOARDS_BOARD_COMMON_H

#include "../server/board.h"

#include <verilated.h>
#ifdef VSIM_TRACE
#include <verilated_fst_c.h>
#endif

namespace vsim {

template <class Top>
Pcie7Pins bind_pcie7(Top* t)
{
    Pcie7Pins pp;
    pp.rx_tdata = &t->pcie_rx_tdata;
    pp.rx_tkeep = &t->pcie_rx_tkeep;
    pp.rx_tlast = &t->pcie_rx_tlast;
    pp.rx_tvalid = &t->pcie_rx_tvalid;
    pp.rx_tready = &t->pcie_rx_tready;
    pp.rx_bar0_hit = &t->pcie_rx_bar0_hit;
    pp.tx_tdata = &t->pcie_tx_tdata;
    pp.tx_tkeep = &t->pcie_tx_tkeep;
    pp.tx_tlast = &t->pcie_tx_tlast;
    pp.tx_tvalid = &t->pcie_tx_tvalid;
    pp.tx_tready = &t->pcie_tx_tready;
    pp.cfg_completer_id = &t->cfg_completer_id;
    pp.cfg_max_payload_size = &t->cfg_max_payload_size;
    pp.cfg_max_read_req_size = &t->cfg_max_read_req_size;
    pp.cfg_interrupt_msienable = &t->cfg_interrupt_msienable;
    pp.cfg_interrupt_mmenable = &t->cfg_interrupt_mmenable;
    pp.cfg_interrupt = &t->cfg_interrupt;
    pp.cfg_interrupt_di = &t->cfg_interrupt_di;
    pp.cfg_interrupt_rdy = &t->cfg_interrupt_rdy;
    return pp;
}

// Waveform dump of a Verilated model (builds with -DVSIM_TRACE=ON only).
template <class Top>
class WaveDump {
public:
    ~WaveDump()
    {
#ifdef VSIM_TRACE
        if (fst_)
            fst_->close();
#endif
    }

    // False: `error` says why. No file name: nothing to do.
    bool open(Top* top, Kernel* kernel, const BoardOptions& opt, std::string* error)
    {
        if (opt.wave.empty())
            return true;
#ifdef VSIM_TRACE
        Verilated::traceEverOn(true);
        fst_.reset(new VerilatedFstC());
        top->trace(fst_.get(), 99);
        fst_->open(opt.wave.c_str());

        VerilatedFstC* w = fst_.get();
        ps_t from = (ps_t)(opt.wave_from_ms * 1e9);
        ps_t to = opt.wave_len_ms > 0 ? from + (ps_t)(opt.wave_len_ms * 1e9) : ~(ps_t)0;
        kernel->set_dump([w, from, to](ps_t now) {
            if (now >= from && now <= to)
                w->dump(now);
        });
        return true;
#else
        (void)top;
        (void)kernel;
        *error = "waveform dump needs a daemon built with -DVSIM_TRACE=ON";
        return false;
#endif
    }

private:
#ifdef VSIM_TRACE
    std::unique_ptr<VerilatedFstC> fst_;
#endif
};

}

#endif
