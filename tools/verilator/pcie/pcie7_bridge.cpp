// SPDX-License-Identifier: MIT

#include "pcie7_bridge.h"
#include "../core/log.h"

#include <cstring>

namespace vsim {

static unsigned size_code(unsigned bytes)
{
    unsigned code = 0;
    while ((128u << code) < bytes && code < 5)
        code++;
    return code;
}

Pcie7Bridge::Pcie7Bridge(const Pcie7Pins& pins, HostMemory* mem, TlpLog* log)
    : pins_(pins)
    , mem_(mem)
    , log_(log)
    , listener_(nullptr)
    , kernel_(nullptr)
{
    memset(&stats_, 0, sizeof(stats_));
    cycle_ = 0;
    reset();
}

void Pcie7Bridge::configure(const Pcie7Config& cfg)
{
    cfg_ = cfg;
    cfg_.max_payload = 128u << size_code(cfg.max_payload);
    cfg_.max_read_req = 128u << size_code(cfg.max_read_req);

    *pins_.cfg_completer_id = cfg_.completer_id;
    *pins_.cfg_max_payload_size = size_code(cfg_.max_payload);
    *pins_.cfg_max_read_req_size = size_code(cfg_.max_read_req);
    *pins_.cfg_interrupt_msienable = 1;
    *pins_.cfg_interrupt_mmenable = 0;      // one MSI vector, as the kernel driver allocates
}

void Pcie7Bridge::reset()
{
    outq_.clear();
    out_valid_ = false;
    out_beat_ = 0;
    out_first_cycle_ = 0;
    host_next_ = 0;
    in_tlp_.dw.clear();
    in_first_cycle_ = 0;
    in_ready_ = false;
    in_ready_next_ = true;
    lfsr_ = 0xace1u;
    msi_pending_.clear();
    msi_cnt_ = 0;
    msi_rdy_ = false;
    msi_rdy_next_ = false;
    for (PendingRead& p : pending_) {
        p.active = false;
        p.data.clear();
    }

    *pins_.rx_tvalid = 0;
    *pins_.rx_tlast = 0;
    *pins_.rx_tkeep = 0;
    *pins_.rx_tdata = 0;
    *pins_.rx_bar0_hit = 0;
    *pins_.tx_tready = 0;
    *pins_.cfg_interrupt_rdy = 0;
}

bool Pcie7Bridge::idle() const
{
    return outq_.empty() && !out_valid_ && in_tlp_.dw.empty() && msi_pending_.empty();
}

void Pcie7Bridge::queue(const Tlp& tlp, bool bar0, uint64_t not_before)
{
    outq_.push_back(OutTlp{ tlp, bar0, not_before });
}

void Pcie7Bridge::mem_write(uint32_t addr, const uint32_t* mem_dw, unsigned n)
{
    std::vector<uint32_t> wire(n);
    for (unsigned i = 0; i < n; i++)
        wire[i] = tlp_bswap32(mem_dw[i]);

    stats_.host_wr++;
    queue(Tlp::mem_write32(cfg_.host_id, addr, wire.data(), n), true, 0);
}

void Pcie7Bridge::mem_read(uint32_t addr, unsigned n, uint8_t tag)
{
    PendingRead& p = pending_[tag];
    if (p.active)
        VWARN("PCIE", "host read tag %02x reused before its completion", tag);

    p.active = true;
    p.n = n;
    p.data.clear();

    stats_.host_rd++;
    queue(Tlp::mem_read32(cfg_.host_id, tag, addr, n), true, 0);
}

void Pcie7Bridge::sample()
{
    cycle_++;

    // core -> application: the beat on the wires was taken
    if (out_valid_ && *pins_.rx_tready) {
        const OutTlp& o = outq_.front();
        unsigned beats = (unsigned)((o.tlp.dw.size() + 1) / 2);

        if (out_beat_ == 0)
            out_first_cycle_ = cycle_;

        if (++out_beat_ == beats) {
            if (log_)
                log_->record("H>D", out_first_cycle_, cycle_, now(), o.tlp);
            if (o.bar0)
                host_next_ = cycle_ + cfg_.host_gap;
            outq_.pop_front();
            out_beat_ = 0;
        }
    }
    // A TLP on the wires is never withdrawn; a new one starts when its time has come
    out_valid_ = !outq_.empty() &&
                 (out_beat_ != 0 || (outq_.front().not_before <= cycle_ &&
                                     (!outq_.front().bar0 || host_next_ <= cycle_)));

    // application -> core
    if (*pins_.tx_tvalid && in_ready_) {
        uint64_t d = *pins_.tx_tdata;
        uint8_t keep = *pins_.tx_tkeep;

        if (in_tlp_.dw.empty())
            in_first_cycle_ = cycle_;

        in_tlp_.dw.push_back((uint32_t)d);
        if (keep & 2)
            in_tlp_.dw.push_back((uint32_t)(d >> 32));

        if (*pins_.tx_tlast) {
            if (log_)
                log_->record("D>H", in_first_cycle_, cycle_, now(), in_tlp_);
            handle_device_tlp(in_tlp_);
            in_tlp_.dw.clear();
        }
    }

    if (cfg_.tx_stall_permille) {
        lfsr_ = lfsr_ * 1664525u + 1013904223u;
        in_ready_next_ = ((lfsr_ >> 16) % 1000) >= cfg_.tx_stall_permille;
    } else {
        in_ready_next_ = true;
    }

    // MSI request port
    if (msi_rdy_ && *pins_.cfg_interrupt) {
        unsigned vec = *pins_.cfg_interrupt_di;
        stats_.msi++;
        if (log_)
            log_->note(cycle_, now(), "MSI    vector=%u", vec);
        msi_pending_.emplace_back(cycle_ + cfg_.irq_latency, vec);
        msi_rdy_next_ = false;
        msi_cnt_ = 0;
    } else if (*pins_.cfg_interrupt && !msi_rdy_) {
        if (++msi_cnt_ >= cfg_.msi_delay)
            msi_rdy_next_ = true;
    } else {
        msi_rdy_next_ = false;
        msi_cnt_ = 0;
    }

    while (!msi_pending_.empty() && msi_pending_.front().first <= cycle_) {
        if (listener_)
            listener_->on_msi(msi_pending_.front().second);
        msi_pending_.pop_front();
    }
}

void Pcie7Bridge::drive()
{
    if (out_valid_) {
        const OutTlp& o = outq_.front();
        size_t n = o.tlp.dw.size();
        size_t i = (size_t)out_beat_ * 2;
        bool two = (i + 1 < n);

        *pins_.rx_tdata = (uint64_t)o.tlp.dw[i] | (two ? ((uint64_t)o.tlp.dw[i + 1] << 32) : 0);
        *pins_.rx_tkeep = two ? 3 : 1;
        *pins_.rx_tlast = (i + 2 >= n);
        *pins_.rx_bar0_hit = o.bar0;
        *pins_.rx_tvalid = 1;
    } else {
        *pins_.rx_tvalid = 0;
        *pins_.rx_tlast = 0;
    }

    in_ready_ = in_ready_next_;
    *pins_.tx_tready = in_ready_;

    msi_rdy_ = msi_rdy_next_;
    *pins_.cfg_interrupt_rdy = msi_rdy_;
}

void Pcie7Bridge::handle_device_tlp(const Tlp& tlp)
{
    if (tlp.dw.size() < 3) {
        VERR("PCIE", "runt TLP from the device, %zu DW", tlp.dw.size());
        stats_.errors++;
        return;
    }

    switch (tlp.fmt_type()) {
    case TLP_CPL:
    case TLP_CPLD:
        host_completion(tlp);
        break;
    case TLP_MWR32:
    case TLP_MWR64:
        device_write(tlp);
        break;
    case TLP_MRD32:
    case TLP_MRD64:
        device_read(tlp);
        break;
    default:
        VERR("PCIE", "unsupported TLP from the device: %08x %08x %08x", tlp.dw[0], tlp.dw[1], tlp.dw[2]);
        stats_.errors++;
        break;
    }
}

void Pcie7Bridge::host_completion(const Tlp& tlp)
{
    uint8_t tag = tlp.cpl_tag();
    PendingRead& p = pending_[tag];

    stats_.cpl_to_host++;

    if (!p.active) {
        VERR("PCIE", "completion with tag %02x, but no read is pending for it", tag);
        stats_.errors++;
        return;
    }

    if (tlp.cpl_status() != 0 || !tlp.has_data()) {
        p.active = false;
        if (listener_)
            listener_->on_read_done(tag, nullptr, 0, false);
        return;
    }

    if (tlp.payload_dws() != tlp.length_dw()) {
        VERR("PCIE", "CplD tag %02x: Length %u, but %u payload DWs", tag, tlp.length_dw(), tlp.payload_dws());
        stats_.errors++;
    }

    for (unsigned i = 0; i < tlp.payload_dws(); i++)
        p.data.push_back(tlp_bswap32(tlp.payload()[i]));

    if (p.data.size() >= p.n) {
        p.active = false;
        if (listener_)
            listener_->on_read_done(tag, p.data.data(), p.n, true);
    }
}

void Pcie7Bridge::device_write(const Tlp& tlp)
{
    unsigned n = tlp.length_dw();

    if (tlp.dw.size() < tlp.hdr_dws() || tlp.payload_dws() != n) {
        VERR("PCIE", "MemWr to %08llx: Length %u, but %u payload DWs",
             (unsigned long long)tlp.address(), n, tlp.payload_dws());
        stats_.errors++;
        n = tlp.payload_dws() < n ? tlp.payload_dws() : n;
        if (n == 0)
            return;
    }
    if (n * 4 > cfg_.max_payload) {
        VERR("PCIE", "MemWr to %08llx: %u bytes exceed Max_Payload_Size %u",
             (unsigned long long)tlp.address(), n * 4, cfg_.max_payload);
        stats_.errors++;
    }

    std::vector<uint32_t> img(n);
    for (unsigned i = 0; i < n; i++)
        img[i] = tlp_bswap32(tlp.payload()[i]);

    unsigned off = 0;
    unsigned bytes = tlp_be_bytes(n, tlp.first_be(), tlp.last_be(), &off);
    uint64_t addr = tlp.address();

    stats_.dev_wr++;
    stats_.dev_wr_bytes += bytes;

    if (!mem_->write(addr + off, (const uint8_t*)img.data() + off, bytes)) {
        VERR("PCIE", "device MemWr to %08llx (%u bytes): memory is not granted for device write",
             (unsigned long long)addr, bytes);
        stats_.errors++;
    }
}

void Pcie7Bridge::device_read(const Tlp& tlp)
{
    if (tlp.dw.size() < tlp.hdr_dws()) {
        VERR("PCIE", "runt MemRd from the device");
        stats_.errors++;
        return;
    }

    unsigned n = tlp.length_dw();
    uint64_t addr = tlp.address();
    unsigned off = 0;
    unsigned total = tlp_be_bytes(n, tlp.first_be(), tlp.last_be(), &off);
    uint64_t when = cycle_ + cfg_.cpl_delay;

    stats_.dev_rd++;
    stats_.dev_rd_bytes += total;

    if (n * 4 > cfg_.max_read_req) {
        VERR("PCIE", "MemRd of %08llx: %u bytes exceed Max_Read_Request_Size %u",
             (unsigned long long)addr, n * 4, cfg_.max_read_req);
        stats_.errors++;
    }
    if ((addr & 0xfff) + n * 4 > 0x1000) {
        VERR("PCIE", "MemRd of %08llx, %u DW crosses a 4 KiB boundary", (unsigned long long)addr, n);
        stats_.errors++;
    }

    std::vector<uint32_t> img(n);
    if (!mem_->read(addr, img.data(), n * 4)) {
        VERR("PCIE", "device MemRd of %08llx (%u bytes): memory is not granted for device read",
             (unsigned long long)addr, n * 4);
        stats_.errors++;

        // Unsupported Request, no data
        stats_.cpl_to_dev++;
        queue(Tlp::completion(cfg_.host_id, tlp.requester_id(), tlp.tag(), 1, total, (addr + off) & 0x7f,
                              nullptr, 0), false, when);
        return;
    }

    std::vector<uint32_t> wire(n);
    for (unsigned i = 0; i < n; i++)
        wire[i] = tlp_bswap32(img[i]);

    // Split at Max_Payload_Size aligned addresses (a multiple of the RCB)
    unsigned done_dw = 0;
    while (done_dw < n) {
        uint64_t a = addr + done_dw * 4;
        unsigned room = (unsigned)(cfg_.max_payload - (a & (cfg_.max_payload - 1))) / 4;
        unsigned cnt = (n - done_dw < room) ? n - done_dw : room;

        unsigned before = done_dw ? done_dw * 4 - off : 0;
        unsigned lower = (unsigned)((done_dw ? a : a + off) & 0x7f);

        stats_.cpl_to_dev++;
        queue(Tlp::completion(cfg_.host_id, tlp.requester_id(), tlp.tag(), 0, total - before, lower,
                              wire.data() + done_dw, cnt), false, when);
        done_dw += cnt;
    }
}

}
