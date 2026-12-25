// SPDX-License-Identifier: MIT

#include "ulpi_phy.h"
#include "usb_pkt.h"
#include "../core/log.h"

#include <cstring>
#include <limits>

namespace vsim {

static const unsigned HOST_QUEUE = 4;
static const int64_t  WIRE_BUSY = std::numeric_limits<int64_t>::max();
static const int64_t  FS_BIT = 40;      // a full speed bit in high speed bit times
static const int64_t  FS_BIT_CYC = 5;   // and in clock cycles

static inline uint8_t rxcmd(unsigned ev, unsigned ls)
{
    return (uint8_t)(0x40 | (ev << 4) | 0x0c | ls);
}

static inline int64_t cdiv8(int64_t v)
{
    return (v + 7) / 8;
}

UlpiPhy::UlpiPhy(const UlpiPins& pins, const UlpiConfig& cfg)
    : p_(pins)
    , cfg_(cfg)
    , hq_(HOST_QUEUE)
{
    reset();
}

void UlpiPhy::reset()
{
    r_ = Reg();
    r_.dir = true;
    r_.dir_d = true;
    r_.m = M_POR;
    r_.func_reg = 0x41;
    r_.otg_reg = 0x06;
    r_.ls_rep = 3;
    r_.first_stp_ok = true;

    cyc_ = 0;
    errors_ = 0;
    memset(&ws_, 0, sizeof(ws_));
    attached_ = false;
    host_line_ = LINE_SE0;
    wire_free_bt_ = 0;
    hq_wr_ = hq_rd_ = 0;
    hslot_ = 0;
    dbuf_.clear();
    dpkt_.clear();
    dtx_start_bt_ = dpkt_end_bt_ = 0;
    dev_tx_count_ = dev_pkt_count_ = 0;
    tx_chirp_ = false;
    tx_fs_ = false;
    tx_start_cyc_ = 0;
    eop_se0_cyc_ = eop_j_cyc_ = 0;
    tx_bits_ = tx_ones_ = tx_acc_ = 0;
    rnd_ = 1;
}

void UlpiPhy::err(const char* msg)
{
    errors_++;
    if (errors_ <= 20)
        VWARN("ULPI", "cycle %lld: %s%s", (long long)cyc_, msg, errors_ == 20 ? " (further errors not shown)" : "");
}

// Statistics of a complete packet (PID byte first)
void UlpiPhy::account(int dir, const uint8_t* pkt, size_t n, bool aborted)
{
    if (n == 0)
        return;

    unsigned pid = pkt[0] & 0x0f;
    ws_.pid[dir][pid]++;
    if (aborted) {
        ws_.aborted++;
        return;                         // sent broken on purpose: no CRC to look at
    }
    if ((pkt[0] >> 4) != (~pid & 0x0fu)) {
        ws_.bad_pid[dir]++;
        return;
    }

    switch (pid) {
    case PID_OUT: case PID_IN: case PID_SOF: case PID_SETUP: case PID_PING:
        if (n != 3)
            ws_.bad_len[dir]++;
        else if (usb_crc5(pkt[1] | ((pkt[2] & 7u) << 8)) != (unsigned)(pkt[2] >> 3))
            ws_.bad_crc5[dir]++;
        break;

    case PID_DATA0: case PID_DATA1: case PID_DATA2: case PID_MDATA:
        if (n < 3) {
            ws_.bad_len[dir]++;
        } else {
            if (usb_crc16(pkt + 1, n - 3) != (uint16_t)(pkt[n - 2] | (pkt[n - 1] << 8)))
                ws_.bad_crc16[dir]++;
            ws_.payload[dir] += n - 3;
        }
        break;

    case PID_ACK: case PID_NAK: case PID_STALL: case PID_NYET:
        if (n != 1)
            ws_.bad_len[dir]++;
        break;

    default:
        break;
    }
}

uint8_t UlpiPhy::garbage()
{
    rnd_ = rnd_ * 1103515245u + 12345u;
    return (uint8_t)(rnd_ >> 8);
}

// RXCMD line state. In high speed the PHY reports squelch (00) / activity (01).
uint8_t UlpiPhy::line_state(const Reg& q) const
{
    Line eff = q.dev_chirp ? LINE_K : (attached_ ? host_line_ : LINE_J);
    bool hs_rx = (q.func_reg & 3) == 0 && ((q.func_reg >> 3) & 3) != 2;

    if (hs_rx)
        return eff == LINE_SE0 ? 0 : 1;
    switch (eff) {
    case LINE_SE0: return 0;
    case LINE_K:   return 2;
    default:       return 1;
    }
}

// Line state a full speed host packet gives in the RXCMD of a cycle
uint8_t UlpiPhy::fs_line(const HostPkt& h, int64_t cyc) const
{
    int64_t t = (cyc - cfg_.fs_rx_cmd) * 8;
    if (t < h.s_bt)
        return 1;                       // idle: J
    size_t bit = (size_t)((t - h.s_bt) / FS_BIT);
    if (bit < h.lv.size())
        return h.lv[bit];
    return t < h.se0_bt + 2 * FS_BIT ? 0 : 1;
}

void UlpiPhy::tx_byte_bits(uint8_t b)
{
    int st = 0;
    for (unsigned k = 0; k < 8; k++) {
        tx_bits_++;
        if ((b >> k) & 1) {
            if (++tx_ones_ == 6) {
                tx_bits_++;
                tx_ones_ = 0;
                st++;
            }
        } else {
            tx_ones_ = 0;
        }
    }
    tx_acc_ += st;
}

void UlpiPhy::host_commit(const uint8_t* pkt, unsigned n, int64_t* s_bt, int64_t* e_bt, bool full_speed, bool lost)
{
    int64_t s = cyc_ * 8;

    if (s < wire_free_bt_)
        err("host packet overlaps the previous packet on the wire");
    if (!lost && hq_wr_ - hq_rd_ >= HOST_QUEUE)
        err("host packet queue overflow");

    if (!lost)
        account(UlpiWireStats::HOST, pkt, n);

    // A lost packet only occupies the wire: it is not queued for the link
    HostPkt scratch;
    HostPkt& h = lost ? scratch : hq_[hq_wr_ % HOST_QUEUE];
    h.data.assign(pkt, pkt + n);
    h.avail.resize(n);
    h.fs = full_speed;

    if (full_speed) {
        // NRZI: a 0 toggles the line, a 1 keeps it. SYNC is KJKJKJKK.
        uint8_t lvl = 1;
        h.lv.clear();
        auto put = [&](bool one) {
            if (!one)
                lvl ^= 3;
            h.lv.push_back(lvl);
        };
        for (unsigned k = 0; k < 7; k++)
            put(false);
        put(true);

        int run = 1;
        for (unsigned i = 0; i < n; i++) {
            for (unsigned k = 0; k < 8; k++) {
                bool one = (pkt[i] >> k) & 1;
                put(one);
                if (one && ++run == 6) {
                    put(false);
                    run = 0;
                } else if (!one) {
                    run = 0;
                }
            }
            h.avail[i] = cdiv8(s + (int64_t)h.lv.size() * FS_BIT) + cfg_.fs_rx_lat;
        }

        h.s_bt = s;
        h.se0_bt = s + (int64_t)h.lv.size() * FS_BIT;
        int64_t e = h.se0_bt + 3 * FS_BIT;          // SE0, SE0, J

        h.start_cyc = cdiv8(s) + cfg_.fs_rx_cmd - 1;
        h.act_cyc = cdiv8(s + 8 * FS_BIT) + 2;
        h.end_cyc = cdiv8(h.se0_bt) + cfg_.fs_rx_end;
        wire_free_bt_ = e;
        if (!lost)
            hq_wr_++;

        *s_bt = s;
        *e_bt = e;
        return;
    }

    int ones = 1;       // the run starts with the last SYNC bit
    int bits = 0;
    for (unsigned i = 0; i < n; i++) {
        for (unsigned k = 0; k < 8; k++) {
            bits++;
            if ((pkt[i] >> k) & 1) {
                if (++ones == 6) {
                    bits++;
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
        h.avail[i] = cdiv8(s + 32 + bits) + cfg_.rx_lat;
    }

    bool sof = n > 0 && (pkt[0] & 0x0f) == 0x05;
    int64_t e = s + 32 + bits + (sof ? 40 : 8);

    h.start_cyc = cdiv8(s + 32) + cfg_.rx_lat - 1;
    h.end_cyc = cdiv8(e) + cfg_.rx_end;
    wire_free_bt_ = e;
    if (!lost)
        hq_wr_++;

    *s_bt = s;
    *e_bt = e;
}

void UlpiPhy::sample()
{
    const uint8_t link_do = *p_.link_do;
    const bool    link_doe = *p_.link_doe & 1;
    const bool    stp = *p_.stp & 1;

    const Reg q = r_;
    Reg& n = r_;

    const int64_t j = cyc_ + 1;         // the cycle the new outputs belong to
    const uint8_t ls_now = line_state(q);
    const bool    bus_valid = !q.dir && !q.dir_d;   // link owns the bus, not a turnaround
    const unsigned opmode = (q.func_reg >> 3) & 3;

    n.dir_d = q.dir;

    if (q.dir && link_doe)
        err("link drives the bus while dir = 1");

    switch (q.m) {
    case M_POR:
    case M_RESET:
        n.di = rxcmd(0, ls_now);
        if (q.cnt == cfg_.reset_cycles) {
            n.dir = false;
            n.nxt = false;
            n.di = garbage();
            n.cnt = 0;
            n.m = M_IDLE;
            n.ls_rep = 3;
        } else {
            n.cnt = q.cnt + 1;
        }
        break;

    case M_IDLE:
        n.nxt = false;
        if (stp && !q.first_stp_ok && bus_valid)
            err("stp while no transfer is in progress");
        if (bus_valid && !stp)
            n.first_stp_ok = false;

        if (hq_rd_ != hq_wr_ && j >= hq_[hq_rd_ % HOST_QUEUE].start_cyc) {
            // A packet from the host: RX has priority over a TXCMD on the bus
            hslot_ = hq_rd_ % HOST_QUEUE;
            n.rxi = 0;
            n.dir = true;
            // Turnaround, in high speed with RxActive. In full speed the PHY
            // first reports the K of the SYNC.
            n.nxt = !hq_[hslot_].fs;
            n.di = garbage();
            n.m = M_HRX;
        } else if (bus_valid && (link_do & 0xc0) != 0 && !stp) {
            if ((link_do & 0xc0) == 0xc0)
                err("register read TXCMD (not supported by the PHY model)");
            n.txcmd = link_do;
            n.cmd_done = false;
            n.nxt = true;
            n.m = (link_do & 0xc0) == 0x80 ? M_REGW : M_TX;
            if ((link_do & 0xc0) == 0x40) {
                if ((link_do & 0x0f) == 0 && opmode != 2)
                    err("NOPID transmit outside chirp OpMode");
                if (link_do & 0x30)
                    err("TXCMD transmit with extended PID bits set");
            }
        } else if (ls_now != q.ls_rep && (!bus_valid || link_do == 0 || q.dir_d)) {
            n.dir = true;
            n.nxt = false;
            n.di = garbage();
            n.m = M_LSBURST;
        }
        break;

    case M_LSBURST:
        n.nxt = false;
        n.di = rxcmd(0, ls_now);
        n.ls_rep = ls_now;
        n.m = M_DROP;
        break;

    case M_HRX: {
        const HostPkt& h = hq_[hslot_];
        if (q.rxi < h.data.size() && j >= h.avail[q.rxi]) {
            n.nxt = true;
            n.di = h.data[q.rxi];
            n.rxi = q.rxi + 1;
        } else if (q.rxi >= h.data.size() && j >= h.end_cyc) {
            uint8_t ls = h.fs ? fs_line(h, j) : ls_now;
            n.nxt = false;
            n.di = rxcmd(0, ls);
            n.ls_rep = ls;
            hq_rd_++;
            n.m = M_DROP;
        } else if (h.fs) {
            // RXCMD with the line state of the wire: J / K, SE0 in the EOP
            n.nxt = false;
            n.di = rxcmd(j >= h.act_cyc ? 1 : 0, fs_line(h, j));
        } else {
            // RxActive; as on the USB3320 the line state stays "squelch" in a packet
            n.nxt = false;
            n.di = rxcmd(1, ls_now);
        }
        break;
    }

    case M_DROP:
        n.dir = false;
        n.nxt = false;
        n.di = garbage();
        n.m = M_IDLE;
        break;

    case M_TX:
        // nxt in the cycle that just ended consumed the byte on the bus
        if (stp) {
            if (!q.cmd_done)
                err("stp before the TXCMD was accepted");
            if (link_do != 0x00 && link_do != 0xff)
                err("stp with data other than 00h / FFh");
            n.nxt = false;
            n.m = M_IDLE;
            if (tx_chirp_) {
                n.dev_chirp = false;
            } else if (q.cmd_done) {
                if (link_do == 0xff)
                    err("device packet aborted (stp + FFh)");
                dpkt_ = dbuf_;
                account(UlpiWireStats::DEV, dpkt_.data(), dpkt_.size(), link_do == 0xff);
                if (tx_fs_) {
                    // The last byte and the EOP are still to go out
                    int64_t se0 = dtx_start_bt_ + (8 + tx_bits_) * FS_BIT;
                    dpkt_end_bt_ = se0 + 3 * FS_BIT;
                    eop_se0_cyc_ = cdiv8(se0) + cfg_.fs_rx_cmd;
                    eop_j_cyc_ = cdiv8(se0 + 2 * FS_BIT) + cfg_.fs_rx_cmd;
                    n.m = M_FSEOP;
                } else {
                    dpkt_end_bt_ = dtx_start_bt_ + 32 + tx_bits_ + 8;
                }
                wire_free_bt_ = dpkt_end_bt_;
                dev_pkt_count_++;
            }
        } else {
            bool cmd_done = q.cmd_done;
            if (q.nxt) {
                if (!q.cmd_done) {
                    n.cmd_done = true;
                    tx_chirp_ = (q.txcmd == 0x40 && opmode == 2);
                    tx_fs_ = !tx_chirp_ && (q.func_reg & 3) == 1;
                    tx_bits_ = 0;
                    tx_ones_ = 1;
                    tx_acc_ = 0;
                    if (tx_chirp_) {
                        n.dev_chirp = true;
                    } else {
                        uint8_t pid = q.txcmd & 0x0f;
                        dbuf_.clear();
                        dbuf_.push_back((uint8_t)(((~pid & 0x0f) << 4) | pid));
                        tx_byte_bits(dbuf_[0]);
                        tx_start_cyc_ = cyc_ + (tx_fs_ ? cfg_.fs_tx_start : cfg_.tx_start);
                        dtx_start_bt_ = tx_start_cyc_ * 8;
                        if ((q.func_reg & 3) > 1)
                            err("transmit with a low speed transceiver selected (not modelled)");
                        if (dtx_start_bt_ < wire_free_bt_)
                            err("device packet collides with a host packet on the wire");
                        wire_free_bt_ = WIRE_BUSY;
                        dev_tx_count_++;
                    }
                } else if (!tx_chirp_) {
                    if (dbuf_.size() < 2048)
                        dbuf_.push_back(link_do);
                    tx_byte_bits(link_do);
                } else if (link_do != 0) {
                    err("non-zero data during chirp");
                }
            } else if (q.cmd_done && tx_acc_ >= 8) {
                tx_acc_ -= 8;           // stuffed bits caught up: one byte slot lost
            }
            bool hs_tx = (q.func_reg & 3) == 0 && opmode == 0;
            if (tx_fs_ && n.cmd_done) {
                // The next byte is taken one bit before the wire needs it
                n.nxt = j >= tx_start_cyc_ + FS_BIT_CYC * (8 + tx_bits_ - 1);
            } else {
                n.nxt = (hs_tx && !tx_chirp_ && cmd_done) ? (tx_acc_ < 8) : true;
            }
        }
        break;

    case M_FSEOP:
        // The end of a full speed device packet: nothing is accepted until
        // the EOP is out, which is reported as SE0 and then J
        n.nxt = false;
        if (!q.dir) {
            if (j >= eop_se0_cyc_ - 1) {
                n.dir = true;
                n.di = garbage();
            }
        } else if (j >= eop_j_cyc_) {
            n.di = rxcmd(0, 1);
            n.ls_rep = 1;
            n.m = M_DROP;
        } else {
            n.di = rxcmd(0, 0);
        }
        break;

    case M_REGW:
        if (q.nxt && !q.cmd_done) {
            n.cmd_done = true;
            n.nxt = true;
            n.regw_data_seen = false;
        } else if (q.nxt && q.cmd_done) {
            n.regw_data = link_do;
            n.regw_data_seen = true;
            n.nxt = false;
            if (stp)
                err("stp together with register data");
        } else if (q.regw_data_seen) {
            unsigned addr = q.txcmd & 0x3f;
            if (!stp)
                err("no stp after register write data");
            VDBG("ULPI", "reg[%02x] <= %02x", addr, q.regw_data);
            n.m = M_IDLE;
            if (addr == 0x04) {
                if (q.regw_data & 0x20) {
                    n.func_reg = 0x41;
                    n.otg_reg = 0x06;
                    n.dir = true;
                    n.nxt = false;
                    n.di = rxcmd(0, ls_now);
                    n.cnt = 0;
                    n.m = M_RESET;
                } else {
                    n.func_reg = q.regw_data;
                }
            } else if (addr == 0x0a) {
                n.otg_reg = q.regw_data;
            } else {
                err("write to a ULPI register the PHY model does not have");
            }
        }
        break;
    }

    cyc_++;
}

void UlpiPhy::drive()
{
    *p_.dir = r_.dir;
    *p_.nxt = r_.nxt;
    *p_.di = r_.di;
}

}
