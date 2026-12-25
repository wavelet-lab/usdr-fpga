// SPDX-License-Identifier: MIT
//
// ULPI 1.1 PHY (USB3320 class, peripheral side) with a high and full speed
// USB wire model. The gateware talks to it over the ULPI pins; the USB host model
// (usb_host.h) puts packets on the wire and takes the packets of the device
// off it.
//
// ULPI side, one step per 60 MHz clock:
//   * TXCMD: accepted with nxt in a cycle in which it is on the bus; every
//     following cycle with nxt = 1 consumes the byte on the bus. stp ends the
//     transfer.
//   * Register write: TXCMD(10aaaaaa), data, stp.
//   * RX: dir rise is a turnaround cycle (nxt = 1: RxActive), then nxt = 0 is
//     an RXCMD and nxt = 1 a USB data byte; dir fall is a turnaround.
//   * Function Control Reset: dir high for a while.
//
// Wire side: high speed, 480 Mb/s, so 8 bit times (bt) per clock cycle. A
// packet is SYNC (32 bt) + PID..CRC with bit stuffing + EOP (8 bt, SOF 40).
//   host -> device: a byte reaches the link rx_lat cycles after it is complete
//     on the wire; RxActive drops rx_end cycles after the EOP.
//   device -> host: SYNC starts tx_start cycles after the TXCMD is accepted;
//     nxt is paced at the wire rate (a cycle is lost per 8 stuffed bits).
// Before the high speed handshake the host drives the line state (SE0, chirp
// J / K) directly.
//
// Full speed (XcvrSelect = 01, 12 Mb/s): a bit lasts 40 bt, 5 clock cycles. A
// packet is SYNC (8 bits) + PID..CRC with bit stuffing + EOP (SE0 for 2 bits,
// J for 1). Times are still counted in high speed bit times.
//   host -> device: dir rises with the K of the SYNC and stays high for the
//     packet; between the bytes the bus carries RXCMDs with the line state
//     (J / K as on the wire, SE0 in the EOP). RxActive is set after the SYNC
//     and cleared fs_rx_end cycles after the start of the EOP, i.e. after the
//     SE0 -> J transition.
//   device -> host: SYNC starts fs_tx_start cycles after the TXCMD is
//     accepted; nxt takes a byte every 40 cycles (plus the stuffed bits). The
//     packet is still on the wire when stp ends it; the EOP is reported with
//     an SE0 and a J RXCMD.

#ifndef VSIM_USB_ULPI_PHY_H
#define VSIM_USB_ULPI_PHY_H

#include "../core/sim.h"

#include <cstdint>
#include <vector>

namespace vsim {

struct UlpiPins {
    uint8_t* link_do;       // link -> PHY data
    uint8_t* link_doe;      // link drives the bus
    uint8_t* stp;
    uint8_t* dir;
    uint8_t* nxt;
    uint8_t* di;            // PHY -> link data

    UlpiPins() : link_do(nullptr), link_doe(nullptr), stp(nullptr), dir(nullptr), nxt(nullptr), di(nullptr) {}
};

struct UlpiConfig {
    unsigned reset_cycles;  // dir high after power on / Function Control Reset
    unsigned rx_lat;        // byte complete on the wire -> on ULPI, cycles
    unsigned rx_end;        // EOP end on the wire -> RxActive = 0 RXCMD, cycles
    unsigned tx_start;      // TXCMD accepted -> SYNC starts on the wire, cycles

    // Full speed (ULPI 1.1 table of the PHY pipeline delays)
    unsigned fs_rx_cmd;     // line state change -> RXCMD, cycles (4)
    unsigned fs_rx_lat;     // byte complete on the wire -> on ULPI, cycles
    unsigned fs_rx_end;     // start of the EOP -> RxActive = 0 RXCMD, cycles (17..18)
    unsigned fs_tx_start;   // TXCMD accepted -> SYNC starts on the wire, cycles (6..10)

    UlpiConfig() : reset_cycles(40), rx_lat(4), rx_end(4), tx_start(2),
                   fs_rx_cmd(4), fs_rx_lat(4), fs_rx_end(17), fs_tx_start(8) {}
};

// What crossed the ULPI pins, counted per packet. Direction 0: host -> device
// (packets the PHY gave to the link), 1: device -> host (packets the link
// transmitted).
struct UlpiWireStats {
    enum { HOST = 0, DEV = 1 };

    uint64_t pid[2][16];        // packets by PID (low nibble of the first byte)
    uint64_t payload[2];        // bytes of the DATA packets, without PID and CRC
    uint64_t bad_pid[2];        // PID check field does not match
    uint64_t bad_crc5[2];       // token / SOF
    uint64_t bad_crc16[2];      // DATA
    uint64_t bad_len[2];        // token not 3 bytes, handshake not 1, DATA below 3
    uint64_t aborted;           // device packets the link ended with stp + FFh

    uint64_t total(int dir) const
    {
        uint64_t n = 0;
        for (unsigned i = 0; i < 16; i++)
            n += pid[dir][i];
        return n;
    }
};

class UlpiPhy : public Component {
public:
    enum Line { LINE_SE0 = 0, LINE_J = 1, LINE_K = 2 };

    UlpiPhy(const UlpiPins& pins, const UlpiConfig& cfg = UlpiConfig());

    void sample() override;
    void drive() override;
    void reset() override;

    // --- host side of the wire
    int64_t cycle() const { return cyc_; }
    int64_t now_bt() const { return cyc_ * 8; }
    int64_t wire_free_bt() const { return wire_free_bt_; }

    void set_attached(bool on) { attached_ = on; }
    void set_host_line(Line l) { host_line_ = l; }

    // Puts a packet (PID byte first) on the wire now, in high or full speed.
    // Start and end (of the EOP) in bit times. A lost packet takes its time
    // on the wire but never reaches the device (and is not counted).
    void host_commit(const uint8_t* pkt, unsigned n, int64_t* s_bt, int64_t* e_bt, bool full_speed = false,
                     bool lost = false);

    // Device packets: counted when the TXCMD is accepted and when stp ends it
    unsigned dev_tx_count() const { return dev_tx_count_; }
    unsigned dev_pkt_count() const { return dev_pkt_count_; }
    const std::vector<uint8_t>& dev_packet() const { return dpkt_; }
    int64_t dev_tx_start_bt() const { return dtx_start_bt_; }
    int64_t dev_packet_end_bt() const { return dpkt_end_bt_; }

    // Device chirp K and transceiver state
    bool    dev_chirp() const { return r_.dev_chirp; }
    uint8_t func_ctrl() const { return r_.func_reg; }
    bool    high_speed() const { return r_.func_reg == 0x40; }
    bool    full_speed() const { return r_.func_reg == 0x45; }

    unsigned errors() const { return errors_; }
    const UlpiWireStats& wire_stats() const { return ws_; }

private:
    enum State { M_POR, M_IDLE, M_LSBURST, M_HRX, M_DROP, M_TX, M_FSEOP, M_REGW, M_RESET };

    // Registers: next state is computed from the values before the clock edge
    struct Reg {
        bool    dir, nxt, dir_d;
        uint8_t di;
        State   m;
        unsigned cnt;
        bool    cmd_done;
        uint8_t txcmd;
        unsigned rxi;
        bool    regw_data_seen;
        uint8_t regw_data;
        uint8_t func_reg, otg_reg;
        uint8_t ls_rep;
        bool    dev_chirp;
        bool    first_stp_ok;
    };

    struct HostPkt {
        std::vector<uint8_t> data;
        std::vector<int64_t> avail;     // cycle a byte may go to the link
        int64_t start_cyc;
        int64_t end_cyc;

        // Full speed
        bool    fs;
        int64_t s_bt;                   // start of the SYNC
        int64_t se0_bt;                 // start of the EOP
        int64_t act_cyc;                // RxActive from this cycle
        std::vector<uint8_t> lv;        // line state of every bit on the wire
    };

    uint8_t line_state(const Reg& q) const;
    uint8_t fs_line(const HostPkt& h, int64_t cyc) const;
    void    tx_byte_bits(uint8_t b);
    void    err(const char* msg);
    void    account(int dir, const uint8_t* pkt, size_t n, bool aborted = false);
    uint8_t garbage();

    UlpiPins   p_;
    UlpiConfig cfg_;
    Reg        r_;
    int64_t    cyc_;
    unsigned   errors_;
    UlpiWireStats ws_;

    bool       attached_;
    Line       host_line_;

    int64_t    wire_free_bt_;
    std::vector<HostPkt> hq_;           // ring of host packets
    unsigned   hq_wr_, hq_rd_;
    unsigned   hslot_;

    std::vector<uint8_t> dbuf_;         // device packet being transmitted
    std::vector<uint8_t> dpkt_;         // last complete device packet
    int64_t    dtx_start_bt_, dpkt_end_bt_;
    unsigned   dev_tx_count_, dev_pkt_count_;
    bool       tx_chirp_;
    bool       tx_fs_;                  // device packet in full speed
    int64_t    tx_start_cyc_;           // its SYNC starts in this cycle
    int64_t    eop_se0_cyc_, eop_j_cyc_;    // RXCMDs for its EOP
    int        tx_bits_, tx_ones_, tx_acc_;
    uint32_t   rnd_;
};

}

#endif
