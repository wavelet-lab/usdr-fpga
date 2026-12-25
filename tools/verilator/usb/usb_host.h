// SPDX-License-Identifier: MIT
//
// USB 2.0 host: the root port the simulated device is plugged into, in high
// speed or, on a port without USB 2.0 capability, in full speed. It does what
// a host controller and the bus do together:
//
//   * bus reset with the high speed handshake (device chirp K, host K-J
//     chirps). A full speed only port (set_high_speed(false)) does not answer
//     the chirp, and the device falls back to full speed; so does a device
//     that never chirps;
//   * a start of frame packet every 125 us (full speed: every 1 ms);
//   * transfers (URBs) split into transactions: token, data, handshake with
//     CRCs, data toggles, NAK retries, PING flow control, three strikes on
//     timeouts. Full speed: no PING, packets of at most 64 bytes on bulk
//     and interrupt endpoints (a larger wMaxPacketSize is cut down, as the
//     Linux USB core does);
//   * scheduling: round robin over the endpoints that have work, interrupt
//     endpoints at their polling interval, nothing started that would not fit
//     before the next start of frame.
//
// Whoever owns the URBs (the USB/IP server, a self test) gives them to
// submit() and gets them back in the `done` callback.
//
// The host follows the control traffic it carries: endpoint types and packet
// sizes come from the configuration descriptor the device returns, the device
// address from SET_ADDRESS, toggles are reset on SET_CONFIGURATION,
// SET_INTERFACE and CLEAR_FEATURE(ENDPOINT_HALT).

#ifndef VSIM_USB_USB_HOST_H
#define VSIM_USB_USB_HOST_H

#include "ulpi_phy.h"

#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vsim {

struct UsbUrb {
    uint32_t id;                    // handle of the owner
    uint8_t  ep;                    // endpoint number
    bool     in;                    // direction of the data
    uint8_t  setup[8];              // control transfers only
    std::vector<uint8_t> data;      // OUT: payload; IN: what the device sent
    uint32_t length;                // IN: bytes asked for
    bool     zero_packet;           // OUT: end a multiple of the packet size with a ZLP
    int      status;                // 0 or -errno
    std::function<void(UsbUrb&)> done;

    // Host bookkeeping
    unsigned stage;
    size_t   pos;
    unsigned strikes;
    bool     cancelled;

    UsbUrb() : id(0), ep(0), in(false), setup{}, length(0), zero_packet(false), status(0),
               stage(0), pos(0), strikes(0), cancelled(false) {}
};

// Faults the host puts on the bus on purpose, each with a probability per
// packet (0: never). They test how the device takes a bad bus: it has to
// stay silent, and the host tries again.
struct UsbInject {
    double   token_loss;    // a token (SOF, SETUP, IN, OUT, PING) never reaches the device
    double   bad_crc;       // a token goes out with a wrong CRC5, a DATA packet with a wrong CRC16
    uint32_t seed;          // of the random sequence

    UsbInject() : token_loss(0), bad_crc(0), seed(1) {}
};

struct UsbHostStats {
    uint64_t sof;
    uint64_t txn;           // transactions with a device answer other than NAK
    uint64_t nak;
    uint64_t timeouts;
    uint64_t stalls;
    uint64_t bytes_in, bytes_out;
    uint64_t urbs;
    uint64_t errors;        // protocol violations of the device: the sum of the following
    uint64_t toggle;        //   DATA0 / DATA1 out of sequence
    uint64_t babble;        //   DATA packet longer than the packet size of the endpoint
    uint64_t timing;        //   answer outside the response window
    uint64_t bad_packet;    //   broken PID, bad CRC16, handshake with extra bytes
    uint64_t unexpected;    //   packet that does not belong to the transaction

    // Injected faults (UsbInject)
    uint64_t inj_lost, inj_lost_sof;        // tokens lost; of them SOF
    uint64_t inj_crc5, inj_crc5_sof;        // tokens with a broken CRC5; of them SOF
    uint64_t inj_crc16;                     // DATA packets with a broken CRC16
    uint64_t inj_txn;                       // transactions hit: each has to end in a timeout
    uint64_t inj_answered;                  // ... but the device answered (also in `unexpected`)
};

class UsbHost : public Component {
public:
    enum Link { LINK_OFF, LINK_RESET, LINK_UP, LINK_FAILED };

    explicit UsbHost(UlpiPhy* phy);
    ~UsbHost() override;

    void sample() override;
    void drive() override {}
    void reset() override;

    // false: the port has no USB 2.0 capability, it stays in full speed.
    // To be set before connect().
    void set_high_speed(bool on) { hs_capable_ = on; }

    // Fault injection; to be set before connect().
    void set_inject(const UsbInject& inj);

    // Bus reset and high speed handshake; link() tells how it went and
    // full_speed() at which speed the device runs.
    void connect();
    Link link() const;
    bool full_speed() const { return fs_; }

    void submit(std::unique_ptr<UsbUrb> urb);

    // True: the URB was pending; it is dropped without a `done` call.
    bool unlink(uint32_t id);

    // Drops every URB without a `done` call.
    void flush();

    unsigned address() const { return addr_; }
    unsigned pending() const;

    // Transaction log: one line per transaction with the bus time.
    bool open_log(const std::string& path, bool append = false);
    void set_time_source(const Kernel* k) { kernel_ = k; }

    const UsbHostStats& stats() const { return st_; }

    // The statistics as lines of text: packets on the ULPI pins by PID and
    // direction (UlpiWireStats), broken packets, transaction errors. Also
    // written at the end of the transaction log.
    std::vector<std::string> report() const;

private:
    enum EpType { EP_CONTROL = 0, EP_ISO = 1, EP_BULK = 2, EP_INT = 3 };

    struct Ep {
        uint8_t  num;
        bool     in;
        EpType   type;
        unsigned mps;
        int64_t  interval_bt;
        bool     toggle;
        bool     ping;
        int64_t  next_bt;
        uint64_t nak_run;           // NAKs since the last line in the log
        bool     mps_noted;         // the cut of the packet size was reported
        std::deque<std::unique_ptr<UsbUrb>> q;
    };

    enum LinkState { L_OFF, L_SETTLE, L_WAIT_K, L_IN_K, L_GAP, L_HOST_K, L_HOST_J, L_HS_WAIT, L_FS_SE0, L_FS_J, L_UP,
                     L_FAILED };
    enum XferState { X_IDLE, X_SEND, X_SENDING, X_RECV_WAIT, X_RECV_BUSY };
    enum TxnKind { T_NONE, T_SOF, T_IN, T_OUT, T_PING };
    enum Result { R_TIMEOUT, R_ACK, R_NAK, R_STALL, R_DATA, R_BAD, R_NYET, R_BABBLE };

    struct Txn {
        TxnKind  kind;
        Ep*      ep;
        uint8_t  tok;               // SETUP or OUT
        bool     tog;
        std::vector<uint8_t> out;
        unsigned step;
        int64_t  bits;              // worst case length on the wire
        bool     injected;          // a packet of it was lost or broken on purpose

        Txn() : kind(T_NONE), ep(nullptr), tok(0), tog(false), step(0), bits(0), injected(false) {}
    };

    // Bus timing of the speed in use, in high speed bit times
    struct Timing {
        int64_t frame;              // start of frame period
        int64_t ipd;                // between two host packets
        int64_t resp;               // device packet -> host handshake
        int64_t timeout;            // host packet -> device answer
        int64_t dev_min, dev_max;   // answer of the device, from the end of the host packet
    };

    void set_speed(bool fs);
    int64_t wc_bits(unsigned n) const;
    void link_up();
    void link_tick();
    void link_fail(const char* why);
    void run_tick();
    bool start_next();
    Ep*  pick(int64_t now);
    bool plan(Ep& ep, UsbUrb& urb, Txn* t) const;
    void begin(const Txn& t);
    void send(const std::vector<uint8_t>& pkt, int64_t gap);
    bool chance(double p);
    void send_token(uint8_t pid, unsigned addr, unsigned ep);
    void on_sent();
    void on_recv(bool got);
    void finish(Result res);
    void transfer_step(Ep& ep, UsbUrb& urb, Result res);
    void complete(Ep& ep, int status);
    void follow(const UsbUrb& urb);
    void parse_config(const std::vector<uint8_t>& d);
    Ep&  endpoint(unsigned num, bool in);
    void fault(uint64_t UsbHostStats::* what);
    void toggle_fault(const Ep& ep);
    void log_txn(const Ep& ep, const char* what, Result res, const std::vector<uint8_t>* data);
    void log_line(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

    UlpiPhy*      phy_;
    const Kernel* kernel_;
    FILE*         log_;

    bool          hs_capable_;
    bool          fs_;
    Timing        tm_;

    LinkState     link_;
    int64_t       wait_;
    int64_t       t_mark_;
    unsigned      chirps_;

    std::map<unsigned, Ep> eps_;    // key: number | 0x80 for IN; 0: control
    unsigned      rr_;
    unsigned      addr_;

    XferState     xs_;
    Txn           txn_;
    std::vector<uint8_t> txbuf_;
    bool          tx_lost_;         // the packet in txbuf_ does not reach the device
    UsbInject     inj_;
    uint32_t      rnd_;
    int64_t       gap_;
    int64_t       last_host_end_;
    int64_t       deadline_;
    unsigned      seen_tx_;
    std::vector<uint8_t> rx_data_;  // payload of the last DATA packet
    bool          rx_tog_;

    int64_t       next_sof_bt_;
    uint32_t      uframe_;

    UsbHostStats  st_;
};

}

#endif
