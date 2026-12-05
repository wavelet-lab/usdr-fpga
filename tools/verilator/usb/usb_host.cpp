// SPDX-License-Identifier: MIT

#include "usb_host.h"
#include "usb_pkt.h"
#include "../core/log.h"

#include <cerrno>
#include <cstdarg>
#include <cstring>

namespace vsim {

// Bit times (of high speed, 480 per us)
static const int64_t FS_BIT = 40;
static const int64_t ADDR_RECOVERY_BT = 200 * 480;

// High speed: inter-packet delays of 88 bit times, the device answers within
// 192 (the host waits 816).
static const int64_t HS_FRAME = 60000;          // 125 us
static const int64_t HS_IPD = 88;
static const int64_t HS_RESP = 88;
static const int64_t HS_TIMEOUT = 816;
static const int64_t HS_DEV_MAX = 192 + 16;

// Full speed: delays count from the SE0 -> J transition of the EOP; a packet
// ends here one bit later, after the J bit. The host leaves 3 bits (2 are
// required); the device answers after 2 to 6.5 bits (7.5 at the host) and the
// host gives up after 18.
static const int64_t FS_FRAME = 480000;         // 1 ms
static const int64_t FS_IPD = 2 * FS_BIT;
static const int64_t FS_RESP = 2 * FS_BIT;
static const int64_t FS_TIMEOUT = 17 * FS_BIT;
static const int64_t FS_DEV_MIN = 1 * FS_BIT;
static const int64_t FS_DEV_MAX = 13 * FS_BIT / 2;

// ULPI clock cycles
static const int64_t CYC_US = 60;
static const int64_t T_SETTLE = 2000;
static const int64_t T_CHIRP_WAIT = 7000 * CYC_US;
static const int64_t T_CHIRP_MAX = 8000 * CYC_US;
static const int64_t T_HOST_CHIRP = 50 * CYC_US;
static const unsigned HOST_CHIRP_PAIRS = 8;
static const int64_t T_FS_REVERT = 2500 * CYC_US;   // T_WTFS max: the device is back in full speed
static const int64_t T_FS_RECOVERY = 100 * CYC_US;

static const unsigned MAX_STRIKES = 3;

static const char* result_name(int r)
{
    static const char* names[] = { "timeout", "ACK", "NAK", "STALL", "DATA", "bad packet", "NYET", "babble" };
    return names[r];
}

// Length of a packet of n bytes (PID..CRC) on the wire, worst case stuffing
int64_t UsbHost::wc_bits(unsigned n) const
{
    int64_t stuffed = ((int64_t)n * 8 * 7 + 5) / 6;
    return fs_ ? (8 + stuffed + 3) * FS_BIT : 32 + stuffed + 8;
}

void UsbHost::set_speed(bool fs)
{
    fs_ = fs;
    if (fs) {
        tm_.frame = FS_FRAME;
        tm_.ipd = FS_IPD;
        tm_.resp = FS_RESP;
        tm_.timeout = FS_TIMEOUT;
        tm_.dev_min = FS_DEV_MIN;
        tm_.dev_max = FS_DEV_MAX;
    } else {
        tm_.frame = HS_FRAME;
        tm_.ipd = HS_IPD;
        tm_.resp = HS_RESP;
        tm_.timeout = HS_TIMEOUT;
        tm_.dev_min = 0;
        tm_.dev_max = HS_DEV_MAX;
    }
}

UsbHost::UsbHost(UlpiPhy* phy)
    : phy_(phy)
    , kernel_(nullptr)
    , log_(nullptr)
    , hs_capable_(true)
    , rnd_(1)
{
    reset();
}

UsbHost::~UsbHost()
{
    if (log_) {
        fprintf(log_, "#\n");
        for (const std::string& l : report())
            fprintf(log_, "# %s\n", l.c_str());
        fclose(log_);
    }
}

void UsbHost::fault(uint64_t UsbHostStats::* what)
{
    st_.errors++;
    (st_.*what)++;
}

// The host acknowledged every packet it took, so a DATA PID out of sequence
// is not the repeat after a lost handshake: the device is out of step
void UsbHost::toggle_fault(const Ep& ep)
{
    fault(&UsbHostStats::toggle);
    if (st_.toggle <= 20)
        VWARN("USB", "endpoint %u IN: DATA%u where DATA%u was due%s", ep.num, rx_tog_ ? 1 : 0, ep.toggle ? 1 : 0,
              st_.toggle == 20 ? " (further ones not shown)" : "");
    log_line("endpoint %u IN: DATA%u where DATA%u was due", ep.num, rx_tog_ ? 1 : 0, ep.toggle ? 1 : 0);
}

// Statistics as text: the packets on the ULPI pins by PID and direction, the
// packets that were broken, and what went wrong on the transaction level
std::vector<std::string> UsbHost::report() const
{
    static const struct { const char* name; int pid; } cols[] = {
        { "SOF", PID_SOF }, { "SETUP", PID_SETUP }, { "IN", PID_IN }, { "OUT", PID_OUT }, { "PING", PID_PING },
        { "DATA0", PID_DATA0 }, { "DATA1", PID_DATA1 }, { "ACK", PID_ACK }, { "NAK", PID_NAK },
        { "STALL", PID_STALL }, { "NYET", PID_NYET },
    };
    const UlpiWireStats& w = phy_->wire_stats();
    std::vector<std::string> out;
    char buf[320];
    int n;

    n = snprintf(buf, sizeof(buf), "%-16s", "packets on ULPI");
    for (const auto& c : cols)
        n += snprintf(buf + n, sizeof(buf) - n, " %8s", c.name);
    snprintf(buf + n, sizeof(buf) - n, " %8s", "other");
    out.push_back(buf);

    for (int dir = 0; dir < 2; dir++) {
        uint64_t other = w.total(dir);
        n = snprintf(buf, sizeof(buf), "%-16s", dir == UlpiWireStats::HOST ? "host -> device" : "device -> host");
        for (const auto& c : cols) {
            n += snprintf(buf + n, sizeof(buf) - n, " %8llu", (unsigned long long)w.pid[dir][c.pid]);
            other -= w.pid[dir][c.pid];
        }
        snprintf(buf + n, sizeof(buf) - n, " %8llu", (unsigned long long)other);
        out.push_back(buf);
    }

    for (int dir = 0; dir < 2; dir++) {
        n = snprintf(buf, sizeof(buf), "broken packets %s: %llu CRC5, %llu CRC16, %llu PID check, %llu length",
                     dir == UlpiWireStats::HOST ? "host -> device" : "device -> host", (unsigned long long)w.bad_crc5[dir],
                     (unsigned long long)w.bad_crc16[dir], (unsigned long long)w.bad_pid[dir],
                     (unsigned long long)w.bad_len[dir]);
        if (dir == UlpiWireStats::DEV)
            snprintf(buf + n, sizeof(buf) - n, ", %llu aborted by the link", (unsigned long long)w.aborted);
        out.push_back(buf);
    }

    snprintf(buf, sizeof(buf),
             "transaction errors: %llu DATA0/DATA1 out of sequence, %llu timeouts, %llu babble, %llu response time, "
             "%llu unexpected packets",
             (unsigned long long)st_.toggle, (unsigned long long)st_.timeouts, (unsigned long long)st_.babble,
             (unsigned long long)st_.timing, (unsigned long long)st_.unexpected);
    out.push_back(buf);

    if (inj_.token_loss > 0 || inj_.bad_crc > 0) {
        snprintf(buf, sizeof(buf),
                 "injected: %llu tokens lost (%llu SOF), %llu tokens with a broken CRC5 (%llu SOF), %llu DATA with a "
                 "broken CRC16",
                 (unsigned long long)st_.inj_lost, (unsigned long long)st_.inj_lost_sof, (unsigned long long)st_.inj_crc5,
                 (unsigned long long)st_.inj_crc5_sof, (unsigned long long)st_.inj_crc16);
        out.push_back(buf);
        snprintf(buf, sizeof(buf), "injected: %llu transactions hit, %llu of them answered by the device (0 expected)",
                 (unsigned long long)st_.inj_txn, (unsigned long long)st_.inj_answered);
        out.push_back(buf);
    }

    snprintf(buf, sizeof(buf), "payload: %llu bytes host -> device, %llu bytes device -> host",
             (unsigned long long)w.payload[UlpiWireStats::HOST], (unsigned long long)w.payload[UlpiWireStats::DEV]);
    out.push_back(buf);
    return out;
}

void UsbHost::reset()
{
    link_ = L_OFF;
    set_speed(false);
    wait_ = 0;
    t_mark_ = 0;
    chirps_ = 0;
    eps_.clear();
    rr_ = 0;
    addr_ = 0;
    xs_ = X_IDLE;
    txn_ = Txn();
    tx_lost_ = false;
    gap_ = 0;
    last_host_end_ = 0;
    deadline_ = 0;
    seen_tx_ = 0;
    rx_tog_ = false;
    next_sof_bt_ = 0;
    uframe_ = 0;
    memset(&st_, 0, sizeof(st_));
    endpoint(0, false);
}

bool UsbHost::open_log(const std::string& path, bool append)
{
    log_ = fopen(path.c_str(), append ? "a" : "w");
    if (!log_)
        return false;
    if (append)
        fprintf(log_, "\n# device plugged in again\n");
    else
        fprintf(log_, "# USB transactions as the host sees them\n"
                      "# time_us  uframe  what\n");
    return true;
}

void UsbHost::log_line(const char* fmt, ...)
{
    if (!log_)
        return;

    va_list ap;
    fprintf(log_, "%12.3f %7u  ", phy_->now_bt() / 480.0, uframe_);
    va_start(ap, fmt);
    vfprintf(log_, fmt, ap);
    va_end(ap);
    fputc('\n', log_);
}

// NAKs are counted and reported with the next answer of the endpoint
void UsbHost::log_txn(const Ep& ep, const char* what, Result res, const std::vector<uint8_t>* data)
{
    if (!log_ || res == R_NAK)
        return;

    // The first bytes of the payload
    unsigned len = data ? (unsigned)data->size() : 0;
    char hex[3 * 8 + 8] = "";
    for (unsigned i = 0; i < len && i < 8; i++)
        snprintf(hex + 3 * i, 4, " %02x", (*data)[i]);
    if (len > 8)
        strcat(hex, " ...");

    char naks[40] = "";
    if (ep.nak_run)
        snprintf(naks, sizeof(naks), " (after %llu NAK)", (unsigned long long)ep.nak_run);
    log_line("%-5s ep %u %-3s -> %-7s %4u bytes%s%s%s", what, ep.num, ep.type == EP_CONTROL ? "ctl" : ep.in ? "in" : "out",
             result_name(res), len, len ? " :" : "", hex, naks);
}

UsbHost::Ep& UsbHost::endpoint(unsigned num, bool in)
{
    unsigned key = num ? (num | (in ? 0x80u : 0u)) : 0;
    auto it = eps_.find(key);
    if (it != eps_.end())
        return it->second;

    Ep& ep = eps_[key];
    ep.num = (uint8_t)num;
    ep.in = in;
    ep.type = num ? EP_BULK : EP_CONTROL;
    ep.mps = num && !fs_ ? 512 : 64;
    ep.mps_noted = false;
    ep.interval_bt = 0;
    ep.toggle = false;
    ep.ping = false;
    ep.next_bt = 0;
    ep.nak_run = 0;
    return ep;
}

unsigned UsbHost::pending() const
{
    unsigned n = 0;
    for (const auto& e : eps_)
        n += (unsigned)e.second.q.size();
    return n;
}

UsbHost::Link UsbHost::link() const
{
    switch (link_) {
    case L_OFF:    return LINK_OFF;
    case L_UP:     return LINK_UP;
    case L_FAILED: return LINK_FAILED;
    default:       return LINK_RESET;
    }
}

void UsbHost::connect()
{
    flush();
    xs_ = X_IDLE;
    txn_ = Txn();
    addr_ = 0;
    for (auto& e : eps_) {
        e.second.toggle = false;
        e.second.ping = false;
        e.second.next_bt = 0;
    }
    set_speed(false);
    wait_ = T_SETTLE;
    link_ = L_SETTLE;
}

void UsbHost::submit(std::unique_ptr<UsbUrb> urb)
{
    Ep& ep = endpoint(urb->ep, urb->in);

    urb->stage = 0;
    urb->pos = 0;
    urb->strikes = 0;
    urb->cancelled = false;
    urb->status = 0;
    if (ep.type == EP_CONTROL) {
        unsigned wlen = urb->setup[6] | (urb->setup[7] << 8);
        urb->in = (urb->setup[0] & 0x80) != 0;
        if (urb->in) {
            urb->length = wlen;
            urb->data.clear();
        } else {
            urb->data.resize(wlen);
        }
    } else if (urb->in) {
        urb->data.clear();
    } else {
        // An OUT transfer that needs a zero length packet at its end
        size_t len = urb->data.size();
        urb->stage = (len == 0 || (urb->zero_packet && len % ep.mps == 0)) ? 1 : 0;
    }
    st_.urbs++;
    ep.q.push_back(std::move(urb));
}

bool UsbHost::unlink(uint32_t id)
{
    for (auto& e : eps_) {
        Ep& ep = e.second;
        for (auto it = ep.q.begin(); it != ep.q.end(); ++it) {
            if ((*it)->id != id || (*it)->cancelled)
                continue;
            if (it == ep.q.begin() && txn_.ep == &ep && xs_ != X_IDLE)
                (*it)->cancelled = true;    // its transaction is on the wire: dropped when that ends
            else
                ep.q.erase(it);
            return true;
        }
    }
    return false;
}

void UsbHost::flush()
{
    for (auto& e : eps_) {
        Ep& ep = e.second;
        while (!ep.q.empty()) {
            if (txn_.ep == &ep && xs_ != X_IDLE && ep.q.size() == 1) {
                ep.q.front()->cancelled = true;
                break;
            }
            ep.q.pop_back();
        }
    }
}

// --------------------------------------------------------------- bus reset

void UsbHost::link_fail(const char* why)
{
    VERR("USB", "bus reset failed: %s", why);
    log_line("bus reset failed: %s", why);
    phy_->set_host_line(UlpiPhy::LINE_SE0);
    link_ = L_FAILED;
}

void UsbHost::link_tick()
{
    int64_t cyc = phy_->cycle();

    switch (link_) {
    case L_SETTLE:
        if (--wait_ > 0)
            break;
        phy_->set_attached(true);
        phy_->set_host_line(UlpiPhy::LINE_SE0);
        t_mark_ = cyc;
        link_ = L_WAIT_K;
        log_line("bus reset");
        break;

    case L_WAIT_K:
        if (phy_->dev_chirp()) {
            VDBG("USB", "device chirp K %lld us after the reset", (long long)((cyc - t_mark_) / CYC_US));
            t_mark_ = cyc;
            link_ = L_IN_K;
        } else if (cyc - t_mark_ > T_CHIRP_WAIT) {
            // A device without high speed: the reset simply ends
            VINFO("USB", "no chirp K from the device");
            wait_ = 1;
            link_ = L_FS_SE0;
        }
        break;

    case L_IN_K:
        if (!phy_->dev_chirp()) {
            VDBG("USB", "device chirp K was %lld us", (long long)((cyc - t_mark_) / CYC_US));
            if (hs_capable_) {
                wait_ = 10 * CYC_US;
                link_ = L_GAP;
            } else {
                // No answer from this port: SE0 goes on until the device has
                // given up waiting and is back in full speed
                wait_ = T_FS_REVERT;
                link_ = L_FS_SE0;
            }
        } else if (cyc - t_mark_ > T_CHIRP_MAX) {
            link_fail("device chirp K longer than 8 ms");
        }
        break;

    case L_GAP:
        if (--wait_ > 0)
            break;
        chirps_ = 0;
        phy_->set_host_line(UlpiPhy::LINE_K);
        wait_ = T_HOST_CHIRP;
        link_ = L_HOST_K;
        break;

    case L_HOST_K:
        if (--wait_ > 0)
            break;
        phy_->set_host_line(UlpiPhy::LINE_J);
        wait_ = T_HOST_CHIRP;
        link_ = L_HOST_J;
        break;

    case L_HOST_J:
        if (--wait_ > 0)
            break;
        if (++chirps_ < HOST_CHIRP_PAIRS) {
            phy_->set_host_line(UlpiPhy::LINE_K);
            wait_ = T_HOST_CHIRP;
            link_ = L_HOST_K;
        } else {
            phy_->set_host_line(UlpiPhy::LINE_SE0);    // high speed idle
            wait_ = 20 * CYC_US;
            link_ = L_HS_WAIT;
        }
        break;

    case L_HS_WAIT:
        if (--wait_ > 0)
            break;
        if (!phy_->high_speed()) {
            link_fail("the device did not switch to high speed");
            break;
        }
        VINFO("USB", "device in high speed");
        log_line("high speed");
        link_up();
        break;

    case L_FS_SE0:
        if (--wait_ > 0)
            break;
        phy_->set_host_line(UlpiPhy::LINE_J);       // end of the reset: full speed idle
        wait_ = T_FS_RECOVERY;
        link_ = L_FS_J;
        break;

    case L_FS_J:
        if (--wait_ > 0)
            break;
        if (!phy_->full_speed()) {
            link_fail("the device did not return to full speed");
            break;
        }
        set_speed(true);
        VINFO("USB", "device in full speed%s", hs_capable_ ? "" : " (the port does not answer the high speed chirp)");
        log_line("full speed");
        link_up();
        break;

    default:
        break;
    }
}

void UsbHost::link_up()
{
    seen_tx_ = phy_->dev_tx_count();
    next_sof_bt_ = phy_->now_bt() + 8;
    uframe_ = 0;
    xs_ = X_IDLE;
    link_ = L_UP;
}

// ------------------------------------------------------------ transactions

void UsbHost::set_inject(const UsbInject& inj)
{
    inj_ = inj;
    rnd_ = inj.seed ? inj.seed : 1;
}

// With no fault asked for the random sequence is not touched
bool UsbHost::chance(double p)
{
    if (p <= 0)
        return false;
    rnd_ ^= rnd_ << 13;
    rnd_ ^= rnd_ >> 17;
    rnd_ ^= rnd_ << 5;
    return (rnd_ >> 8) * (1.0 / 16777216.0) < p;
}

// Every packet of the host goes through here; this is where the injected
// faults are decided.
void UsbHost::send(const std::vector<uint8_t>& pkt, int64_t gap)
{
    txbuf_ = pkt;
    tx_lost_ = false;
    gap_ = gap;
    xs_ = X_SEND;

    unsigned pid = pkt[0] & 0x0f;
    bool sof = pid == PID_SOF;
    bool token = sof || pid == PID_SETUP || pid == PID_IN || pid == PID_OUT || pid == PID_PING;
    bool data = pid == PID_DATA0 || pid == PID_DATA1;
    const char* what = nullptr;

    if (token && chance(inj_.token_loss)) {
        tx_lost_ = true;
        st_.inj_lost++;
        st_.inj_lost_sof += sof;
        what = "lost";
    } else if (token && chance(inj_.bad_crc)) {
        txbuf_[2] ^= (uint8_t)(0x08 << (rnd_ % 5));
        st_.inj_crc5++;
        st_.inj_crc5_sof += sof;
        what = "sent with a broken CRC5";
    } else if (data && chance(inj_.bad_crc)) {
        txbuf_[txbuf_.size() - 1 - ((rnd_ >> 3) & 1)] ^= (uint8_t)(1 << (rnd_ & 7));
        st_.inj_crc16++;
        what = "sent with a broken CRC16";
    }
    if (!what)
        return;

    static const char* names[16] = { "?", "OUT", "ACK", "DATA0", "PING", "SOF", "NYET", "DATA2",
                                     "?", "IN", "NAK", "DATA1", "?", "SETUP", "STALL", "MDATA" };
    if (sof) {
        log_line("inject: SOF %s", what);
    } else {
        log_line("inject: %s to ep %u %s", names[pid], txn_.ep ? txn_.ep->num : 0, what);
        if (!txn_.injected)
            st_.inj_txn++;
        txn_.injected = true;
    }
}

void UsbHost::send_token(uint8_t pid, unsigned addr, unsigned ep)
{
    unsigned d = (ep << 7) | addr;
    std::vector<uint8_t> pkt(3);
    pkt[0] = usb_pid_byte(pid);
    pkt[1] = (uint8_t)d;
    pkt[2] = (uint8_t)((usb_crc5(d) << 3) | (d >> 8));
    send(pkt, tm_.ipd);
}

// What the next transaction of the transfer at the head of an endpoint is.
bool UsbHost::plan(Ep& ep, UsbUrb& urb, Txn* t) const
{
    t->ep = &ep;
    t->step = 0;
    t->out.clear();
    t->tok = PID_OUT;

    if (ep.type == EP_CONTROL) {
        // The status stage runs against the direction of the data stage
        bool status_in = !urb.in || urb.length == 0;

        if (urb.stage == 0) {
            t->kind = T_OUT;
            t->tok = PID_SETUP;
            t->tog = false;
            t->out.assign(urb.setup, urb.setup + 8);
        } else if (urb.stage == 1 && urb.in) {
            t->kind = T_IN;
        } else if (urb.stage == 1) {
            size_t n = urb.data.size() - urb.pos;
            if (n > ep.mps)
                n = ep.mps;
            t->kind = T_OUT;
            t->tog = ep.toggle;
            t->out.assign(urb.data.begin() + urb.pos, urb.data.begin() + urb.pos + n);
        } else if (status_in) {
            t->kind = T_IN;
        } else {
            t->kind = T_OUT;
            t->tog = true;
        }
    } else if (ep.in) {
        t->kind = T_IN;
    } else if (ep.ping) {
        t->kind = T_PING;
    } else {
        size_t n = urb.data.size() - urb.pos;
        if (n > ep.mps)
            n = ep.mps;
        t->kind = T_OUT;
        t->tog = ep.toggle;
        t->out.assign(urb.data.begin() + urb.pos, urb.data.begin() + urb.pos + n);
    }

    switch (t->kind) {
    case T_IN:
        t->bits = wc_bits(3) + tm_.dev_max + wc_bits(ep.mps + 3) + tm_.resp + wc_bits(1);
        break;
    case T_OUT:
        t->bits = wc_bits(3) + tm_.ipd + wc_bits((unsigned)t->out.size() + 3) + tm_.dev_max + wc_bits(1);
        break;
    default:
        t->bits = wc_bits(3) + tm_.dev_max + wc_bits(1);
        break;
    }
    return true;
}

void UsbHost::begin(const Txn& t)
{
    txn_ = t;
    switch (t.kind) {
    case T_IN:   send_token(PID_IN, addr_, t.ep->num); break;
    case T_OUT:  send_token(t.tok, addr_, t.ep->num); break;
    case T_PING: send_token(PID_PING, addr_, t.ep->num); break;
    default: break;
    }
}

UsbHost::Ep* UsbHost::pick(int64_t now)
{
    if (eps_.empty())
        return nullptr;

    auto it = eps_.upper_bound(rr_);
    for (size_t i = 0; i < eps_.size(); i++, ++it) {
        if (it == eps_.end())
            it = eps_.begin();
        Ep& ep = it->second;
        while (!ep.q.empty() && ep.q.front()->cancelled)
            ep.q.pop_front();
        if (ep.q.empty() || ep.next_bt > now)
            continue;
        rr_ = it->first;
        return &ep;
    }
    return nullptr;
}

bool UsbHost::start_next()
{
    int64_t now = phy_->now_bt();

    if (phy_->dev_tx_count() != seen_tx_) {
        fault(&UsbHostStats::unexpected);
        VWARN("USB", "packet from the device with no request pending");
        seen_tx_ = phy_->dev_tx_count();
    }

    if (now >= next_sof_bt_) {
        // The frame number counts milliseconds: every 8th microframe in high speed
        unsigned frame = (fs_ ? uframe_ : uframe_ / 8) & 0x7ff;
        std::vector<uint8_t> pkt(3);
        pkt[0] = usb_pid_byte(PID_SOF);
        pkt[1] = (uint8_t)frame;
        pkt[2] = (uint8_t)((usb_crc5(frame) << 3) | (frame >> 8));
        txn_ = Txn();
        txn_.kind = T_SOF;
        send(pkt, tm_.ipd);

        next_sof_bt_ += tm_.frame;
        if (next_sof_bt_ <= now)        // the host was held up: start a new time base
            next_sof_bt_ = now + tm_.frame;
        uframe_++;
        st_.sof++;
        return true;
    }

    Ep* ep = pick(now);
    if (!ep)
        return false;

    Txn t;
    plan(*ep, *ep->q.front(), &t);
    if (now + t.bits + tm_.ipd > next_sof_bt_)
        return false;                   // after the start of frame
    begin(t);
    return true;
}

void UsbHost::on_sent()
{
    switch (txn_.kind) {
    case T_SOF:
        txn_ = Txn();
        xs_ = X_IDLE;
        break;

    case T_IN:
        if (txn_.step == 0) {
            deadline_ = last_host_end_ + tm_.timeout;
            xs_ = X_RECV_WAIT;
        } else {
            finish(R_DATA);             // the ACK is out
        }
        break;

    case T_OUT:
        if (txn_.step == 0) {
            std::vector<uint8_t> pkt;
            pkt.push_back(usb_pid_byte(txn_.tog ? PID_DATA1 : PID_DATA0));
            pkt.insert(pkt.end(), txn_.out.begin(), txn_.out.end());
            uint16_t c = usb_crc16(txn_.out.data(), txn_.out.size());
            pkt.push_back((uint8_t)c);
            pkt.push_back((uint8_t)(c >> 8));
            txn_.step = 1;
            send(pkt, tm_.ipd);
        } else {
            deadline_ = last_host_end_ + tm_.timeout;
            xs_ = X_RECV_WAIT;
        }
        break;

    case T_PING:
        deadline_ = last_host_end_ + tm_.timeout;
        xs_ = X_RECV_WAIT;
        break;

    default:
        xs_ = X_IDLE;
        break;
    }
}

void UsbHost::on_recv(bool got)
{
    if (!got) {
        finish(R_TIMEOUT);
        return;
    }

    const std::vector<uint8_t>& p = phy_->dev_packet();
    unsigned pid = p.empty() ? 0 : (p[0] & 0xf);

    if (p.empty() || (p[0] >> 4) != (~pid & 0xfu)) {
        fault(&UsbHostStats::bad_packet);
        VWARN("USB", "device packet with a broken PID");
        finish(R_BAD);
        return;
    }
    int64_t gap = phy_->dev_tx_start_bt() - last_host_end_;
    if (gap > tm_.dev_max || gap < tm_.dev_min) {
        fault(&UsbHostStats::timing);
        if (fs_)
            VWARN("USB", "device answered %.1f bit times after the EOP of the host packet (2 to 6.5 allowed, 7.5 at the host)",
                  (double)(gap + FS_BIT) / FS_BIT);
        else
            VWARN("USB", "device answered %lld bit times after the host packet (192 allowed)", (long long)gap);
    }

    if (pid == PID_DATA0 || pid == PID_DATA1) {
        if (txn_.kind != T_IN) {
            fault(&UsbHostStats::unexpected);
            VWARN("USB", "DATA packet from the device where a handshake was due");
            finish(R_BAD);
            return;
        }
        if (p.size() < 3 || usb_crc16(p.data() + 1, p.size() - 3) != (uint16_t)(p[p.size() - 2] | (p[p.size() - 1] << 8))) {
            fault(&UsbHostStats::bad_packet);
            VWARN("USB", "DATA packet from the device with a bad CRC16 (%zu bytes)", p.size());
            finish(R_BAD);              // no handshake: the device sends it again
            return;
        }
        rx_tog_ = pid == PID_DATA1;
        rx_data_.assign(p.begin() + 1, p.end() - 2);
        if (rx_data_.size() > txn_.ep->mps) {
            // Babble: not acknowledged, the transfer fails
            fault(&UsbHostStats::babble);
            VWARN("USB", "DATA packet of %zu bytes on endpoint %u with a packet size of %u", rx_data_.size(),
                  txn_.ep->num, txn_.ep->mps);
            finish(R_BABBLE);
            return;
        }

        std::vector<uint8_t> ack(1, usb_pid_byte(PID_ACK));
        txn_.step = 1;
        send(ack, tm_.resp);
        return;
    }

    if (p.size() != 1) {
        fault(&UsbHostStats::bad_packet);
        VWARN("USB", "handshake packet of %zu bytes from the device", p.size());
    }
    switch (pid) {
    case PID_ACK:
        if (txn_.kind == T_IN) {
            fault(&UsbHostStats::unexpected);
            VWARN("USB", "ACK from the device in answer to an IN token");
        }
        finish(txn_.kind == T_IN ? R_BAD : R_ACK);
        break;
    case PID_NAK:   finish(R_NAK); break;
    case PID_STALL: finish(R_STALL); break;
    case PID_NYET:
        if (fs_) {
            fault(&UsbHostStats::unexpected);
            VWARN("USB", "NYET from the device in full speed");
        }
        finish(txn_.kind == T_OUT && !fs_ ? R_NYET : R_BAD);
        break;
    default:
        fault(&UsbHostStats::unexpected);
        VWARN("USB", "unexpected PID %x from the device", pid);
        finish(R_BAD);
        break;
    }
}

void UsbHost::finish(Result res)
{
    Txn t = txn_;
    txn_ = Txn();
    xs_ = X_IDLE;

    Ep& ep = *t.ep;
    if (res == R_NAK) {
        st_.nak++;
    } else {
        st_.txn++;
        if (res == R_TIMEOUT)
            st_.timeouts++;
        if (res == R_STALL)
            st_.stalls++;
    }

    // The device must not have seen a transaction with a lost or broken packet
    if (t.injected && res != R_TIMEOUT) {
        fault(&UsbHostStats::unexpected);
        st_.inj_answered++;
        VWARN("USB", "endpoint %u: the device answered (%s) a transaction with a lost or broken packet", ep.num,
              result_name(res));
    }

    const char* what = t.kind == T_IN ? "IN" : t.kind == T_PING ? "PING" : t.tok == PID_SETUP ? "SETUP" : "OUT";
    log_txn(ep, what, res, t.kind == T_IN ? (res == R_DATA ? &rx_data_ : nullptr) : t.kind == T_OUT ? &t.out : nullptr);
    ep.nak_run = res == R_NAK ? ep.nak_run + 1 : 0;

    // An interrupt endpoint is polled once per interval
    int64_t now = phy_->now_bt();
    if (ep.type == EP_INT)
        ep.next_bt = now + ep.interval_bt;

    if (ep.q.empty())
        return;

    UsbUrb* urb = ep.q.front().get();
    transfer_step(ep, *urb, res);

    // Unlinked while its transaction was on the wire
    if (!ep.q.empty() && ep.q.front().get() == urb && urb->cancelled)
        ep.q.pop_front();
}

void UsbHost::transfer_step(Ep& ep, UsbUrb& urb, Result res)
{
    if (res == R_TIMEOUT || res == R_BAD) {
        // High speed: after a failed OUT the host asks with PING first
        if (!fs_ && ep.type != EP_CONTROL && !ep.in)
            ep.ping = true;
        if (++urb.strikes >= MAX_STRIKES) {
            VWARN("USB", "endpoint %u %s: no valid answer from the device, transfer failed", ep.num,
                  ep.type == EP_CONTROL ? "control" : ep.in ? "IN" : "OUT");
            complete(ep, -EPROTO);
        }
        return;
    }
    if (res == R_STALL) {
        complete(ep, -EPIPE);
        return;
    }
    if (res == R_BABBLE) {
        complete(ep, -EOVERFLOW);
        return;
    }
    // Three strikes are three errors in a row: any valid answer of the device,
    // a NAK included, shows that the transaction got through
    urb.strikes = 0;

    if (res == R_NAK) {
        // High speed asks with PING before the data goes out again
        if (ep.type != EP_CONTROL && !ep.in && !fs_)
            ep.ping = true;
        return;
    }

    if (ep.type == EP_CONTROL) {
        switch (urb.stage) {
        case 0:
            ep.toggle = true;
            urb.pos = 0;
            urb.stage = (urb.in ? urb.length : (uint32_t)urb.data.size()) ? 1 : 2;
            break;

        case 1:
            if (urb.in) {
                if (rx_tog_ != ep.toggle) {
                    toggle_fault(ep);
                    break;              // taken as a repeated packet
                }
                size_t room = urb.length - urb.data.size();
                size_t n = rx_data_.size() < room ? rx_data_.size() : room;
                urb.data.insert(urb.data.end(), rx_data_.begin(), rx_data_.begin() + n);
                st_.bytes_in += n;
                ep.toggle = !ep.toggle;
                if (rx_data_.size() < ep.mps || urb.data.size() >= urb.length)
                    urb.stage = 2;
            } else {
                size_t n = urb.data.size() - urb.pos;
                if (n > ep.mps)
                    n = ep.mps;
                urb.pos += n;
                st_.bytes_out += n;
                ep.toggle = !ep.toggle;
                if (urb.pos >= urb.data.size())
                    urb.stage = 2;
            }
            break;

        default:
            if (res == R_DATA && (!rx_data_.empty() || !rx_tog_)) {
                fault(rx_tog_ ? &UsbHostStats::unexpected : &UsbHostStats::toggle);
                VWARN("USB", "control status stage: expected a zero length DATA1 packet");
            }
            complete(ep, 0);
            break;
        }
        return;
    }

    if (ep.in) {
        if (rx_tog_ != ep.toggle) {
            toggle_fault(ep);
            return;                     // taken as a repeated packet, already acknowledged
        }
        ep.toggle = !ep.toggle;

        size_t room = urb.length - urb.data.size();
        size_t n = rx_data_.size() < room ? rx_data_.size() : room;
        urb.data.insert(urb.data.end(), rx_data_.begin(), rx_data_.begin() + n);
        st_.bytes_in += n;
        if (rx_data_.size() > room)
            complete(ep, -EOVERFLOW);
        else if (rx_data_.size() < ep.mps || urb.data.size() >= urb.length)
            complete(ep, 0);
        return;
    }

    // OUT: an ACK to a PING only opens the endpoint
    if (ep.ping && res == R_ACK) {
        ep.ping = false;
        return;
    }
    if (urb.pos < urb.data.size()) {
        size_t n = urb.data.size() - urb.pos;
        if (n > ep.mps)
            n = ep.mps;
        urb.pos += n;
        st_.bytes_out += n;
    } else {
        urb.stage = 0;                  // the zero length packet is out
    }
    ep.toggle = !ep.toggle;
    if (res == R_NYET && !fs_)
        ep.ping = true;
    if (urb.pos >= urb.data.size() && urb.stage == 0)
        complete(ep, 0);
}

void UsbHost::complete(Ep& ep, int status)
{
    std::unique_ptr<UsbUrb> urb = std::move(ep.q.front());
    ep.q.pop_front();

    urb->status = status;
    if (status == 0 && ep.type == EP_CONTROL)
        follow(*urb);
    if (ep.type == EP_CONTROL)
        log_line("control %02x %02x %02x%02x %02x%02x %u -> %s, %zu bytes", urb->setup[0], urb->setup[1], urb->setup[3],
                 urb->setup[2], urb->setup[5], urb->setup[4], urb->setup[6] | (urb->setup[7] << 8),
                 status ? strerror(-status) : "ok", urb->data.size());
    if (!urb->cancelled && urb->done)
        urb->done(*urb);
}

// Standard requests the host has to act on itself
void UsbHost::follow(const UsbUrb& urb)
{
    unsigned type = urb.setup[0];
    unsigned req = urb.setup[1];
    unsigned value = urb.setup[2] | (urb.setup[3] << 8);
    unsigned index = urb.setup[4] | (urb.setup[5] << 8);

    if (type == 0x80 && req == 6) {
        if ((value >> 8) == 1 && urb.data.size() >= 8 && urb.data[7] >= 8) {
            eps_[0].mps = urb.data[7];
        } else if ((value >> 8) == 2) {
            parse_config(urb.data);
        }
    } else if (type == 0x00 && req == 5) {
        addr_ = value & 0x7f;
        VDBG("USB", "device address %u", addr_);
        int64_t t = phy_->now_bt() + ADDR_RECOVERY_BT;
        for (auto& e : eps_)
            e.second.next_bt = t;
    } else if ((type == 0x00 && req == 9) || (type == 0x01 && req == 11)) {
        for (auto& e : eps_) {
            if (e.first) {
                e.second.toggle = false;
                e.second.ping = false;
            }
        }
    } else if (type == 0x02 && req == 1 && value == 0) {
        Ep& ep = endpoint(index & 0x0f, (index & 0x80) != 0);
        ep.toggle = false;
        ep.ping = false;
    }
}

void UsbHost::parse_config(const std::vector<uint8_t>& d)
{
    size_t i = 0;
    while (i + 2 <= d.size() && d[i] >= 2 && i + d[i] <= d.size()) {
        if (d[i + 1] == 5 && d[i] >= 7) {
            unsigned a = d[i + 2];
            Ep& ep = endpoint(a & 0x0f, (a & 0x80) != 0);
            ep.type = (EpType)(d[i + 3] & 3);
            ep.mps = (d[i + 4] | (d[i + 5] << 8)) & 0x7ff;
            unsigned bint = d[i + 6];
            if (bint < 1)
                bint = 1;
            if (fs_) {
                // What the Linux USB core does with a packet size that is
                // not legal in full speed
                unsigned lim = ep.type == EP_ISO ? 1023 : 64;
                if (ep.mps > lim) {
                    if (!ep.mps_noted) {
                        VWARN("USB", "endpoint 0x%02x has invalid maxpacket %u for full speed, setting to %u", a, ep.mps, lim);
                        log_line("endpoint 0x%02x: invalid maxpacket %u for full speed, using %u", a, ep.mps, lim);
                    }
                    ep.mps_noted = true;
                    ep.mps = lim;
                }
                // bInterval in frames
                ep.interval_bt = ep.type == EP_INT ? FS_FRAME * (int64_t)bint : 0;
            } else {
                if (bint > 16)
                    bint = 16;
                ep.interval_bt = ep.type == EP_INT ? HS_FRAME * ((int64_t)1 << (bint - 1)) : 0;
            }
            VDBG("USB", "endpoint %u %s: %s, max packet %u", ep.num, ep.in ? "IN" : "OUT",
                 ep.type == EP_BULK ? "bulk" : ep.type == EP_INT ? "interrupt" : "other", ep.mps);
        }
        i += d[i];
    }
}

// ------------------------------------------------------------------- clock

void UsbHost::run_tick()
{
    for (;;) {
        int64_t now = phy_->now_bt();

        switch (xs_) {
        case X_IDLE:
            if (!start_next())
                return;
            break;

        case X_SEND: {
            if (now < phy_->wire_free_bt() + gap_)
                return;
            int64_t s;
            phy_->host_commit(txbuf_.data(), (unsigned)txbuf_.size(), &s, &last_host_end_, fs_, tx_lost_);
            xs_ = X_SENDING;
            return;
        }

        case X_SENDING:
            if (now < last_host_end_)
                return;
            on_sent();
            break;

        case X_RECV_WAIT:
            if (phy_->dev_tx_count() == seen_tx_) {
                if (now <= deadline_)
                    return;
                on_recv(false);
                break;
            }
            seen_tx_++;
            xs_ = X_RECV_BUSY;
            break;

        case X_RECV_BUSY:
            if (phy_->dev_pkt_count() < seen_tx_)
                return;
            on_recv(true);
            break;
        }
    }
}

void UsbHost::sample()
{
    if (link_ == L_UP)
        run_tick();
    else if (link_ != L_OFF && link_ != L_FAILED)
        link_tick();
}

}
