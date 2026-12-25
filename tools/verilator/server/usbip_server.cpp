// SPDX-License-Identifier: MIT

#include "usbip_server.h"
#include "../core/log.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace vsim {

enum {
    USBIP_VERSION = 0x0111,
    OP_REQ_DEVLIST = 0x8005, OP_REP_DEVLIST = 0x0005,
    OP_REQ_IMPORT = 0x8003, OP_REP_IMPORT = 0x0003,
    USBIP_CMD_SUBMIT = 1, USBIP_CMD_UNLINK = 2, USBIP_RET_SUBMIT = 3, USBIP_RET_UNLINK = 4,
    USBIP_HEADER = 48,
    USBIP_DEVICE = 312,
    USB_SPEED_FULL = 2, USB_SPEED_HIGH = 3,
    URB_ZERO_PACKET = 0x0040,
};

static const char BUSID[] = "1-1";
static const uint32_t MAX_TRANSFER = 16u << 20;

// Simulation time the daemon gives the bus reset and each of its own requests
static const ps_t BRINGUP_LIMIT_PS = 30ull * 1000 * 1000 * 1000;

static volatile sig_atomic_t s_stop = 0;

void UsbipServer::stop()
{
    s_stop = 1;
}

static uint32_t be32(const uint8_t* p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void put32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static void put16(uint8_t* p, unsigned v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

UsbipServer::UsbipServer(const UsbipOptions& opt)
    : opt_(opt)
    , listen_fd_(-1)
    , client_fd_(-1)
    , client_lost_(false)
    , urbs_in_(0)
    , urbs_done_(0)
    , unlinks_(0)
{
    opt_.board.usb = true;
}

UsbipServer::~UsbipServer()
{
    if (listen_fd_ >= 0)
        close(listen_fd_);
}

int UsbipServer::open()
{
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons((uint16_t)opt_.port);
    if (inet_pton(AF_INET, opt_.bind_addr.c_str(), &sa.sin_addr) != 1) {
        VERR("USBIP", "bad address %s", opt_.bind_addr.c_str());
        return -EINVAL;
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
        return -errno;

    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (bind(fd, (struct sockaddr*)&sa, sizeof(sa)) || listen(fd, 4)) {
        int err = errno;
        VERR("USBIP", "unable to listen on %s:%u: %s", opt_.bind_addr.c_str(), opt_.port, strerror(err));
        close(fd);
        return -err;
    }
    // Polled while a client is attached
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    listen_fd_ = fd;
    return 0;
}

// One control transfer of the daemon itself; the simulation runs until it is done.
bool UsbipServer::control(uint8_t type, uint8_t req, uint16_t value, uint16_t index, uint16_t length,
                          std::vector<uint8_t>* data, int* status)
{
    bool done = false;
    std::unique_ptr<UsbUrb> urb(new UsbUrb());

    urb->ep = 0;
    urb->setup[0] = type;
    urb->setup[1] = req;
    urb->setup[2] = (uint8_t)value;
    urb->setup[3] = (uint8_t)(value >> 8);
    urb->setup[4] = (uint8_t)index;
    urb->setup[5] = (uint8_t)(index >> 8);
    urb->setup[6] = (uint8_t)length;
    urb->setup[7] = (uint8_t)(length >> 8);
    urb->done = [&](UsbUrb& u) {
        done = true;
        *status = u.status;
        if (data)
            *data = u.data;
    };
    board_->usb()->submit(std::move(urb));

    Kernel& k = board_->kernel();
    ps_t limit = k.now() + BRINGUP_LIMIT_PS;
    while (!done && !s_stop && k.now() < limit)
        k.step();
    if (!done)
        board_->usb()->flush();
    return done;
}

// A new board: power on, bus reset, address, descriptors.
bool UsbipServer::bring_up()
{
    std::string error;

    g_log_time_ps = 0;
    board_.reset(create_board());
    if (!board_->init(opt_.board, &mem_, nullptr, &error)) {
        VERR("USBIP", "%s", error.c_str());
        return false;
    }
    // The boards built for later attachments continue the transaction log
    opt_.board.usb_dump_append = true;

    VINFO("USBIP", "board %s powers on in USB mode", board_->name());
    board_->power_on_reset();

    UsbHost* host = board_->usb();
    Kernel& k = board_->kernel();

    host->connect();
    while (host->link() == UsbHost::LINK_RESET && !s_stop && k.now() < BRINGUP_LIMIT_PS)
        k.step();
    if (s_stop)
        return false;
    if (host->link() != UsbHost::LINK_UP) {
        VERR("USBIP", "the device did not come up on the bus");
        return false;
    }

    int st = 0;
    std::vector<uint8_t> d;

    // As a host does: the first 64 bytes at address 0 tell the packet size of endpoint 0
    if (!control(0x80, 6, 0x0100, 0, 64, &d, &st) || st || d.size() < 18) {
        VERR("USBIP", "no device descriptor (%s)", st ? strerror(-st) : "no answer");
        return false;
    }
    if (!control(0x00, 5, (uint16_t)opt_.dev_addr, 0, 0, nullptr, &st) || st) {
        VERR("USBIP", "SET_ADDRESS failed (%s)", st ? strerror(-st) : "no answer");
        return false;
    }
    if (!control(0x80, 6, 0x0100, 0, 18, &dev_desc_, &st) || st || dev_desc_.size() != 18) {
        VERR("USBIP", "no device descriptor at address %u (%s)", opt_.dev_addr, st ? strerror(-st) : "no answer");
        return false;
    }
    if (!control(0x80, 6, 0x0200, 0, 9, &d, &st) || st || d.size() != 9) {
        VERR("USBIP", "no configuration descriptor (%s)", st ? strerror(-st) : "no answer");
        return false;
    }
    uint16_t total = (uint16_t)(d[2] | (d[3] << 8));
    if (!control(0x80, 6, 0x0200, 0, total, &cfg_desc_, &st) || st || cfg_desc_.size() != total) {
        VERR("USBIP", "configuration descriptor: %zu of %u bytes (%s)", cfg_desc_.size(), total,
             st ? strerror(-st) : "short");
        return false;
    }

    VINFO("USBIP", "device %04x:%04x, USB %x.%02x in %s speed, address %u, %u interface(s), %u bytes of configuration",
          dev_desc_[8] | (dev_desc_[9] << 8), dev_desc_[10] | (dev_desc_[11] << 8), dev_desc_[3], dev_desc_[2],
          host->full_speed() ? "full" : "high", host->address(), cfg_desc_[4], total);
    return true;
}

// struct usbip_usb_device
void UsbipServer::fill_device(uint8_t* d) const
{
    memset(d, 0, USBIP_DEVICE);
    snprintf((char*)d, 256, "/sys/devices/vsim/%s/usb1/%s", board_->name(), BUSID);
    snprintf((char*)d + 256, 32, "%s", BUSID);
    put32(d + 288, 1);                  // busnum
    put32(d + 292, 2);                  // devnum
    put32(d + 296, board_->usb()->full_speed() ? USB_SPEED_FULL : USB_SPEED_HIGH);
    put16(d + 300, dev_desc_[8] | (dev_desc_[9] << 8));     // idVendor
    put16(d + 302, dev_desc_[10] | (dev_desc_[11] << 8));   // idProduct
    put16(d + 304, dev_desc_[12] | (dev_desc_[13] << 8));   // bcdDevice
    d[306] = dev_desc_[4];              // bDeviceClass
    d[307] = dev_desc_[5];
    d[308] = dev_desc_[6];
    d[309] = cfg_desc_[5];              // bConfigurationValue
    d[310] = dev_desc_[17];             // bNumConfigurations
    d[311] = cfg_desc_[4];              // bNumInterfaces
}

static bool send_to(int fd, const void* data, size_t len)
{
    const uint8_t* p = (const uint8_t*)data;
    size_t off = 0;

    while (off < len) {
        ssize_t n = send(fd, p + off, len - off, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR)
                continue;
            return false;
        }
        off += (size_t)n;
    }
    return true;
}

bool UsbipServer::send_all(const void* data, size_t len)
{
    if (!send_to(client_fd_, data, len))
        client_lost_ = true;
    return !client_lost_;
}

static bool recv_all(int fd, void* data, size_t len)
{
    uint8_t* p = (uint8_t*)data;
    size_t off = 0;

    while (off < len) {
        ssize_t n = recv(fd, p + off, len - off, 0);
        if (n == 0)
            return false;
        if (n < 0) {
            if (errno == EINTR && !s_stop)
                continue;
            return false;
        }
        off += (size_t)n;
    }
    return true;
}

// The request a connection starts with. 1: the device is imported and the
// connection carries URBs from now on, 0: answered, done.
int UsbipServer::request(int fd, bool attached)
{
    uint8_t hdr[8];
    struct timeval tv = { 5, 0 };

    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    if (!recv_all(fd, hdr, sizeof(hdr)))
        return 0;

    unsigned version = (hdr[0] << 8) | hdr[1];
    unsigned code = (hdr[2] << 8) | hdr[3];

    if (code == OP_REQ_DEVLIST) {
        std::vector<uint8_t> rep(12 + USBIP_DEVICE);
        put16(&rep[0], USBIP_VERSION);
        put16(&rep[2], OP_REP_DEVLIST);
        put32(&rep[4], 0);
        put32(&rep[8], 1);
        fill_device(&rep[12]);

        // One record per interface: class, subclass, protocol
        for (size_t i = 0; i + 9 <= cfg_desc_.size() && cfg_desc_[i] >= 2; i += cfg_desc_[i]) {
            if (cfg_desc_[i + 1] == 4 && cfg_desc_[i + 3] == 0) {
                rep.push_back(cfg_desc_[i + 5]);
                rep.push_back(cfg_desc_[i + 6]);
                rep.push_back(cfg_desc_[i + 7]);
                rep.push_back(0);
            }
        }
        send_to(fd, rep.data(), rep.size());
        VDBG("USBIP", "device list sent");
        return 0;
    }

    if (code == OP_REQ_IMPORT) {
        char busid[33] = "";
        if (!recv_all(fd, busid, 32))
            return 0;

        bool ok = strcmp(busid, BUSID) == 0 && !attached;
        std::vector<uint8_t> rep(8 + (ok ? USBIP_DEVICE : 0));
        put16(&rep[0], USBIP_VERSION);
        put16(&rep[2], OP_REP_IMPORT);
        put32(&rep[4], ok ? 0 : 1);
        if (ok)
            fill_device(&rep[8]);
        if (!send_to(fd, rep.data(), rep.size()))
            return 0;
        if (!ok) {
            if (attached)
                VWARN("USBIP", "second attach refused: the device is in use");
            else
                VWARN("USBIP", "attach of unknown bus id `%s' refused (the device is %s)", busid, BUSID);
            return 0;
        }
        return 1;
    }

    VWARN("USBIP", "unknown request %04x (protocol version %04x)", code, version);
    return 0;
}

void UsbipServer::on_done(UsbUrb& urb)
{
    uint8_t hdr[USBIP_HEADER];
    uint32_t actual = urb.in ? (uint32_t)urb.data.size() : (uint32_t)(urb.status ? urb.pos : urb.data.size());

    memset(hdr, 0, sizeof(hdr));
    put32(hdr + 0, USBIP_RET_SUBMIT);
    put32(hdr + 4, urb.id);
    put32(hdr + 20, (uint32_t)urb.status);
    put32(hdr + 24, actual);

    VTRACE("USBIP", "URB %u done: ep %u %s, status %d, %u bytes", urb.id, urb.ep, urb.in ? "in" : "out", urb.status, actual);
    urbs_done_++;
    if (!send_all(hdr, sizeof(hdr)))
        return;
    if (urb.in && actual)
        send_all(urb.data.data(), actual);
}

// Takes what the kernel has sent so far. False: the client is gone.
bool UsbipServer::service()
{
    uint8_t buf[65536];

    for (;;) {
        ssize_t n = recv(client_fd_, buf, sizeof(buf), MSG_DONTWAIT);
        if (n > 0) {
            rxbuf_.insert(rxbuf_.end(), buf, buf + n);
            if ((size_t)n < sizeof(buf))
                break;
        } else if (n == 0) {
            return false;
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        } else if (errno != EINTR) {
            VWARN("USBIP", "recv: %s", strerror(errno));
            return false;
        }
    }

    UsbHost* host = board_->usb();
    size_t off = 0;

    while (rxbuf_.size() - off >= USBIP_HEADER) {
        const uint8_t* h = rxbuf_.data() + off;
        uint32_t cmd = be32(h);
        uint32_t seq = be32(h + 4);
        uint32_t dir = be32(h + 12);
        uint32_t ep = be32(h + 16);

        if (cmd == USBIP_CMD_UNLINK) {
            uint32_t victim = be32(h + 20);
            bool found = host->unlink(victim);
            uint8_t rep[USBIP_HEADER];

            memset(rep, 0, sizeof(rep));
            put32(rep + 0, USBIP_RET_UNLINK);
            put32(rep + 4, seq);
            put32(rep + 20, found ? (uint32_t)-ECONNRESET : 0);
            VTRACE("USBIP", "unlink of URB %u: %s", victim, found ? "dropped" : "already done");
            unlinks_++;
            off += USBIP_HEADER;
            if (!send_all(rep, sizeof(rep)))
                return false;
            continue;
        }

        if (cmd != USBIP_CMD_SUBMIT) {
            VERR("USBIP", "unknown command %u from the kernel", cmd);
            return false;
        }

        uint32_t flags = be32(h + 20);
        uint32_t len = be32(h + 24);
        if (len > MAX_TRANSFER || ep > 15) {
            VERR("USBIP", "URB %u: bad endpoint %u or length %u", seq, ep, len);
            return false;
        }

        size_t need = USBIP_HEADER + (dir == 0 ? len : 0);
        if (rxbuf_.size() - off < need)
            break;

        std::unique_ptr<UsbUrb> urb(new UsbUrb());
        urb->id = seq;
        urb->ep = (uint8_t)ep;
        urb->in = dir != 0;
        urb->length = len;
        urb->zero_packet = (flags & URB_ZERO_PACKET) != 0;
        memcpy(urb->setup, h + 40, 8);
        if (dir == 0)
            urb->data.assign(h + USBIP_HEADER, h + USBIP_HEADER + len);
        urb->done = [this](UsbUrb& u) { on_done(u); };

        if (ep == 0)
            VTRACE("USBIP", "URB %u: control %02x %02x %02x%02x %02x%02x %u", seq, urb->setup[0], urb->setup[1],
                   urb->setup[3], urb->setup[2], urb->setup[5], urb->setup[4], urb->setup[6] | (urb->setup[7] << 8));
        else
            VTRACE("USBIP", "URB %u: ep %u %s, %u bytes", seq, ep, dir ? "in" : "out", len);

        urbs_in_++;
        off += need;
        host->submit(std::move(urb));
    }
    rxbuf_.erase(rxbuf_.begin(), rxbuf_.begin() + off);
    return true;
}

int UsbipServer::session(int fd)
{
    client_fd_ = fd;
    client_lost_ = false;

    int one = 1;
    struct timeval tv = { 0, 0 };

    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    rxbuf_.clear();
    urbs_in_ = urbs_done_ = unlinks_ = 0;

    VINFO("USBIP", "device attached");

    Kernel& k = board_->kernel();
    UsbHost* host = board_->usb();
    auto t0 = std::chrono::steady_clock::now();
    ps_t ps0 = k.now();

    unsigned tick = 0;
    while (!s_stop && !client_lost_) {
        for (unsigned i = 0; i < 64; i++)
            k.step();
        if (!service())
            break;

        // Others may still ask for the device list; a second attach is refused
        if ((++tick & 0xff) == 0) {
            int other = accept4(listen_fd_, nullptr, nullptr, SOCK_NONBLOCK);
            if (other >= 0) {
                int fl = fcntl(other, F_GETFL);
                fcntl(other, F_SETFL, fl & ~O_NONBLOCK);
                request(other, true);
                close(other);
            }
        }
    }
    host->flush();

    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double sim_ms = (k.now() - ps0) / 1e9;
    const UsbHostStats& st = host->stats();

    VINFO("USBIP", "device detached: %.3f ms simulated in %.1f s (%.0f times slower than real time)", sim_ms, wall,
          sim_ms > 0 ? wall * 1e3 / sim_ms : 0.0);
    VINFO("USBIP", "  %llu URBs, %llu completed, %llu unlink requests",
          (unsigned long long)urbs_in_, (unsigned long long)urbs_done_, (unsigned long long)unlinks_);
    VINFO("USBIP", "  bus: %llu transactions, %llu NAK, %llu timeouts, %llu STALL, %llu bytes in, %llu bytes out, %llu SOF",
          (unsigned long long)st.txn, (unsigned long long)st.nak, (unsigned long long)st.timeouts,
          (unsigned long long)st.stalls, (unsigned long long)st.bytes_in, (unsigned long long)st.bytes_out,
          (unsigned long long)st.sof);
    VINFO("USBIP", "  %llu protocol errors of the device, %u of the ULPI link",
          (unsigned long long)st.errors, board_->usb_phy()->errors());
    for (const std::string& l : host->report())
        VINFO("USBIP", "  %s", l.c_str());
    VINFO("USBIP", "  %s", board_->stream_status().c_str());
    return 0;
}

int UsbipServer::run()
{
    bool fresh = false;

    while (!s_stop) {
        if (!fresh) {
            if (!bring_up())
                return s_stop ? 0 : -EIO;
            fresh = true;
            VINFO("USBIP", "waiting on %s:%u; attach with: sudo usbip%s attach -r %s -b %s", opt_.bind_addr.c_str(),
                  opt_.port, opt_.port == 3240 ? "" : (" --tcp-port " + std::to_string(opt_.port)).c_str(),
                  opt_.bind_addr.c_str(), BUSID);
        }

        struct pollfd pfd = { listen_fd_, POLLIN, 0 };
        if (poll(&pfd, 1, 500) <= 0)
            continue;

        int fd = accept(listen_fd_, nullptr, nullptr);
        if (fd < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
                continue;
            VERR("USBIP", "accept: %s", strerror(errno));
            return -errno;
        }

        if (request(fd, false) == 1) {
            session(fd);
            fresh = false;
            board_.reset();
            close(fd);
            client_fd_ = -1;
            if (opt_.once)
                break;
            continue;
        }
        close(fd);
        client_fd_ = -1;
    }
    return 0;
}

}
