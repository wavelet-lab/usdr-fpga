// SPDX-License-Identifier: MIT

#include "server.h"
#include "../core/log.h"

extern "C" {
#include "unix_vll.h"
#include "vpu.h"
}

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <sys/socket.h>
#include <unistd.h>

namespace vsim {

static volatile sig_atomic_t s_stop = 0;

void Server::stop()
{
    s_stop = 1;
}

Server::Server(const ServerOptions& opt)
    : opt_(opt)
    , listen_fd_(-1)
    , client_fd_(-1)
    , client_lost_(false)
{
}

Server::~Server()
{
    if (listen_fd_ >= 0) {
        close(listen_fd_);
        unlink(opt_.socket_path.c_str());
    }
}

int Server::open()
{
    struct vll_chan ch;

    unlink(opt_.socket_path.c_str());
    int res = vll_chan_create(&ch, opt_.socket_path.c_str());
    if (res) {
        VERR("SRV", "unable to create socket %s: %s", opt_.socket_path.c_str(), strerror(res < 0 ? -res : res));
        return res < 0 ? res : -res;
    }
    listen_fd_ = ch.fd;

    std::string mempath = opt_.socket_path + ".mmap";
    res = mem_.create(mempath);
    if (res) {
        VERR("SRV", "unable to create host memory file %s: %s", mempath.c_str(), strerror(-res));
        return res;
    }
    mem_.set_check(opt_.iommu);

    if (!opt_.tlp_dump.empty() && !log_.open(opt_.tlp_dump)) {
        VERR("SRV", "unable to create TLP dump %s: %s", opt_.tlp_dump.c_str(), strerror(errno));
        return -EIO;
    }
    return 0;
}

int Server::run()
{
    while (!s_stop) {
        VINFO("SRV", "waiting for a client on %s", opt_.socket_path.c_str());

        int fd = accept(listen_fd_, nullptr, nullptr);
        if (fd < 0) {
            if (errno == EINTR)
                continue;
            VERR("SRV", "accept: %s", strerror(errno));
            return -errno;
        }

        int res = session(fd);
        close(fd);
        client_fd_ = -1;

        if (res)
            return res;
        if (opt_.once)
            break;
    }
    return 0;
}

int Server::session(int fd)
{
    std::unique_ptr<Board> board(create_board());
    std::string error;

    g_log_time_ps = 0;
    mem_.clear();
    rxbuf_.clear();
    client_fd_ = fd;
    client_lost_ = false;

    if (!board->init(opt_.board, &mem_, log_.active() ? &log_ : nullptr, &error)) {
        VERR("SRV", "%s", error.c_str());
        return -EINVAL;
    }
    board->pcie().set_listener(this);

    if (log_.active())
        log_.note(0, 0, "session start, board %s", board->name());

    VINFO("SRV", "client connected, board %s powers on", board->name());
    board->power_on_reset();

    if (!send_packet(VPT_GET_UUID, 0, board->uuid(), 16))
        return 0;

    auto t0 = std::chrono::steady_clock::now();
    uint64_t c0 = board->master_clock()->cycles();
    Kernel& k = board->kernel();

    while (!s_stop && !client_lost_) {
        for (unsigned i = 0; i < 64; i++)
            k.step();
        if (!service(board.get()))
            break;
    }

    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    uint64_t cycles = board->master_clock()->cycles() - c0;
    const Pcie7Stats& st = board->pcie().stats();

    VINFO("SRV", "client disconnected: %.3f ms simulated in %.1f s (%.0f kHz)",
          k.now() / 1e9, wall, wall > 0 ? cycles / wall / 1e3 : 0.0);
    VINFO("SRV", "  host: %llu writes, %llu reads, %llu completions, %llu MSI",
          (unsigned long long)st.host_wr, (unsigned long long)st.host_rd,
          (unsigned long long)st.cpl_to_host, (unsigned long long)st.msi);
    VINFO("SRV", "  device DMA: %llu MemWr (%llu bytes), %llu MemRd (%llu bytes), %llu protocol errors",
          (unsigned long long)st.dev_wr, (unsigned long long)st.dev_wr_bytes,
          (unsigned long long)st.dev_rd, (unsigned long long)st.dev_rd_bytes,
          (unsigned long long)st.errors);
    VINFO("SRV", "  %s", board->stream_status().c_str());

    if (log_.active())
        log_.note(board->pcie().cycle(), k.now(), "session end");
    return 0;
}

// Takes what the client has sent so far. False: the client is gone.
bool Server::service(Board* board)
{
    uint8_t buf[16384];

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
            VWARN("SRV", "recv: %s", strerror(errno));
            return false;
        }
    }

    size_t off = 0;
    while (rxbuf_.size() - off >= sizeof(struct pheader)) {
        struct pheader ph;
        memcpy(&ph, rxbuf_.data() + off, sizeof(ph));

        if (ph.size < sizeof(ph) || (ph.size % 4)) {
            VERR("SRV", "broken packet from the client (type %u, size %u)", ph.type, ph.size);
            return false;
        }
        if (rxbuf_.size() - off < ph.size)
            break;

        uint32_t body[16384];
        unsigned dws = (ph.size - sizeof(ph)) / 4;
        memcpy(body, rxbuf_.data() + off + sizeof(ph), dws * 4);
        off += ph.size;

        if (!handle_packet(board, ph.type, ph.tag, body, dws))
            return false;
    }
    rxbuf_.erase(rxbuf_.begin(), rxbuf_.begin() + off);
    return true;
}

bool Server::handle_packet(Board* board, unsigned type, unsigned tag, const uint32_t* body, unsigned dws)
{
    switch (type) {
    case VPT_MEMORY_WRITE_32:
        if (dws < 2)
            break;
        VTRACE("SRV", "MemWr [%08x] %u DW: %08x%s", body[0], dws - 1, body[1], dws > 2 ? " ..." : "");
        board->pcie().mem_write(body[0], body + 1, dws - 1);
        return true;

    case VPT_MEMORY_READ_REQ_32:
        if (dws != 2 || body[1] == 0 || body[1] > 1024)
            break;
        VTRACE("SRV", "MemRd [%08x] %u DW tag %02x", body[0], body[1], tag);
        board->pcie().mem_read(body[0], body[1], (uint8_t)tag);
        return true;

    case VPT_MMAP_REGON_32:
        if (dws != 3)
            break;
        VDBG("SRV", "host memory %08x + %08x: device %s%s%s", body[0], body[1],
             (body[2] & VPT_MRF_READ) ? "read " : "", (body[2] & VPT_MRF_WRITE) ? "write" : "",
             (body[2] & 3) ? "" : "no access");
        mem_.grant(body[0], body[1],
                   ((body[2] & VPT_MRF_READ) ? HostMemory::ACC_READ : 0) |
                   ((body[2] & VPT_MRF_WRITE) ? HostMemory::ACC_WRITE : 0));
        return true;

    default:
        VERR("SRV", "unknown request type %u from the client", type);
        return false;
    }

    VERR("SRV", "malformed request type %u (%u DW) from the client", type, dws);
    return false;
}

bool Server::send_packet(unsigned type, unsigned tag, const void* body, unsigned bytes)
{
    uint8_t pkt[sizeof(struct pheader) + 4096];
    struct pheader ph;

    ph.type = (uint8_t)type;
    ph.tag = (uint8_t)tag;
    ph.size = (uint16_t)(sizeof(ph) + bytes);
    memcpy(pkt, &ph, sizeof(ph));
    if (bytes)
        memcpy(pkt + sizeof(ph), body, bytes);

    size_t off = 0;
    while (off < ph.size) {
        ssize_t n = send(client_fd_, pkt + off, ph.size - off, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR)
                continue;
            client_lost_ = true;
            return false;
        }
        off += (size_t)n;
    }
    return true;
}

void Server::on_read_done(uint8_t tag, const uint32_t* mem_dw, unsigned n, bool ok)
{
    if (ok) {
        VTRACE("SRV", "CplD tag %02x: %08x%s", tag, mem_dw[0], n > 1 ? " ..." : "");
        send_packet(VPT_MEMORY_READ_CPLD_LAST, tag, mem_dw, n * 4);
    } else {
        send_packet(VPT_MEMORY_READ_CPL, tag, nullptr, 0);
    }
}

void Server::on_msi(unsigned vector)
{
    VTRACE("SRV", "MSI %u", vector);
    send_packet(VPT_INTERRUPT_NOTIFICATON, vector, nullptr, 0);
}

}
