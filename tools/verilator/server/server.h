// SPDX-License-Identifier: MIT
//
// The daemon side of the simulator link.
//
// The client is the host library (usdr-lib, built with ENABLE_VERILATOR).
// It connects to a Unix socket and talks in the packets of vpu.h:
//
//   client -> daemon   VPT_MEMORY_WRITE_32     register write (BAR0)
//                      VPT_MEMORY_READ_REQ_32  register read (BAR0), tagged
//                      VPT_MMAP_REGON_32       grant device access to host memory
//   daemon -> client   VPT_GET_UUID            device identifier, sent first
//                      VPT_MEMORY_READ_CPLD_LAST / VPT_MEMORY_READ_CPL
//                      VPT_INTERRUPT_NOTIFICATON   MSI
//
// Data words travel as the CPU sees them in memory. Host memory itself is
// not sent: both sides map the file `<socket>.mmap`.
//
// One client at a time. Every connection gets a freshly built board, so a
// session always starts from power-on.

#ifndef VSIM_SERVER_SERVER_H
#define VSIM_SERVER_SERVER_H

#include "board.h"

#include <string>
#include <vector>

namespace vsim {

struct ServerOptions {
    std::string  socket_path;
    std::string  tlp_dump;
    bool         once;          // exit when the first client disconnects
    bool         iommu;         // check device access to host memory
    BoardOptions board;

    ServerOptions() : socket_path("verilator.sock"), once(false), iommu(true) {}
};

class Server : public Pcie7Listener {
public:
    explicit Server(const ServerOptions& opt);
    ~Server();

    // Creates the socket and the memory file. 0 or -errno.
    int open();

    // Serves clients until stop() (from a signal handler) or, with `once`, the first disconnect.
    int run();

    static void stop();

    void on_read_done(uint8_t tag, const uint32_t* mem_dw, unsigned n, bool ok) override;
    void on_msi(unsigned vector) override;

private:
    int  session(int fd);
    bool service(Board* board);
    bool handle_packet(Board* board, unsigned type, unsigned tag, const uint32_t* body, unsigned dws);
    bool send_packet(unsigned type, unsigned tag, const void* body, unsigned bytes);

    ServerOptions opt_;
    HostMemory    mem_;
    TlpLog        log_;
    int           listen_fd_;
    int           client_fd_;
    bool          client_lost_;
    std::vector<uint8_t> rxbuf_;
};

}

#endif
