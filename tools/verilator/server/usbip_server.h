// SPDX-License-Identifier: MIT
//
// USB mode of the daemon: the simulated board is exported as a USB/IP
// device, so the Linux kernel can attach it through vhci-hcd:
//
//   sudo modprobe vhci-hcd
//   sudo usbip attach -r 127.0.0.1 -b 1-1         (--tcp-port N if not 3240)
//
// From then on the board is an ordinary USB device of this machine: it shows
// up in lsusb, and the host library opens it through libusb like real
// hardware. The kernel sends its URBs over the TCP connection; the daemon
// turns each of them into transactions of the USB host model (usb/usb_host.h)
// on the ULPI pins of the gateware and returns the result.
//
// What vhci-hcd does itself and never sends: port resets and SET_ADDRESS.
// The daemon therefore resets the bus, runs the high speed handshake (or
// leaves the device in full speed, see UsbHost) and gives the device an
// address before it accepts a client. The descriptors it reads on the way go
// into the USB/IP device list.
//
// Protocol (USB/IP 1.1.1, everything big endian):
//   OP_REQ_DEVLIST / OP_REP_DEVLIST   list of exported devices
//   OP_REQ_IMPORT  / OP_REP_IMPORT    attach; the connection then carries
//   USBIP_CMD_SUBMIT / USBIP_RET_SUBMIT   one URB each way
//   USBIP_CMD_UNLINK / USBIP_RET_UNLINK   cancel a pending URB
//
// One client at a time; every attach gets a freshly built board.

#ifndef VSIM_SERVER_USBIP_SERVER_H
#define VSIM_SERVER_USBIP_SERVER_H

#include "board.h"

#include <memory>
#include <string>
#include <vector>

namespace vsim {

struct UsbipOptions {
    std::string  bind_addr;
    unsigned     port;
    unsigned     dev_addr;      // USB address the daemon gives the device
    bool         once;          // exit when the first client detaches
    BoardOptions board;

    UsbipOptions() : bind_addr("127.0.0.1"), port(3240), dev_addr(1), once(false) {}
};

class UsbipServer {
public:
    explicit UsbipServer(const UsbipOptions& opt);
    ~UsbipServer();

    // Creates the listening socket. 0 or -errno.
    int open();

    // Serves clients until stop() or, with `once`, the first detach.
    int run();

    static void stop();

private:
    bool bring_up();
    bool control(uint8_t type, uint8_t req, uint16_t value, uint16_t index, uint16_t length,
                 std::vector<uint8_t>* data, int* status);
    int  request(int fd, bool attached);
    int  session(int fd);
    bool service();
    void on_done(UsbUrb& urb);
    void fill_device(uint8_t* d) const;
    bool send_all(const void* data, size_t len);

    UsbipOptions  opt_;
    HostMemory    mem_;         // never mapped: there is no PCIe host in USB mode
    std::unique_ptr<Board> board_;
    int           listen_fd_;
    int           client_fd_;
    bool          client_lost_;
    std::vector<uint8_t> rxbuf_;

    std::vector<uint8_t> dev_desc_;
    std::vector<uint8_t> cfg_desc_;
    uint64_t      urbs_in_, urbs_done_, unlinks_;
};

}

#endif
