#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
Userspace USB/IP client for the simulation daemon in USB mode (--usb).

It does what the kernel (vhci-hcd) does after `usbip attach`, without root
and without touching the USB stack of this machine: imports the device,
enumerates it, selects the configuration and reads registers of the board
through the register endpoints (EP1 OUT command, EP1 IN readback).

    vsim_usdr --usb=13240 &
    test/usbip_probe.py --port 13240

Exit code 0: every check passed.
"""

import argparse
import socket
import struct
import sys
import time

USBIP_VERSION = 0x0111
OP_REQ_DEVLIST, OP_REP_DEVLIST = 0x8005, 0x0005
OP_REQ_IMPORT, OP_REP_IMPORT = 0x8003, 0x0003
CMD_SUBMIT, CMD_UNLINK, RET_SUBMIT, RET_UNLINK = 1, 2, 3, 4
ECONNRESET = 104


def recv_all(s, n):
    buf = b""
    while len(buf) < n:
        d = s.recv(n - len(buf))
        if not d:
            raise ConnectionError("daemon closed the connection")
        buf += d
    return buf


class Device:
    def __init__(self, host, port):
        self.addr = (host, port)
        self.sock = None
        self.seq = 0
        self.done = {}          # seqnum -> (command, status, data)

    def devlist(self):
        s = socket.create_connection(self.addr)
        s.sendall(struct.pack(">HHI", USBIP_VERSION, OP_REQ_DEVLIST, 0))
        ver, code, status, n = struct.unpack(">HHII", recv_all(s, 12))
        assert code == OP_REP_DEVLIST and status == 0, "bad device list reply"
        devs = []
        for _ in range(n):
            d = recv_all(s, 312)
            nif = d[311]
            ifs = [tuple(recv_all(s, 4)[:3]) for _ in range(nif)]
            devs.append((d, ifs))
        s.close()
        return devs

    def attach(self, busid):
        s = socket.create_connection(self.addr)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.sendall(struct.pack(">HHI32s", USBIP_VERSION, OP_REQ_IMPORT, 0, busid.encode()))
        ver, code, status = struct.unpack(">HHI", recv_all(s, 8))
        if code != OP_REP_IMPORT or status != 0:
            raise RuntimeError("import of %s refused (status %d)" % (busid, status))
        self.sock = s
        return recv_all(s, 312)

    def detach(self):
        self.sock.close()
        self.sock = None

    def submit(self, ep, direction_in, length=0, data=b"", setup=b"\0" * 8):
        self.seq += 1
        hdr = struct.pack(">IIIII", CMD_SUBMIT, self.seq, 0x00010002, 1 if direction_in else 0, ep)
        hdr += struct.pack(">IIIII", 0, length if direction_in else len(data), 0, 0, 0) + setup
        self.sock.sendall(hdr + (b"" if direction_in else data))
        return self.seq

    def unlink(self, victim):
        self.seq += 1
        hdr = struct.pack(">IIIII", CMD_UNLINK, self.seq, 0x00010002, 0, 0)
        self.sock.sendall(hdr + struct.pack(">I", victim) + b"\0" * 24)
        return self.seq

    def wait(self, seq, timeout=120.0, is_in=None):
        t0 = time.time()
        self.sock.settimeout(timeout)
        while seq not in self.done:
            h = recv_all(self.sock, 48)
            cmd, rseq = struct.unpack(">II", h[:8])
            status, actual = struct.unpack(">iI", h[20:28])
            data = b""
            if cmd == RET_SUBMIT and actual and self.dirs.get(rseq):
                data = recv_all(self.sock, actual)
            self.done[rseq] = (cmd, status, data, actual)
            if time.time() - t0 > timeout:
                raise TimeoutError("no answer to request %d" % seq)
        return self.done.pop(seq)

    dirs = {}

    def xfer(self, ep, direction_in, length=0, data=b"", setup=b"\0" * 8, timeout=120.0):
        seq = self.submit(ep, direction_in, length, data, setup)
        self.dirs[seq] = direction_in
        cmd, status, rdata, actual = self.wait(seq, timeout)
        return status, rdata, actual

    def control(self, bm, req, value, index, length=0, data=b""):
        setup = struct.pack("<BBHHH", bm, req, value, index, length if bm & 0x80 else len(data))
        return self.xfer(0, bool(bm & 0x80), length, data, setup)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=3240)
    ap.add_argument("--busid", default="1-1")
    ap.add_argument("--regs", type=int, default=16, help="registers to read (default 16)")
    ap.add_argument("--speed", choices=("high", "full"), default="high",
                    help="speed the device has to come up in (full: daemon with --usb-full-speed)")
    args = ap.parse_args()

    fails = []

    def check(ok, what):
        print("  %-4s %s" % ("ok" if ok else "FAIL", what))
        if not ok:
            fails.append(what)

    dev = Device(args.host, args.port)

    print("device list")
    devs = dev.devlist()
    check(len(devs) == 1, "one exported device")
    d, ifs = devs[0]
    busid = d[256:288].rstrip(b"\0").decode()
    speed, = struct.unpack(">I", d[296:300])
    vid, pid, bcd = struct.unpack(">HHH", d[300:306])
    print("       %s: %04x:%04x rev %04x, speed %d, interfaces %s" % (busid, vid, pid, bcd, speed, ifs))
    check(busid == args.busid and speed == (3 if args.speed == "high" else 2),
          "bus id %s, %s speed" % (args.busid, args.speed))

    print("attach")
    t0 = time.time()
    dev.attach(args.busid)

    st, dd, _ = dev.control(0x80, 6, 0x0100, 0, 18)
    check(st == 0 and len(dd) == 18 and dd[1] == 1, "device descriptor")
    dvid, dpid = struct.unpack("<HH", dd[8:12])
    check((dvid, dpid) == (vid, pid), "VID:PID %04x:%04x matches the device list" % (dvid, dpid))

    st, cd, _ = dev.control(0x80, 6, 0x0200, 0, 9)
    total = struct.unpack("<H", cd[2:4])[0] if st == 0 and len(cd) == 9 else 0
    st, cd, _ = dev.control(0x80, 6, 0x0200, 0, total)
    check(st == 0 and len(cd) == total and total > 9, "configuration descriptor, %d bytes" % total)
    eps = []
    i = 0
    while i + 2 <= len(cd) and cd[i] >= 2:
        if cd[i + 1] == 5:
            eps.append((cd[i + 2], cd[i + 3] & 3, struct.unpack("<H", cd[i + 4:i + 6])[0]))
        i += cd[i]
    print("       endpoints: " + ", ".join("%02x %s %d" % (a, ["ctrl", "iso", "bulk", "int"][t], m) for a, t, m in eps))

    for idx, name in ((dd[14], "manufacturer"), (dd[15], "product"), (dd[16], "serial")):
        if not idx:
            continue
        st, sd, _ = dev.control(0x80, 6, 0x0300 | idx, 0x0409, 255)
        text = sd[2:sd[0]].decode("utf-16-le", "replace") if st == 0 and len(sd) >= 2 else "?"
        check(st == 0 and len(sd) >= 2 and sd[1] == 3, "string %d (%s): %r" % (idx, name, text))

    st, _, _ = dev.control(0x80, 6, 0x0600, 0, 10)
    print("       device qualifier: %s" % ("present" if st == 0 else "not supported (status %d)" % st))

    st, _, _ = dev.control(0x00, 9, cd[5], 0)
    check(st == 0, "SET_CONFIGURATION %d" % cd[5])
    st, cv, _ = dev.control(0x80, 8, 0, 0, 1)
    check(st == 0 and cv == bytes([cd[5]]), "GET_CONFIGURATION returns %d" % cd[5])

    print("interrupt endpoint")
    ntfy = []
    for _ in range(4):
        seq = dev.submit(2, True, 64)
        dev.dirs[seq] = True
        ntfy.append(seq)

    print("registers (EP1 OUT command, EP1 IN readback)")
    vals = []
    for a in range(args.regs):
        st, _, n = dev.xfer(1, False, data=struct.pack("<I", 0xC0000000 | a))
        if st or n != 4:
            check(False, "register read command %d (status %d)" % (a, st))
            break
        st, rd, _ = dev.xfer(1, True, 4)
        if st or len(rd) != 4:
            check(False, "register readback %d (status %d, %d bytes)" % (a, st, len(rd)))
            break
        vals.append(struct.unpack("<I", rd)[0])
    for a in range(0, len(vals), 4):
        print("       [%02x] %s" % (a, " ".join("%08x" % v for v in vals[a:a + 4])))
    check(len(vals) == args.regs, "%d registers read" % args.regs)

    # Burst read: 4 registers with one command
    st, _, _ = dev.xfer(1, False, data=struct.pack("<I", 0xC0000000 | (3 << 16) | 0))
    st2, rd, _ = dev.xfer(1, True, 16)
    burst = list(struct.unpack("<4I", rd)) if st == 0 and st2 == 0 and len(rd) == 16 else None
    check(burst is not None, "burst read of 4 registers")

    print("unlink")
    for seq in ntfy:
        u = dev.unlink(seq)
        cmd, status, _, _ = dev.wait(u)
        check(cmd == RET_UNLINK and status in (-ECONNRESET, 0), "interrupt URB %d unlinked (status %d)" % (seq, status))

    dev.detach()
    print("%d checks failed, %.1f s" % (len(fails), time.time() - t0))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
