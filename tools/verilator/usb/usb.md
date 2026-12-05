# USB mode of the simulation daemon

How `vsim_<board> --usb` puts the gateware on a USB bus: the ULPI PHY model,
the USB host and its scheduler, the USB/IP server, and the two ways a host
program reaches the simulated device (the kernel's `vhci-hcd`, or a libusb
stand-in loaded with `LD_PRELOAD`).

The command line options, example runs and the trace format are in
[../README.md](../README.md#usb-mode). This file describes how it works.

## Contents

1. [The stack](#1-the-stack)
2. [Time](#2-time)
3. [ULPI PHY model](#3-ulpi-phy-model)
4. [USB host model](#4-usb-host-model)
5. [USB/IP server](#5-usbip-server)
6. [System wide device: the kernel's vhci-hcd](#6-system-wide-device-the-kernels-vhci-hcd)
7. [Without the kernel: the LD_PRELOAD libusb](#7-without-the-kernel-the-ld_preload-libusb)
8. [Statistics and fault injection](#8-statistics-and-fault-injection)
9. [What is not modelled](#9-what-is-not-modelled)

## 1. The stack

```
 host program (usdr_dm_create, ...)
   usdr-lib, "usb" transport
     libusb API
       |                                   |
 real libusb -> Linux USB core        libusbip_libusb.so (LD_PRELOAD)
       |        vhci-hcd (kernel)          |
       +----------------+------------------+
                        |  USB/IP over TCP: one message per URB
 +----------------------v-----------------------------------------------+
 | vsim_<board> --usb                                                   |
 |                                                                      |
 |  UsbipServer   server/usbip_server.cpp   URB <-> UsbUrb              |
 |       |  submit() / done()                                           |
 |  UsbHost       usb/usb_host.cpp          bus reset, SOF, scheduler,  |
 |       |                                  token / data / handshake    |
 |       |  host_commit() / dev_packet()    whole packets, bit times    |
 |  UlpiPhy       usb/ulpi_phy.cpp          wire timing, bit stuffing,  |
 |       |                                  RXCMD / TXCMD, registers    |
 |       |  dir nxt stp data[7:0], 60 MHz                               |
 |  Verilated gateware: usb2_phy_chirp -> usb2_tran_if -> endpoints     |
 +----------------------------------------------------------------------+
```

| File | What it is |
|------|------------|
| `usb/ulpi_phy.h`, `.cpp` | `UlpiPhy`: the PHY chip and the wire |
| `usb/usb_host.h`, `.cpp` | `UsbHost`: root port, host controller, scheduler |
| `usb/usb_pkt.h` | PIDs, CRC5, CRC16 |
| `server/usbip_server.h`, `.cpp` | `UsbipServer`: USB/IP protocol, session |
| `host/usbip_libusb/usbip_libusb.c` | libusb on top of USB/IP, built as `libusbip_libusb.so` |
| `test/usbip_probe.py` | USB/IP client in Python, a self test |

The board is started in its USB startup mode: `rtl/vsim_<board>.v` has a
`usb_mode` input that sets the startup strap in `hwcfg_port` and
`usb2_altrst_valid`, as the startup sequencer of the real top level does when
there is no PCIe link. The PCIe bridge model is not attached in this mode.

`UlpiPhy` and `UsbHost` are `Component`s of the simulation kernel on the
60 MHz PHY clock. The PHY is attached first, so in every cycle the host sees
the state the PHY has just computed. Both `sample()` the pins before the clock
edge; only the PHY drives pins.

The split between the two models: `UsbHost` only knows whole packets and when
they start and end on the wire. `UlpiPhy` turns a host packet into what the
link sees on the ULPI pins cycle by cycle, and what the link transmits back
into a packet with a start and an end time.

## 2. Time

All bus times are counted in **high speed bit times** (bt), 1/480 us; a
60 MHz clock cycle is 8 bt. Full speed uses the same unit: one full speed bit
is 40 bt, 5 cycles.

Simulation time only advances while the daemon steps the kernel:

- during bring-up (bus reset, enumeration by the daemon);
- while a client is attached. The kernel then runs without pause, whether
  there are URBs or not: an idle bus still carries start of frame packets and
  the gateware keeps running.

While the daemon waits for a client the simulation stands still.

The simulation is about 1000 times slower than the hardware (xSDR: 2000).
Everything on the host side that is measured in wall-clock time sees a very
slow device: see `timescale` in sections 6 and 7.

## 3. ULPI PHY model

`UlpiPhy` is a USB3320 class ULPI 1.1 PHY in peripheral (device) mode. It is
a C++ port of the PHY of the RTL test bench (`sym/usb2_core/ulpi_hs_phy.sv`),
extended with full speed. One `sample()` per clock cycle computes the next
state from the pins before the edge, like a register stage; `dir`, `nxt` and
`data` are driven after the edge.

### 3.1 ULPI transactions the model handles

| Transaction | On the pins | Notes |
|-------------|-------------|-------|
| Power on | `dir` = 1 for 40 cycles (`UlpiConfig::reset_cycles`), RXCMD on the bus | The link may hold `stp` high until it first releases it |
| RXCMD burst | `dir` rises, turnaround, one RXCMD (`nxt` = 0), `dir` falls | Sent when the line state differs from the last one reported and the link is not driving a TXCMD |
| Register write | TXCMD `10aaaaaa`, `nxt`; data byte, `nxt`; `stp` | Registers 04h (Function Control) and 0Ah (OTG Control) only |
| Function Control Reset | write of 04h with bit 5 | `dir` = 1 for 40 cycles; Function Control back to 41h, OTG Control to 06h |
| Transmit | TXCMD `0100pppp`, then bytes taken with `nxt`, `stp` ends | The PHY builds the PID byte from `pppp`. `stp` with data 00h: normal end; with FFh: abort |
| Chirp | TXCMD 40h (NOPID) with OpMode = 10, data 00h, `stp` ends | The device chirp K lasts from the accepted TXCMD to `stp` |
| Receive, high speed | `dir` rises with `nxt` = 1 (RxActive), bytes with `nxt` = 1, RXCMD with `nxt` = 0 in between, an RXCMD with RxActive = 0, `dir` falls | |
| Receive, full speed | `dir` rises with `nxt` = 0, RXCMDs with the line state, RxActive set after the SYNC, bytes, SE0 in the EOP, RXCMD with RxActive = 0 and J, `dir` falls | See 3.4 |

RXCMD byte: `{0, 1, RxEvent[1:0], 1, 1, LineState[1:0]}` - ID = 1 (B device),
VBUS valid. RxEvent is 00 (idle) or 01 (RxActive). RxError (11) and
HostDisconnect (10) are never generated.

Arbitration on the bus: a packet from the host has priority. If it arrives in
the cycle in which the link puts a TXCMD on the bus, the PHY takes the bus
(`dir`) and the TXCMD is not accepted; the link has to present it again when
`dir` falls. Once a TXCMD is accepted the PHY never interrupts the transfer.

### 3.2 Line state

| Transceiver (Function Control) | LineState in RXCMD |
|--------------------------------|--------------------|
| XcvrSelect = 00 and OpMode not 10 (high speed) | 00: squelch (idle), 01: activity. Stays "squelch" inside a packet, as on the USB3320 |
| otherwise (full speed, chirp mode) | 00: SE0, 01: J, 10: K |

The line itself is what the host drives (`set_host_line()`: SE0 in the reset
and as high speed idle, J / K for the chirps, J as full speed idle), K while
the device chirps, and J when nothing is attached.

### 3.3 High speed timing

A packet on the wire is SYNC (32 bt), the bytes with bit stuffing (a 0 after
six 1s), and the EOP (8 bt; 40 bt for SOF).

| Direction | Timing (`UlpiConfig`) |
|-----------|-----------------------|
| host -> device | A byte goes to the link `rx_lat` = 4 cycles after it is complete on the wire. RxActive drops `rx_end` = 4 cycles after the EOP |
| device -> host | SYNC starts `tx_start` = 2 cycles after the TXCMD is accepted. `nxt` stays high and drops for one cycle per 8 stuffed bits, so the link is paced at the wire rate |

The end of a device packet is `start + 32 + bits + 8`, with `bits` counted
including the stuffed ones.

### 3.4 Full speed timing

Selected by the link with Function Control = 45h (XcvrSelect = 01, TermSelect
= 1). A packet is SYNC (8 bits, KJKJKJKK), the bytes with NRZI and bit
stuffing, and the EOP: SE0 for 2 bits, J for 1.

Host -> device:

```
 wire   J | K J K J K J K K | PID ...            | SE0 SE0 | J
 dir    ___/~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~\___
 RXCMD     K J K ... (RxActive=0)   J/K (RxActive=1)   SE0   J (RxActive=0)
 nxt    ______________________________/~\____/~\__________________   one byte per 40 cycles
```

- `dir` rises `fs_rx_cmd` = 4 cycles after the first K. Every cycle without
  a data byte carries an RXCMD with the line state the wire had 4 cycles
  before: the J / K of each bit, SE0 during the EOP.
- RxActive is set 2 cycles after the SYNC.
- A byte goes to the link `fs_rx_lat` = 4 cycles after it is complete.
- RxActive = 0 comes `fs_rx_end` = 17 cycles after the start of the EOP, that
  is after the SE0 -> J transition, with line state J. Then `dir` falls.

Device -> host:

- SYNC starts `fs_tx_start` = 8 cycles after the TXCMD is accepted.
- `nxt` takes the next byte one bit before the wire needs it: one byte per
  40 cycles, plus 5 per stuffed bit.
- `stp` ends the packet while its last byte and the EOP are still to go out.
  Until then no TXCMD is accepted. The EOP is reported with an RXCMD burst:
  SE0, then J.

The numbers are the ones of the ULPI 1.1 table of PHY pipeline delays
(RXCMD delay 4, RX end delay 17 to 18, TX start delay 6 to 10 cycles). They
were written from memory of that table and not checked against a USB3320.

### 3.5 What the PHY checks

Every violation is counted (`errors()`, "protocol errors of the ULPI link" in
the session summary) and the first 20 are logged with the cycle number.

| Check | Message |
|-------|---------|
| The link drives the bus while `dir` = 1 | `link drives the bus while dir = 1` |
| `stp` with no transfer in progress | `stp while no transfer is in progress` |
| `stp` before `nxt` took the TXCMD | `stp before the TXCMD was accepted` |
| `stp` with data other than 00h / FFh | `stp with data other than 00h / FFh` |
| Transmit aborted with FFh | `device packet aborted (stp + FFh)` |
| TXCMD `11xxxxxx` (register read) | `register read TXCMD (not supported by the PHY model)` |
| TXCMD transmit with bits 5:4 set | `TXCMD transmit with extended PID bits set` |
| NOPID transmit outside OpMode 10 | `NOPID transmit outside chirp OpMode` |
| Non-zero data during the chirp | `non-zero data during chirp` |
| Register write: `stp` with the data, or none after it | `stp together with register data`, `no stp after register write data` |
| Register other than 04h / 0Ah | `write to a ULPI register the PHY model does not have` |
| Transmit with XcvrSelect = 1x | `transmit with a low speed transceiver selected (not modelled)` |
| Device packet starts before the host packet has left the wire | `device packet collides with a host packet on the wire` |

### 3.6 Interface to the host model

| Call | Meaning |
|------|---------|
| `set_attached()`, `set_host_line()` | Plug in; drive SE0 / J / K |
| `host_commit(pkt, n, &start, &end, full_speed, lost)` | Put a packet (PID byte first, CRC included) on the wire now. Returns its start and end. `lost`: it takes its time but is not given to the link |
| `wire_free_bt()` | End of the last packet of either side |
| `dev_tx_count()` | Device packets started (TXCMD accepted) |
| `dev_pkt_count()`, `dev_packet()` | Device packets complete (`stp`), and the last one |
| `dev_tx_start_bt()`, `dev_packet_end_bt()` | Its SYNC start and end on the wire |
| `dev_chirp()`, `func_ctrl()`, `high_speed()`, `full_speed()` | Chirp K in progress; Function Control (40h: high speed, 45h: full speed) |
| `wire_stats()` | Packet counters, see section 8 |

## 4. USB host model

`UsbHost` is the root port the device is plugged into, the host controller
and its scheduler in one. Its user (the USB/IP server) gives it transfers:

```cpp
struct UsbUrb {
    uint32_t id;            // handle of the owner (USB/IP seqnum)
    uint8_t  ep;  bool in;  // endpoint number and direction
    uint8_t  setup[8];      // control transfers
    std::vector<uint8_t> data;  // OUT: payload; IN: what the device sent
    uint32_t length;        // IN: bytes asked for
    bool     zero_packet;   // OUT: end a multiple of the packet size with a ZLP
    int      status;        // 0 or -errno
    std::function<void(UsbUrb&)> done;
};

host->submit(std::move(urb));   // queued on its endpoint
host->unlink(id);               // true: it was pending and is dropped
```

### 4.1 Bus reset and speed

`connect()` starts the link state machine. Times are simulation time.

```
 L_SETTLE   33 us           the gateware initializes the PHY (60h, 0Ah, 45h)
 L_WAIT_K   host drives SE0 device sees the reset after 4.3 us, writes 54h, chirps K
 L_IN_K     device chirp K  1.09 ms with this gateware (8 ms allowed)
   |
   +-- port with high speed --------------------------------------------+
   |   L_GAP      10 us                                                 |
   |   L_HOST_K / L_HOST_J   8 pairs of K, J, 50 us each                |
   |              the device writes 40h after the third J               |
   |   L_HS_WAIT  SE0 (high speed idle), 20 us; Function Control = 40h? |
   |   L_UP       high speed                                            |
   |                                                                    |
   +-- port without (set_high_speed(false), --usb-full-speed) ----------+
       L_FS_SE0   SE0 for another 2.5 ms: the device gives up waiting
                  after 1.09 ms (T_WTFS) and writes 45h
       L_FS_J     J for 100 us; Function Control = 45h?
       L_UP       full speed
```

A device that sends no chirp within 7 ms is taken as full speed only and
goes the second way too. If Function Control does not have the expected
value at the end the link is `LINK_FAILED`.

A real host holds the reset for at least 10 ms; the model ends it as soon as
the handshake is over to save simulation time.

### 4.2 Timing

| | High speed | Full speed |
|--|-----------|------------|
| Start of frame | every 125 us, frame number = microframe / 8 | every 1 ms |
| Between two host packets | 88 bt | 3 bits after the SE0 -> J of the EOP (2 required) |
| Device packet -> host handshake | 88 bt | 3 bits |
| Host waits for an answer | 816 bt | 18 bits |
| Device has to answer within | 192 bt (+16 tolerance) | 2 to 6.5 bits (7.5 at the host) |
| Bulk / interrupt packet size | from the descriptor | from the descriptor, at most 64 |
| PING | yes | no |
| Interrupt interval | 2^(bInterval-1) microframes | bInterval frames |

An answer outside the window is a protocol error of the device (`response
time` in the statistics); the transaction is still carried out.

### 4.3 Endpoints

The host keeps one record per endpoint and direction: type, packet size,
polling interval, data toggle, PING state, and a queue of URBs. Only the URB
at the head of a queue is worked on.

It learns the endpoints by **following the control traffic it carries**:

| Request seen (completed without error) | What the host does |
|----------------------------------------|--------------------|
| GET_DESCRIPTOR(device) | Packet size of endpoint 0 from `bMaxPacketSize0` |
| GET_DESCRIPTOR(configuration) | Type, packet size and interval of every endpoint. Full speed: a bulk or interrupt size above 64 is cut to 64, as the Linux USB core does |
| SET_ADDRESS | Uses the new address after 200 us of recovery |
| SET_CONFIGURATION, SET_INTERFACE | All data toggles to DATA0, PING state cleared |
| CLEAR_FEATURE(ENDPOINT_HALT) | Toggle of that endpoint to DATA0 |

Before the configuration descriptor has been read an unknown endpoint is
taken as bulk with 512 byte packets (64 in full speed).

### 4.4 The scheduler

One transaction is on the bus at a time. Whenever the bus is free the host
decides what comes next, in this order:

1. **Start of frame**, if its time has come. If the host was held up past a
   whole period the time base starts again from now.
2. **The next endpoint with work**, round robin over the endpoint records. An
   endpoint has work if its queue is not empty and its `next` time has
   passed. Only interrupt endpoints wait: after every transaction, a NAK
   included, the next poll is one interval later (and every endpoint waits
   200 us after SET_ADDRESS). Bulk and control endpoints
   are tried again as soon as their turn comes round, so a busy endpoint
   shows up as a long run of NAKs.
3. **Frame boundary**: the transaction is not started if its worst case
   length (maximum bit stuffing, the latest allowed answer) does not fit
   before the next start of frame. The bus then stays idle until the SOF.

One turn of an endpoint is one transaction, not one transfer: a long bulk
transfer and a pending interrupt IN interleave packet by packet.

### 4.5 Transactions

```
 IN        host: IN token          device: DATA0/1 | NAK | STALL     host: ACK (after DATA)
 OUT       host: OUT token, DATA   device: ACK | NAK | NYET | STALL
 SETUP     host: SETUP token, DATA0 (8 bytes)      device: ACK
 PING      host: PING token        device: ACK | NAK | STALL         (high speed bulk OUT)
```

Tokens carry the CRC5, DATA packets the CRC16. What the host does with the
answer:

| Answer | Effect |
|--------|--------|
| DATA with the expected toggle | Payload appended to the URB, toggle flipped, ACK sent |
| DATA with the other toggle | ACK sent, payload dropped. Counted as `DATA0/DATA1 out of sequence`: the host acknowledged every packet it took, so this is not a legal repeat |
| DATA longer than the packet size | Babble: no ACK, URB ends with `-EOVERFLOW` |
| DATA with a bad CRC16 or PID | No ACK, one strike |
| ACK (to OUT / SETUP) | Position advanced, toggle flipped |
| NAK | Retried at the next turn. High speed bulk OUT: PING first |
| NYET | Data accepted; PING before the next OUT |
| STALL | URB ends with `-EPIPE` |
| nothing within the timeout | One strike. High speed bulk OUT: PING first |

**Three strikes** in a row end the URB with `-EPROTO`. Any valid answer of
the device, a NAK included, clears the count.

Transfers:

- **Control**: SETUP (DATA0), data stage in packets of the endpoint 0 size
  starting with DATA1, status stage in the opposite direction with a zero
  length DATA1. An IN data stage ends with a short packet or when
  `wLength` bytes have arrived.
- **Bulk / interrupt IN**: ends with a short packet or when `length` bytes
  have arrived; more data than asked for gives `-EOVERFLOW`.
- **Bulk / interrupt OUT**: packets of the endpoint size; a zero length
  packet at the end if `zero_packet` is set and the length is a multiple of
  the packet size, and for a transfer of length 0.

`unlink()` removes a queued URB. If its transaction is on the wire the
transaction is finished first and the URB is then dropped without a `done`
call.

## 5. USB/IP server

USB/IP is the protocol of the Linux `usbip` tools: a TCP connection that
carries URBs, one message each way per URB. `UsbipServer` implements the
server ("stub") side of version 1.1.1 for exactly one device with bus id
`1-1`. Everything is big endian.

### 5.1 Life of the daemon

```
 start
   build the board, power on reset
   UsbHost::connect(), run until the link is up            (~2 ms, full speed ~3.7 ms)
   GET_DESCRIPTOR(device, 64 bytes) at address 0
   SET_ADDRESS(--usb-addr, default 1)
   GET_DESCRIPTOR(device), GET_DESCRIPTOR(configuration)
   listen on 127.0.0.1:PORT, simulation paused       <--------------+
 OP_REQ_DEVLIST   -> answered, connection closed                    |
 OP_REQ_IMPORT    -> attached: the session                          |
   loop: 64 kernel steps, then read the socket without blocking     |
         every 256 loops: accept other connections (device list     |
         answered, a second import refused)                         |
   client closes the connection                                     |
   session summary and statistics, board destroyed                  |
   a new board is built and brought up  (or exit with --once) ------+
```

The daemon does the reset and the addressing itself because the client never
asks for them: `vhci-hcd` completes port resets and SET_ADDRESS on its own.
The descriptors read on the way fill the device record.

Every attach gets a **freshly built board**: there is no way to detach and
attach again to the same simulation state.

### 5.2 Messages

Before the import, on a new connection:

| Request | Reply |
|---------|-------|
| `OP_REQ_DEVLIST` (8005h): version, code, status | `OP_REP_DEVLIST` (0005h): status, device count 1, the device record, then 4 bytes per interface (class, subclass, protocol, pad) |
| `OP_REQ_IMPORT` (8003h): + bus id, 32 bytes | `OP_REP_IMPORT` (0003h): status 0 and the device record; status 1 for an unknown bus id or when a client is already attached |

Device record (`struct usbip_usb_device`, 312 bytes): path
`/sys/devices/vsim/<board>/usb1/1-1`, bus id `1-1`, busnum 1, devnum 2,
speed (2: full, 3: high), idVendor, idProduct, bcdDevice, device class
triple, bConfigurationValue, bNumConfigurations, bNumInterfaces.

After the import, 48 byte headers:

| Offset | `CMD_SUBMIT` (1) | `RET_SUBMIT` (3) | `CMD_UNLINK` (2) | `RET_UNLINK` (4) |
|--------|------------------|------------------|------------------|------------------|
| 0 | command | command | command | command |
| 4 | seqnum | seqnum | seqnum | seqnum |
| 12 | direction (0: OUT, 1: IN) | | | |
| 16 | endpoint | | | |
| 20 | transfer flags | status | seqnum to unlink | status |
| 24 | buffer length | actual length | | |
| 40 | setup, 8 bytes | | | |
| 48 | OUT data | IN data | | |

- `CMD_SUBMIT` becomes a `UsbUrb` with `id` = seqnum and is given to
  `UsbHost::submit()`. `URB_ZERO_PACKET` (0040h) of the transfer flags sets
  `zero_packet`. Start frame, number of packets and interval are ignored
  (no isochronous transfers; the interval comes from the descriptor).
- The `done` callback sends `RET_SUBMIT` with the status and, for IN, the
  data. For a failed OUT the actual length is what the device acknowledged.
- `CMD_UNLINK` calls `UsbHost::unlink()`. Status `-ECONNRESET`: the URB was
  pending and is dropped, no `RET_SUBMIT` follows. Status 0: it had already
  completed.
- A transfer may be up to 16 MiB.

Status values a client sees: 0, `-EPIPE` (STALL), `-EOVERFLOW` (babble, or
more data than asked for), `-EPROTO` (three strikes).

## 6. System wide device: the kernel's vhci-hcd

`vhci-hcd` is a virtual host controller of the Linux kernel. `usbip attach`
connects to a USB/IP server and hands the socket to it; the kernel then
enumerates the device like one on a real port. The board shows up in `lsusb`
and every program on the machine can open it through the normal libusb.

Needed: the `vhci-hcd` module and the `usbip` tool (package `usbip` or
`linux-tools-<kernel>`, depending on the distribution), and root for the two
commands below.

```sh
vsim_usdr --usb &                               # listens on 127.0.0.1:3240

sudo modprobe vhci-hcd
usbip list -r 127.0.0.1                         # shows 1-1 with VID:PID
sudo usbip attach -r 127.0.0.1 -b 1-1           # --tcp-port N with --usb=N

lsusb -d 3727:1001                              # uSDR (xSDR: 3727:1011)
usdr_dm_sensors -d bus=usb@<bus>/<port>/<addr>,timescale=1000 -t temp

usbip port                                      # port number of the device
sudo usbip detach -p <port>
```

Things to know:

- **Permissions.** The device node is created by udev like for hardware: the
  usual udev rule for the board's VID:PID applies, or run the host program
  as root.
- **Select the device.** A real board on the same machine has the same
  VID:PID. Pass `bus=usb@<bus>/<port>/<addr>` with the numbers from `lsusb`
  and `lsusb -t`.
- **`timescale=1000`.** usdr-lib waits 1 s of wall-clock time for the
  interrupt of an I2C or SPI operation, and a program gives a stream buffer a
  fixed time (2.25 s in `usdr_dm_create`). The device parameter `timescale`
  multiplies both. It is one of the usdr-lib changes listed in the
  [README](../README.md#1-host-library-with-the-verilator-transport).
- **Kernel timeouts** (5 s per control transfer during enumeration) are met
  with a wide margin: a control transfer takes tens of microseconds of bus
  time, tens of milliseconds of wall-clock time.
- **No bus reset from the host side.** `vhci-hcd` answers port resets and
  SET_ADDRESS itself, so `libusb_reset_device()` does not reset the gateware
  as it does on hardware. The one bus reset is the one of the daemon at
  start; for a new reset detach, and attach to the new board.
- **Speed.** With `--usb-full-speed` the device is exported as a full speed
  device and the kernel treats it as one.
- **Detach** before stopping the daemon. If the daemon goes away first the
  kernel sees the device unplugged.

This path could not be run on the development machine (no root there). The
server side was exercised with the same protocol by the Python client and by
the preload library below.

## 7. Without the kernel: the LD_PRELOAD libusb

`host/usbip_libusb/usbip_libusb.c` is built as `libusbip_libusb.so` when
`libusb.h` is installed. It defines the functions of the libusb-1.0 API
itself and implements them as a USB/IP client. Preloaded into a program, the
dynamic linker resolves the program's (and usdr-lib's) `libusb_*` calls to it
before the real libusb, so the program talks to the daemon directly:

```sh
vsim_usdr --usb=13240 &

LD_PRELOAD=build-vsim/libusbip_libusb.so VSIM_USBIP=127.0.0.1:13240 \
    usdr_dm_sensors -d bus=usb,timescale=1000 -t temp
```

| | |
|--|--|
| `VSIM_USBIP=host:port` | The daemon; default `127.0.0.1:3240` |
| `VSIM_USBIP_TIMESCALE=n` | Multiplies the timeout of every transfer; default 1 |

What it gives compared with `vhci-hcd`:

- no root, no kernel module, the board never appears on the machine;
- the program cannot open real USB hardware by mistake: the simulated board
  is the only device it sees, as bus 250, port 1, address 2
  (`usb@250/1/2`), so plain `bus=usb` is enough;
- it works in containers and on machines where modules cannot be loaded.

It only works for a program that links libusb dynamically, and only for that
one process.

How it maps the API:

| libusb | Preload library |
|--------|-----------------|
| `libusb_get_device_list()` | Connects, `OP_REQ_DEVLIST`, one `libusb_device` |
| `libusb_get_device_descriptor()`, `_get_device_speed()` | Built from the device record (IDs, class, speed), not read from the device: `bcdUSB` is always 0200h and the string indexes are 0. A program that needs the real descriptor asks for it with a control transfer |
| `libusb_get_bus_number()`, `_get_port_number()`, `_get_device_address()` | 250, 1, 2 |
| `libusb_open()`, `libusb_open_device_with_vid_pid()` | New connection, `OP_REQ_IMPORT` |
| `libusb_close()` | Closes the connection: the daemon ends the session |
| `libusb_submit_transfer()` | `CMD_SUBMIT`; control, bulk and interrupt |
| `libusb_cancel_transfer()` | `CMD_UNLINK` |
| `libusb_handle_events*()` | Reads `RET_SUBMIT` / `RET_UNLINK` from the socket, runs the callbacks, checks the transfer timeouts |
| `libusb_control_transfer()`, `_bulk_transfer()`, `_interrupt_transfer()` | Submit and handle events until done |
| `libusb_set_configuration()`, `libusb_clear_halt()` | The control request |
| `libusb_reset_device()` | Selects the configuration again: all the kernel does to a USB/IP device |
| `libusb_claim_interface()`, kernel driver functions | Succeed without doing anything |

A transfer that passes its timeout is unlinked and completes with
`LIBUSB_TRANSFER_TIMED_OUT`; a cancelled one with `CANCELLED`. Status of the
daemon: `-EPIPE` becomes `STALL`, `-EOVERFLOW` becomes `OVERFLOW`, `-EPROTO`
becomes `ERROR`. When the daemon goes away the pending transfers complete
with `NO_DEVICE`.

Not implemented: isochronous transfers, hotplug, more than one device, the
descriptor parsing helpers (`libusb_get_config_descriptor()` and friends),
`libusb_get_pollfds()`.

`test/usbip_probe.py` is a third client, in Python, without libusb or the
host library: device list, import, descriptors, register reads through the
register endpoints, unlink. `--speed full` expects a full speed device.

## 8. Statistics and fault injection

The session summary in the daemon log, and the end of the `--usb-dump` file,
list what crossed the ULPI pins.

- **Packets by PID and direction** are counted in `UlpiPhy`
  (`UlpiWireStats`): host -> device in `host_commit()`, device -> host when
  the link ends a transmit with `stp`. The PHY also checks every packet on
  its own: CRC5 of tokens, CRC16 of DATA packets, the PID check field, the
  length.
- **Transaction errors** are counted in `UsbHost` (`UsbHostStats`): DATA0 /
  DATA1 out of sequence, timeouts, babble, answers outside the response
  window, packets that do not belong to the transaction.

The host can be told to misbehave (`UsbInject`), each with a probability per
packet:

| Option | In `UsbHost::send()` |
|--------|----------------------|
| `--usb-token-loss P` | A token (SOF, SETUP, IN, OUT, PING) is committed as `lost`: wire time, nothing on the pins. The host goes on as if it was sent |
| `--usb-bad-crc P` | One bit of the CRC5 of a token or of the CRC16 of a DATA packet is flipped |
| `--usb-seed N` | Seed of the sequence |

A transaction with an injected fault has to end in a timeout. If the device
answers it, that is counted as a protocol error (`answered by the device`).
The figures to compare, and example output, are in the
[README](../README.md#fault-injection).

## 9. What is not modelled

- Low speed; isochronous transfers; split transactions and hubs.
- Suspend and resume, remote wakeup, a second bus reset during a session.
- Analog effects: jitter, drift, cable delay, bit errors other than the
  injected CRC faults.
- PHY: register reads, registers other than 04h and 0Ah, RxError,
  HostDisconnect, VBUS and ID changes, low power mode, carkit and serial
  modes.
- Host: no periodic schedule beyond the polling interval of interrupt
  endpoints, no bandwidth accounting, no NAK back-off for bulk endpoints.
- A Linux host tries a failed transfer again more often than the three
  strikes of this model before it reports an error.
