# Gateware simulation daemon

`vsim_usdr` and `vsim_xsdr` run the gateware of a board in Verilator and let
the unmodified host library ([usdr-lib](https://github.com/wavelet-lab/usdr-lib))
talk to it as if it were a PCIe device. The chips around the FPGA are mock
models, so the host library initializes the board, tunes PLLs and streams
samples without any hardware.

Use it to test host library changes against the gateware, to debug the
gateware with real driver traffic, and to measure PCIe behaviour from a TLP
trace with exact logical timestamps.

```
 host program (usdr_dm_create, ...)
        |
   usdr-lib, "verilator" transport ---------- client
        |                    |
   Unix socket          <socket>.mmap         4 GiB sparse file = host physical
   register access,     shared memory           memory; DMA buffers live in it
   MSI                       |
        |                    |
 +------+--------------------+--------------------------------------+
 | vsim_<board>                                              daemon |
 |                                                                  |
 |   PCIe bridge: TLPs on the 7-Series user interface, MSI          |
 |        |            +-- TLP trace file                           |
 |   Verilated application core of the board (rtl/vsim_<board>.v)   |
 |        |        |         |         |          |                 |
 |      I2C bus  SPI bus   UART     RFFE bus   sample ports         |
 |      devices  device    device   devices    LMS6002 / LMS7002    |
 |      bus/i2c  bus/spi   bus/uart bus/rffe   style; tone or IQ    |
 |                                             file in (looped),    |
 |                                             IQ file out          |
 +------------------------------------------------------------------+
```

One executable is built per board. What is simulated is the application core
(`app_usdr_pcie`, `app_xsdr`) with the parameters of the real top level; the
PCIe hard core, clocking, IO buffers and the LML PHY are replaced by models.

Both boards can also start in their USB mode: the daemon then models the ULPI
PHY and a USB host (high speed, or full speed only), and exports the board as a USB/IP device. See
[USB mode](#usb-mode).

| Daemon      | Board | Gateware top                  | RF chip model | Default devices |
|-------------|-------|-------------------------------|---------------|-----------------|
| `vsim_usdr` | uSDR  | `app_usdr_pcie` (`hw/usdr`)   | LMS6002D      | LP8758, Si5332, TPS63811, TMP114, SKY13638 on RFFE |
| `vsim_xsdr` | xSDR  | `app_xsdr` (`hw/xsdr`)        | LMS7002M      | LP8758, TMP114, DAC80501, GPS on UART |

## Build

Requirements: Verilator 5 (tested with 5.020), CMake 3.16 or newer, a C++17
compiler, and a clone of usdr-lib. The link protocol and socket helpers are
compiled from the usdr-lib sources, so both ends always agree.

### 1. Host library with the verilator transport

```sh
git clone https://github.com/wavelet-lab/usdr-lib
cd usdr-lib
# with the changes below
cmake -S src -B build -DENABLE_VERILATOR=ON
cmake --build build -j
```

The daemons need changes to usdr-lib that are not in its repository yet and
are not part of this one. They were made against usdr-lib `17d64e9`:

- The `verilator` transport (`src/lib/lowlevel/verilator_ll`) no longer
  compiles against the current device API. It is rewritten to follow the PCIe
  kernel driver (register byte order, event ring, DMA buffers), its socket
  helpers return whole messages, and `ENABLE_VERILATOR` builds without an
  in-tree copy of the daemon.
- For the USB mode, the USB transport (`usb_uram_libusb.c`) gets the
  `timescale` device parameter.

### 2. The daemons

```sh
cmake -S tools/verilator -B build-vsim -DUSDR_LIB_DIR=/path/to/usdr-lib
cmake --build build-vsim -j
```

| CMake option | Default | Meaning |
|--------------|---------|---------|
| `USDR_LIB_DIR` | none, required | The usdr-lib clone |
| `VSIM_BOARDS` | `usdr;xsdr` | Boards to build |
| `VSIM_TRACE` | `OFF` | Build in the waveform dump (`--wave`). The simulation gets slower even when no dump is written |
| `VSIM_NATIVE` | `ON` | Compile with `-march=native` |
| `VSIM_THREADS` | `1` | Threads evaluating the Verilated model. More than one made these designs slower (uSDR 55 s -> 62 s with 2, 144 s with 4): they are small and split over several clock domains |

The shared sources are compiled once (object library `vsim_common`); a board
adds its `boards/<board>.cpp` and its Verilated model. With `libusb.h`
installed the build also makes `libusbip_libusb.so`, see [USB mode](#usb-mode).

## Run

Start the daemon, then any program of the host library in the same
directory:

```sh
build-vsim/vsim_usdr --tlp-dump tlp.txt &
usdr_dm_create -D bus=verilator -r 4e6 -b 0 -c 8 -f rx.dat
```

The daemon creates `verilator.sock` and `verilator.sock.mmap` in its current
directory. Every connection gets a new board, so each client session starts
from power-on; the daemon keeps running for the next client (`--once` makes
it exit after the first).

Host side connection string:

| Parameter | Meaning |
|-----------|---------|
| `bus=verilator` | Use the socket `verilator.sock` in the current directory, or `$USDR_VERILATOR_SOCK` |
| `bus=verilator/<path>` | Use this socket |
| `timescale=<n>` | Multiply all driver timeouts by `n`, default 1000 |

Always give `bus=verilator`: without `bus=` the library tries USB and PCIe
first, so a real board attached to the machine is opened instead of the
simulation.

### Speed

The simulation runs at 90 to 350 thousand PCIe clock cycles per second
(the faster the sample clocks, the slower), 400 to 1400 times slower than the
hardware. On the development machine:

| Run | Simulated | Wall clock |
|-----|-----------|------------|
| uSDR, `usdr_dm_create`, 8 RX blocks of 4096 samples at 4 Msps | 66 ms | 41 s |
| uSDR, TX + RX, 24 blocks | 77 ms | 54 s |
| xSDR, 8 RX blocks | 39 ms | 53 s |
| xSDR, TX + RX, 24 blocks | 59 ms | 52 s |

`usdr_dm_create` skips the first 16 blocks unless `-b 0` is given (TX
precharge), so short RX runs need `-b 0`.

### Options

```
Link
  -s, --socket PATH       socket to listen on (default verilator.sock);
                          host memory is the file PATH.mmap
      --once              exit when the first client disconnects
      --no-iommu          do not check device access to host memory
PCIe
  -t, --tlp-dump FILE     write the header of every TLP with its logical time
      --max-payload N     Max_Payload_Size in bytes (default 256)
      --max-read-req N    Max_Read_Request_Size in bytes (default 512)
      --cpl-delay N       clock cycles before the host answers a MemRd (default 8)
      --tx-stall N        back-pressure on TLPs from the device, 0..999 permille
      --host-gap N        clock cycles between two register accesses of the host
                          (default 30, 240 ns: the pace of real MMIO)
      --irq-latency N     clock cycles from an MSI to the reaction of the host
                          (default 250, 2 us)
USB (boards with a USB port)
      --usb[=PORT]        start the board in USB mode and export it as a USB/IP
                          device on 127.0.0.1:PORT (default 3240)
      --usb-full-speed    the host port has no USB 2.0 capability: it does not
                          answer the high speed chirp of the device, which then
                          runs in full speed (12 Mb/s, as on a USB 1.1 port)
      --usb-token-loss P  lose a token of the host (SOF, SETUP, IN, OUT, PING) with
                          probability P, 0..1 (default 0: none is lost)
      --usb-bad-crc P     send a token with a broken CRC5 / a DATA packet with a
                          broken CRC16 with probability P, 0..1 (default 0)
      --usb-seed N        seed of the random sequence of the two (default 1)
      --usb-dump FILE     write every USB transaction with its bus time to FILE
      --usb-addr N        USB address the device gets (default 1)

Samples
      --rx SPEC           RX sample source of all channels (default tone)
      --rx-b SPEC         RX sample source of channel B, if it differs
      --tx-dump FILE      write the TX samples of channel A to FILE (ci16)
      --rx-clk HZ         fixed clock of the RX sample port
      --tx-clk HZ         fixed clock of the TX sample port
Devices
      --i2c BUS:ADDR=MODEL[,OPT...]   put a device model on an I2C bus
      --spi BUS=MODEL[,OPT...]        replace the device of an SPI bus
      --uart BUS=MODEL[,OPT...]       connect a device to a UART
      --rffe BUS:USID=MODEL[,OPT...]  put a device model on an RFFE bus
      --list-devices      list the device models and exit
Debug
      --wave FILE         dump all signals of the gateware to FILE (FST)
      --wave-from MS      start the dump at this simulation time
      --wave-len MS       stop the dump after this much simulation time
  -v, --verbose           more log output (-vv: every bus transaction)
  -q, --quiet             errors and warnings only
```

`--help` also lists the buses of the board with their default devices.

## Sample data

RX sample sources (`--rx`, `--rx-b`):

| Specification | Signal |
|---------------|--------|
| `tone[:freq=F,ampl=A,phase=P]` | Complex tone. `freq` in cycles per sample at the converter rate (default 1/32), `ampl` 0..1 (default 0.5), `phase` in turns |
| `file:PATH` or `file:path=PATH,fmt=FMT` | Interleaved I/Q file, played in a loop. `fmt`: `ci16` (default), `ci8`, `cf32` |
| `ramp[:step=N]` | I counts up, Q counts down: to check sample continuity |
| `zero` | Silence |

Samples are 16-bit full scale and are cut to the 12 bits of the converters.
The rate of the source is the converter rate, before the decimation in the
gateware: with the default tone at 1/32 and decimation 8 the host receives a
tone at 0.25 cycles per sample.

`--tx-dump` records what the gateware sends to the DAC of channel A, at the
converter rate, as `ci16`.

The sample ports are separate classes for the two interface styles:

| Class | File | Interface |
|-------|------|-----------|
| `Lms6RxPort`, `Lms6TxPort` | `stream/lms6_port.h` | LMS6002D: one 12-bit bus per direction, I and Q on alternate clocks, marked by IQSEL |
| `Lms7RxPort`, `Lms7TxPort`, `Lms7Phy` | `stream/lms7_port.h` | LMS7002M behind the LML PHY: `{BQ, BI, AQ, AI}` per clock with a valid strobe, plus the two PHY configuration ports |

### Sample clocks

The clocks of the sample ports follow what the host programs, so they are
right for every sample rate:

- uSDR: the Si5332 model works out its output frequencies from the PLL and
  divider registers; OUT1 is the RX clock, OUT2 the TX clock (both twice the
  converter rate).
- xSDR: the LMS7002M model works out the RX and TX sample rates from the
  clock generator and TSP registers. The TX clock runs while the host keeps
  the MMCM of the TX PHY out of reset.

A clock stops when its source is off, as on the board. `--rx-clk` / `--tx-clk`
replace a clock with a fixed frequency.

## TLP trace

`--tlp-dump FILE` writes one line per TLP on the PCIe user interface, and one
per MSI:

```
#      cycle         time_ps dir type   beats  hdr                                  fields
         152         1212000 H>D MWr32      2  40000001 0000000f 00000020           addr=00000020 len=1 req=0000 tag=00 be=f/0
     7202742     57621932000 D>H MWr32     34  40000040 010000ff 10000e00           addr=10000e00 len=64 req=0100 tag=00 be=f/f
     7369120     58952956000 D>H MRd32      2  00000080 010000ff 18000000           addr=18000000 len=128 req=0100 tag=00 be=f/f
     4705921     37647364000 --- MSI    vector=0
```

| Column | Meaning |
|--------|---------|
| `cycle` | PCIe user clock cycle (125 MHz) of the last beat of the TLP |
| `time_ps` | Simulation time of that clock edge |
| `dir` | `H>D` host to device, `D>H` device to host |
| `beats` | Clock cycles from the first to the last beat, including stalls |
| `hdr` | Header DWs as in the PCIe specification |
| `fields` | Decoded address, length in DW, requester, tag, byte enables; completion status and byte count |

The time is logical: it does not depend on the load or speed of the machine.
The pace of the host is set by `--host-gap` and `--irq-latency`, so a trace is
repeatable within a few cycles and intervals in it are what the hardware
would show (RX packet spacing, MemRd to completion, event to MSI).

## USB mode

How the models work inside (ULPI transactions, host scheduler, USB/IP
messages, the preload library) is described in [usb/usb.md](usb/usb.md).

`vsim_usdr --usb` / `vsim_xsdr --usb` start the board the way it powers up on
a USB cable: no PCIe link, the application behind the ULPI PHY. The daemon is then the PHY,
the cable and the host controller:

```
 host program
      |
  usdr-lib, "usb" transport (libusb)
      |
  Linux USB core -- vhci-hcd            or   libusbip_libusb.so (no kernel)
      |  USB/IP over TCP, one URB per message
 +----+---------------------------------------------------------------+
 | vsim_usdr --usb                                                    |
 |   USB/IP server          server/usbip_server.cpp                   |
 |   USB host               usb/usb_host.cpp                          |
 |     bus reset + chirp, SOF every 125 us, URB -> token / data /     |
 |     handshake, toggles, NAK retry, PING, round robin scheduling    |
 |   ULPI PHY + HS wire     usb/ulpi_phy.cpp                          |
 |     bit stuffing and wire time, RXCMD / TXCMD, register writes     |
 |   Verilated application core, ULPI pins                            |
 +--------------------------------------------------------------------+
```

At start the daemon resets the bus, runs the high speed handshake, gives the
device an address and reads its descriptors (about 2 ms of bus time, 2 s).
It then waits for a USB/IP client with the simulation paused. Every attach
gets a freshly built board.

### With the kernel: vhci-hcd

```sh
vsim_usdr --usb &                               # listens on 127.0.0.1:3240
sudo modprobe vhci-hcd
sudo usbip attach -r 127.0.0.1 -b 1-1           # --tcp-port N with --usb=N
lsusb -d 3727:1001                              # the simulated board (xSDR: 3727:1011)
usdr_dm_sensors -d bus=usb@<bus>/<port>/<addr>,timescale=1000 -t temp
sudo usbip detach -p 0                          # port from `usbip port`
```

The board is now a USB device of the machine and the host library reaches it
through libusb like hardware. Things to know:

- **Root** is needed for `modprobe` and `usbip attach` only; the daemon and
  the host program run as a normal user (given the usual udev rule for the
  device).
- **Select the device.** A real board on the same machine has the same
  VID:PID. Take bus, port and address from `lsusb -t` / `lsusb` and pass
  `bus=usb@<bus>/<port>/<addr>`.
- **`timescale=1000`** stretches the waits of the library that run in
  wall-clock time: 1 s for an I2C or SPI operation, and the time a program
  allows for a stream buffer (2.25 s in `usdr_dm_create`). The simulation is
  about 1000 (uSDR) to 2000 (xSDR) times slower than the device.
- vhci-hcd answers port resets and `SET_ADDRESS` itself; they never reach the
  device. `libusb_reset_device()` therefore does not reset the gateware as it
  does on hardware. The daemon does the one bus reset at start.
- The kernel's own timeouts (5 s per control transfer during enumeration) are
  met with a wide margin: a control transfer takes tens of microseconds of
  bus time.

### Without the kernel: libusbip_libusb.so

`host/usbip_libusb` is the part of the libusb API an asynchronous driver
uses, implemented as a USB/IP client. Preloaded into a host program it takes
the place of vhci-hcd:

```sh
vsim_usdr --usb=13240 &
LD_PRELOAD=build-vsim/libusbip_libusb.so VSIM_USBIP=127.0.0.1:13240 \
    usdr_dm_sensors -d bus=usb,timescale=1000 -t temp
```

No root, no kernel module, the board never appears on the machine, and the
program cannot open real USB hardware by mistake: the simulated board is the
only device it sees (as `usb@250/1/2`). `VSIM_USBIP_TIMESCALE=<n>` multiplies
the timeouts of the transfers themselves; the default of 1 is what the kernel
path does too.

### Full speed port: --usb-full-speed

With `--usb-full-speed` the port the board is plugged into does not advertise
USB 2.0 capability, like a USB 1.1 host or hub. The device still sends its
chirp K in the bus reset; the host keeps SE0 and never answers with the K-J
chirps, so the device gives up after T_WTFS and returns to full speed:

```
[      38.623 us] DBG  USB    device chirp K 4 us after the reset
[    1130.780 us] DBG  USB    device chirp K was 1092 us
[    2223.086 us] DBG  ULPI   reg[04] <= 45
[    3730.676 us] INFO USB    device in full speed (the port does not answer the high speed chirp)
```

From there the host and the wire run at 12 Mb/s: a start of frame every
millisecond, SYNC of 8 bits and an EOP of SE0-SE0-J, no PING, interrupt
endpoints polled at `bInterval` frames, and the full speed timing (the device
has to answer 2 to 6.5 bit times after the EOP; the host waits 18). The PHY
model reports the line state of the packets in RXCMDs, as a ULPI PHY does in
full speed, and paces `nxt` at one byte per 40 clock cycles. USB/IP exports
the device with speed "full", so the client sees a 12 Mb/s device. A packet
size above 64 bytes on a bulk or interrupt endpoint is cut to 64, as the
Linux USB core does. The same path is taken, without the option, by a device
that never chirps.

The control path is much slower than in high speed: every I2C or SPI
operation of the host library waits for an interrupt packet, and the
interrupt endpoint is polled once per 1 ms frame, not per 125 us microframe.

### Self test

`test/usbip_probe.py --port N` is a USB/IP client in Python: device list,
attach, descriptors and strings, `SET_CONFIGURATION`, register reads through
the register endpoints, unlink. It needs neither root nor the host library.
`--speed full` expects the device in full speed (daemon with
`--usb-full-speed`).

`--rffe` (uSDR) adds the RFFE master: it selects the RFFE function of the
user GPIO pins and runs every kind of command sequence against the SKY13638
model through the command register (62), then reads from a USID and from
buses nobody is on (`baad`). `--rffe-bus N` / `--rffe-usid N` say where the
model is, if not at its default place.

### USB trace

`--usb-dump FILE` writes every transaction with the bus time, the microframe
(in full speed: the frame)
and the first payload bytes; NAKs are counted and reported with the next
answer of the endpoint. Completed control transfers get a line of their own.
The board built for a later attachment continues the same file.

```
# time_us  uframe  what
      33.850       0  bus reset
    1960.583       0  high speed
    1961.783       1  SETUP ep 0 ctl -> ACK        8 bytes : 80 06 00 01 00 00 40 00
    1963.200       1  IN    ep 0 ctl -> DATA      18 bytes : 12 01 10 02 00 00 00 40 ...
    1964.050       1  OUT   ep 0 ctl -> ACK        0 bytes
    1964.050       1  control 80 06 0100 0000 64 -> ok, 18 bytes
  119729.500     943  IN    ep 3 in  -> DATA     512 bytes : 80 23 40 35 c0 ca 80 23 ... (after 666 NAK)
```

The session summary in the daemon log counts transactions, NAKs, timeouts and
protocol violations: of the device on the bus (response later than 192 bit
times, bad CRC or PID, wrong packet size) and of the link on the ULPI pins
(driving against `dir`, malformed TXCMD or register writes).

### USB statistics

The summary ends with the packets that crossed the ULPI pins, by PID and
direction, and with the error counters. The same lines close the `--usb-dump`
file. They cover the life of the board, the enumeration by the daemon
included.

```
packets on ULPI       SOF    SETUP       IN      OUT     PING    DATA0    DATA1      ACK      NAK    STALL     NYET    other
host -> device         93        7      214      118        0       64       61       53        0        0        0        0
device -> host          0        0        0        0        0       24       29      125      161        0        0        0
broken packets host -> device: 0 CRC5, 0 CRC16, 0 PID check, 0 length
broken packets device -> host: 0 CRC5, 0 CRC16, 0 PID check, 0 length, 0 aborted by the link
transaction errors: 0 DATA0/DATA1 out of sequence, 0 timeouts, 0 babble, 0 response time, 0 unexpected packets
payload: 1032 bytes host -> device, 454 bytes device -> host
```

- **Packets** are counted in the PHY model (`UlpiWireStats`): host -> device
  when the host puts a packet on the wire, device -> host when the link ends
  a transmit with `stp`. `other` is every PID without a column (DATA2, MDATA,
  SPLIT, ERR / PRE, reserved).
- **Broken packets** are checked there too, in both directions: CRC5 of
  tokens and SOF, CRC16 of DATA packets, the PID check field, the length (a
  token is 3 bytes, a handshake 1, DATA at least 3). `aborted by the link` is
  a transmit ended with `stp` + FFh. The host only sends broken packets when
  told to (`--usb-bad-crc`); otherwise its line stays at 0.
- **Transaction errors** come from the host (`UsbHostStats`): a DATA0 / DATA1
  that is not the one due on the endpoint (the host acknowledged every packet
  it took, so this is not a legal repeat), no answer within the timeout, a
  DATA packet above the packet size of the endpoint, an answer outside the
  response window, and packets that do not belong to the transaction (DATA
  where a handshake was due, ACK to an IN token, a packet with no request
  pending, NYET in full speed).

### Fault injection

Two options make the host a bad one, each with a probability per packet. By
default nothing is injected and the random sequence is not even drawn from.

| Option | What happens on the bus |
|--------|-------------------------|
| `--usb-token-loss P` | A token (SOF, SETUP, IN, OUT, PING) takes its time on the wire but never reaches the device. The host does not know: after a lost OUT or SETUP it still sends the DATA packet. |
| `--usb-bad-crc P` | A token goes out with one bit of its CRC5 flipped, or a DATA packet with one bit of its CRC16 flipped. |
| `--usb-seed N` | Seed of the sequence: the same seed repeats the same faults at the same packets. |

A device has to ignore all of this: no handshake, no data taken, no toggle
advanced. The host then sees a timeout and runs the transaction again (in
high speed a failed bulk OUT is followed by PING); three failures in a row,
with no valid answer of the device (a NAK counts as one) between them, end
the transfer with `-EPROTO`, as a host controller does. That includes the
enumeration the daemon does at start: with large probabilities it can fail.

Keep the probabilities small for long runs. Three faults in a row are rare
per transaction but a run has many transactions: the uSDR initialization
alone keeps the register endpoint busy with several thousand PING / OUT
transactions, and at 2 % + 2 % one of its transfers is likely to fail (the
host library then stops). 0.5 % each goes through. A Linux host is more
patient than this model: its drivers start a failed transfer again a number
of times before they report `-EPROTO`.

The faults show up in the trace and in the statistics:

```
    2195.700       2  inject: SETUP to ep 0 sent with a broken CRC5
    2198.133       2  SETUP ep 0 ctl -> timeout    8 bytes : 80 06 01 03 09 04 ff 00
    2198.950       2  SETUP ep 0 ctl -> ACK        8 bytes : 80 06 01 03 09 04 ff 00
```

```
broken packets host -> device: 12 CRC5, 5 CRC16, 0 PID check, 0 length
transaction errors: 0 DATA0/DATA1 out of sequence, 30 timeouts, 0 babble, 0 response time, 0 unexpected packets
injected: 15 tokens lost (2 SOF), 12 tokens with a broken CRC5 (0 SOF), 5 DATA with a broken CRC16
injected: 30 transactions hit, 0 of them answered by the device (0 expected)
```

What to look at: `broken packets host -> device` equals the injected CRC
faults (the PHY model checks every packet on its own); the timeouts equal the
transactions hit (a lost or broken SOF hits none); and `answered by the
device` stays 0. An answer to a transaction with a lost or broken packet is a
protocol error of the device and is counted under `unexpected packets` too.

### What ran

| Test (through `libusbip_libusb.so`, `timescale=1000`) | Board | Bus time | Wall time |
|--------------------------------------------------------|-------|----------|-----------|
| `usdr_dm_sensors -t temp`: full device initialization, TMP114 read (36.6 C) | uSDR | 31 ms | 28 s |
| `usdr_dm_create -r 4e6 -b 0 -c 8`: 8 RX blocks on the bulk stream endpoint | uSDR | 127 ms | 150 s |
| `usdr_dm_sensors -t temp` | xSDR | 10 ms | 7 s |
| `usdr_dm_create -r 4e6 -b 0 -c 4`: 4 RX blocks, 2 channels | xSDR | 65 ms | 141 s |
| `usdr_dm_sensors -t temp`, `--usb-full-speed` ("12 Mbps link") | uSDR | 63 ms | 57 s |
| `test/usbip_probe.py --speed full`, `--usb-full-speed` | uSDR, xSDR | 0.7 ms | 1 s |
| `test/usbip_probe.py --rffe`: 20 RFFE command sequences on the 4 buses | uSDR | 1.9 ms | 1 s |

All end with 0 protocol errors. At 4 Msps the library runs the ADC at 32 Msps
and decimates by 8, so a test tone has to be in band at the port:
`--rx tone:freq=0.03125` comes out at +0.25 cycles per sample. The vhci-hcd
path was not run here (no root on the development machine). Streaming in
full speed was not run to its end either: the device initialization alone
takes more than 0.7 s of bus time there (10 minutes).

### Adding USB to a board

Bind the ULPI pins of the simulation top to a `UlpiPhy`, give it to a
`UsbHost`, attach both to a 60 MHz clock (PHY first) and keep them in
`ulpi_` / `usb_` of the board; `boards/usdr.cpp` and `boards/xsdr.cpp` are
the examples. In USB mode the PCIe bridge is left unattached. The host
learns endpoint types and packet sizes from the descriptors it carries.

## Host memory

The 32-bit physical address space of the host is the sparse file
`<socket>.mmap`. Both sides map it, and it can be read with any tool while
the simulation runs (`hexdump -s 0x10000000 -n 256 verilator.sock.mmap`).

| Address | Content |
|---------|---------|
| `0x10000000 + n * 0x08000000` | DMA buffers of stream `n` (RX streams first, then TX) |
| `0xfee00000` | Event ring (notification bucket 0), 256 records of 16 bytes |

The daemon checks bus mastering like an IOMMU: the client grants the device
read or write access to a range before it writes the address to a register.
Any other device access is reported as a protocol error and dropped;
`--no-iommu` turns the check off.

## Mock devices

Device models live in the directory of their bus and register themselves
under a model name. A new model is one source file dropped into `bus/<kind>/`;
CMake picks it up, and it can be placed on a bus from the command line:

```sh
vsim_usdr --i2c 0:0x48=tmp108,temp=71.5      # add a sensor
vsim_usdr --i2c 0:0x4e=none                   # remove one: the address does not answer
vsim_usdr --spi 0=lms6002d,nolock             # a transceiver whose PLLs never lock
vsim_xsdr --uart 0=console                    # print what the gateware sends
vsim_usdr --rffe 1:0x5=sky13638               # a second antenna switch, on RFFE bus 1 with USID 5
vsim_usdr --rffe 0:0xa=none                   # no antenna switch
```

| Bus | Model | Device |
|-----|-------|--------|
| I2C | `lp8758` | LP8758 buck converter; `otp=<rev>`, `nopg` (power good never comes) |
| I2C | `si5332` | Si5332 clock generator, drives the sample clocks; `fin=<Hz>` |
| I2C | `tps6381x` | TPS63810/TPS63811 buck-boost; `id=<devid>` |
| I2C | `tmp114`, `tmp108` | Temperature sensors; `temp=<deg C>` |
| I2C | `dac80501`, `mcp4725` | TCXO tuning DACs |
| I2C | `regs` | Generic register file; `abytes=`, `dbytes=`, `lsb`, `r<reg>=<value>` |
| I2C | `eeprom` | AT24 style memory; `abytes=`, `size=`, `fill=` |
| SPI | `lms6002d` | LMS6002D: version, PLL VTUNE comparators, DC calibration; `caplo=`, `caphi=`, `nolock` |
| SPI | `lms7002m` | LMS7002M: channel banking, version, VCO comparators, sample rates; `fref=`, `cswlo=`, `cswhi=`, `nolock` |
| SPI | `regs` | Generic register file; `abits=`, `dbits=`, `rdflag`, `r<reg>=<value>` |
| UART | `nmea` | GPS receiver sending `$GPRMC` / `$GPGGA`; `period=<ms>` |
| UART | `echo`, `console` | Loop back; print to the log |
| RFFE | `sky13638` | SKY13638-700LF SP10T antenna switch: register map, programmable USID, resets, error summary; logs the selected path; `usid=<n>`, `prod=<id>` |

The RF chip models are register files with the read-only fields the host
library relies on. They do not model the RF path: what the host receives is
the sample source, whatever gains, frequencies and filters are set.

### Writing an I2C device

Most chips are a register file behind a register pointer. Derive from
`I2cRegDevice` (address bytes, bytes per register) and override the access
functions where the chip does more than store a value:

```cpp
// bus/i2c/mychip.cpp
#include "i2c_bus.h"

namespace {

class MyChip : public vsim::I2cRegDevice {
public:
    explicit MyChip(const vsim::Params& p)
        : I2cRegDevice(1, 2)                        // 8-bit pointer, 16-bit registers, MSB first
    {
        set_default(0x0f, (uint32_t)p.num("id", 0x1234));
    }

    uint32_t reg_read(uint32_t reg) override
    {
        if (reg == 0x00)                            // status: always ready
            return 0x0001;
        return I2cRegDevice::reg_read(reg);
    }

    void reg_write(uint32_t reg, uint32_t value) override
    {
        if (reg != 0x0f)                            // the ID is read-only
            I2cRegDevice::reg_write(reg, value);
    }
};

VSIM_REGISTER_I2C_DEVICE("mychip", MyChip, "example chip (id=<value>)")

}
```

A chip with another protocol derives from `I2cDevice` and handles the bytes:
`start(read)`, `write(byte)`, `read()`, `stop()` (see `bus/i2c/mcp4725.cpp`).
The constructor takes the options given after the model name.

### Writing an SPI device

`SpiRegDevice(addr_bits, data_bits)` covers frames of the form
`{W/R, address, data}`; override `reg_read()` / `reg_write()` as above
(`bus/spi/lms6002d.cpp`). Other protocols derive from `SpiDevice` and handle
bits: `begin()`, `bit_in(n, mosi)`, `bit_out(n)`, `end(nbits)`. The bus is SPI
mode 0. Register with `VSIM_REGISTER_SPI_DEVICE`.

### Writing a UART device

Derive from `UartDevice`: `received(byte)` gets what the gateware sends,
`send()` queues bytes for it, `poll(time_us)` is called every bit time for
devices that talk on their own (`bus/uart/generic.cpp`). Register with
`VSIM_REGISTER_UART_DEVICE`.

### Writing an RFFE device

An RFFE slave is a file of 8-bit registers. Derive from `RffeDevice` and
override `reg_read()` / `reg_write()` as above; `reg0_write()` gets the 7
bits of a Register 0 Write (default: register 0 with bit 7 cleared) and
`error()` what the bus found wrong in a sequence for the device (frame
parity, a sequence cut short, a read with the broadcast id), for chips with
an error register (`bus/rffe/sky13638.cpp`). Register with
`VSIM_REGISTER_RFFE_DEVICE`.

The bus decodes Register 0 Write, Register Write / Read and Extended
Register Write / Read and checks the parity of every frame. A device
answers to the USID of its place on the bus (`--rffe BUS:USID=`) until it
changes it with `set_usid()`; writes to USID 0 (broadcast) and to its group
id (`set_gsid()`) reach it too. Nobody drives SDATA for a USID without a
device: the master reads the pull-down, a parity error.

A master with several SDATA lines on one SCLK gets one `RffeBus` per line.
On the uSDR the RFFE pins are alternative functions of the user GPIO
(SCLK 11, SDATA0 12, SDATA1 1, SDATA2 10): the bus models leave the pins
alone until the host has selected function 0 on GPIO 10, 11 and 12
(`rffe_mode_active`), and give them back as they were.

### Devices that make clocks

A model that also derives from `vsim::ClockSource` (`core/clock_source.h`)
reports output frequencies and calls `outputs_changed()`; the board connects
its sample clocks to it (`bus/i2c/si5332.cpp`, `bus/spi/lms7002m.cpp`).

## Adding a board

1. `rtl/vsim_<board>.v`: a top that instantiates the application core with
   the parameters of the real top level and exposes the PCIe user interface
   under the port names of the existing tops.
2. `boards/<board>.cpp`: a class derived from `Board` that creates the
   Verilated model, the clocks, the PCIe bridge (`bind_pcie7()`), the bus
   engines with the default devices and the sample ports, and defines
   `vsim::create_board()`.
3. Add the board to `VSIM_BOARDS`.

Only the 7-Series PCIe interface (64-bit TLP streams) has a bridge model. A
board with the UltraScale+ core (sSDR rev3) needs a bridge for the CQ/CC/RQ/RC
interface first.

## How the models are timed

Every model is bound to one clock. Before a rising edge it samples the
outputs of the design, after the edge it drives the inputs (`core/sim.h`), so
a model behaves as synchronous logic in that clock domain. Clocks are
independent, with picosecond resolution.

The host is a real program: it answers within microseconds of wall-clock
time, which is a few clock cycles of simulation time. Two delays keep it at a
realistic pace:

- `--host-gap`: register accesses are at least 240 ns apart. Without it a
  burst of writes arrives every 2 clock cycles and overflows clock domain
  crossings that are sized for real MMIO, such as the FIR program FIFO.
- `--irq-latency`: the host learns about an MSI 2 µs after the gateware
  raised it.

## Debugging the gateware

Build with `-DVSIM_TRACE=ON` and dump a window of the run:

```sh
vsim_usdr --wave run.fst --wave-from 56 --wave-len 6
gtkwave run.fst
```

The whole hierarchy is dumped. A run of `usdr_dm_create` takes tens of
milliseconds of simulation time, so choose the window from the times in the
daemon log or in the TLP trace.

## Files

| Path | Content |
|------|---------|
| `core/` | Simulation kernel (clocks, model scheduling), device registry, logging |
| `pcie/` | PCIe user interface bridge, TLP helpers, TLP trace, host memory |
| `bus/i2c/`, `bus/spi/`, `bus/uart/`, `bus/rffe/` | Bus engines (`*_bus.h`) and device models |
| `stream/` | Sample sources and sinks, LMS6002 / LMS7002 style sample ports |
| `boards/` | One file per board |
| `usb/` | ULPI PHY with the high / full speed wire and packet statistics, USB host; `usb.md`: how they work |
| `server/` | Socket protocol and USB/IP server, session handling, command line |
| `rtl/` | Simulation tops and behavioural models of the Vivado IP cores |
| `host/` | `usbip_libusb/`: libusb on top of USB/IP |
| `test/` | USB/IP self test, with the RFFE check |

## Limitations

- PCIe: 7-Series interface only. USB: high and full speed. One client
  at a time.
- USB: no suspend / resume, no low speed, no error injection on the
  wire, no isochronous transfers. PHY latencies are those of a USB3320 class
  PHY (`UlpiConfig`). A bus reset happens once, before a client attaches.
- The PCIe model is on the transaction level: no link training, flow control
  credits, configuration space or legacy interrupts. One MSI vector.
- `xfft_0` is a placeholder that passes the samples through: the FFT stream
  format of the RX front end has the right framing but no spectrum.
- `cordic_1` is the pure Verilog model of `sym/lib` (within 1 LSB of the IP).
- The LML PHY of the xSDR is replaced by `Lms7Phy`: link calibration always
  finds an error free link, MMCM registers read back what was written.
- The QSPI flash has no model (it reads as all ones).
- RFFE: Extended Register Write Long / Read Long are not decoded. The
  SKY13638 model has no triggers: MODE_CTRL takes a write at once.
- Fractional output dividers of the Si5332 and SISO / TRXIQ modes of the
  LMS7002M are not decoded for the sample clocks.
