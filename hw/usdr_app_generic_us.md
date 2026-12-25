# usdr_app_generic_us — structure and data paths

`usdr_app_generic_us.v` is the application core between the host link (PCIe or
USB2) and the radio front end. This document follows every path through the
module: register access, RX front end, RX DMA, TX DMA, TX front end, timer
start, events and interrupts, USB, and the low-speed peripherals.

![usdr_app_generic_us block diagram](usdr_app_generic_us.svg)

Related documents: [RX DMA](../lib/dma/dma_rxrq_us.md),
[TX DMA chain](../lib/dma/dma_tx_wrapper.md).

Arrow legend for all diagrams: `==>` sample data, `-->` commands, status and
register data, `[cc]` an `axis_opt_cc_fifo` (a clock crossing FIFO, plain wires
when both clocks are the same).

## 1. Map of all paths

Each row is one path, from the host on the left to the pins on the right.

```
 host link         bridge / data mover              buffer            engine / front end       pins
 ---------         -------------------              ------            ------------------       ----
 Registers
 PCIe CQ/CC  <-->  axis_pcie_to_al_us --+
                                        +--> AL bus --> CSR block --> DMA, FE, time_sync,
 USB EP1     <-->  usbeps_al_bridge ----+               (64 regs)     events, peripherals  --> I2C, SPI, ..

 RX samples
 PCIe RQ     <==   al_ram_to_pcie_memwr <==+
                                           +==  RX BRAM 64 KiB  <==  fe_simple_rx          <== ADC
 USB EP3 IN  <==   al_ram_to_rx_usbeps  <==+    (commands: dma_rxrq_us)

 TX samples
 PCIe RQ/RC  <=>   pcie_rq_rc_al_mem  ==+       (commands: dma_tx_wrapper)
                                        +==>    TX BRAM 128 KiB ==>  fe_simple_tx          ==> DAC
 USB EP3 OUT ==>   usbeps_tx_deframer ==+

 Events
 PCIe RQ+MSI <--   pcie_notification_gen_us <--+
                                               +--  event_fifo_gen  <-- event_router <-- 10 sources
 USB EP2 IN  <--   (event words, unchanged) <--+       (bus 1)              |
 PCIe MSI    <--   pci_msi_intrrupt <-------------------------------------- + (bus 0, no data)
```

All three PCIe request sources (RX MemWr, event MemWr, TX MemRd) share the
single RQ interface through `axis_mux` (section 12).

## 2. Clock domains

| Clock     | Logic |
|-----------|-------|
| `hclk`    | PCIe AXIS (CQ, CC, RQ, RC), RQ mux, PCIe data movers, host-side BRAM ports (RX port A, TX port A), MSI |
| `pclk`    | AL/CSR bus, `dma_rxrq_us`, `dma_tx_wrapper`, events, `usb2_core`, `al_ram_to_rx_usbeps`, `time_sync`, peripherals |
| `adc_clk` | `fe_simple_rx`, RX BRAM port B. `hclk`, or `adc_clk_ext` when `USE_EXT_ADC_CLK` |
| `dac_clk` | `fe_simple_tx`, TX BRAM port B. `hclk`, or `dac_clk_ext` when `USE_EXT_DAC_CLK` |
| `phy_clk` | ULPI side of `usb2_core` |

`hclk` and `pclk` must be the same clock. Only CQ, CC, the event RQ stream and
the MSI number have a `[cc]` FIFO between them. These `hclk`/`pclk` connections
are plain wires:

- transfer commands (`tcq`) from `dma_rxrq_us` and `dma_tx_wrapper` to the PCIe
  data movers;
- `al_ram_to_rx_usbeps` and `usb2_core` access to the host-side BRAM ports;
- `us_rq_busy` to `pcie_notification_gen_us`.

Both instantiations (`usdr/app_usdr_pcie.v`, `xsdr/app_xsdr.v`) connect the two
clocks to one net. The FE clocks may differ from it: the FE modules and the TX
descriptor FIFO do their own crossing when `USE_EXT_ADC_CLK` /
`USE_EXT_DAC_CLK` is set.

## 3. Transport selection: PCIe or USB2

Only one host link is used at a time.
`tran_usb_active = USB2_PRESENT && usb_bus_active` (`usb_bus_active` is an
input from the board top) switches these muxes:

| What | PCIe (`0`) | USB (`1`) |
|------|-----------|-----------|
| AL read master (`cul`) | `pul` from `axis_pcie_to_al_us` | `uul` from `usb2_core` |
| RX transfer commands and RX BRAM port A | `al_ram_to_pcie_memwr` | `al_ram_to_rx_usbeps` |
| TX BRAM port A writes | `pcie_rq_rc_al_mem` | `usb2_core` (`usbeps_tx_deframer`) |
| TX burst descriptors | `dma_tx_wrapper` | `usb2_core` (`usbeps_tx_deframer`) |
| Event words (`evd_f`) | `pcie_notification_gen_us` | `usb2_core` EP2 IN |
| RX buffer notification | interrupt source 0 | status trailer in the data stream |
| Max RX packet (`cfg_mlowmrk`, `cfg_max_payload_sz`) | PCIe max payload size | 512 B |
| TX DMA status registers | PCIe counters | `usbeps_tx_deframer` status |
| UART baud divider | normal | alternative (`cfg_alt_mode`) |

AL writes are not switched: `alwr_mux` merges `pul` and `uul` writes.

## 4. Register (CSR) path

```
        hclk        :                        pclk
                    :
 m_axis_cq --[cc]-----> axis_pcie_to_al_us ----- pul ----+
                    :        |                           |
 s_axis_cc <-[cc]--- [pkt fifo] <-- completions          +--> cul --> alrdwr_demux_addr
                    :                                    |              |
 USB EP1 OUT --> csr_fifo --> usbeps_al_bridge -- uul ---+              +-- 0x000..0x7FF  csr_ul
 USB EP1 IN  <-- read data <-------'                                    +-- 0x800..0xFFF  mem_al


 csr_ul write --> alwr_demux_axis ----------------------> axis_wr_<name>   one stream per register
 csr_ul read  --> alrd_mux --> alrd_mux_axis "readback" <-- axis_rd_<name>  one stream per register
 egrb read    -->   (2:1)      (egrb = event_fifo_gen, section 10)

 mem_al -----------+
                   +--> alrdwr_to_bram --> 128-byte RAM   (flash page buffer)
 al_spi_memory ----+
   _wrapper (flash writes have priority)
```

- The AL bus has a 12-bit byte address and 32-bit data. Bit 11 selects the
  flash buffer, otherwise the CSR block (64 registers, word address bits
  `[5:0]`).
- Each CSR is an AXI-Stream port. A write gives one `valid` beat to the owner
  and waits for its `ready`. A read takes one beat of `data` from the owner.
  So a register access can have a side effect in the owner (for example
  reading the I2C or SPI data register), and a slow owner stalls the bus.
- PCIe: `axis_pcie_to_al_us` turns CQ memory read/write TLPs into AL accesses
  and builds the completions. `axis_fifo_pkt` holds a completion until it is
  whole (`COLLAPSE_CC_REPLY`), so the CC stream has no gaps inside a packet.
- USB: the first DW of an EP1 OUT packet is the request: `[31]` 1 = read,
  `[20:16]` length in DW minus 1, `[9:0]` word address. For a write the data
  DWs follow. Read data returns on EP1 IN. The address increments per DW.

### CSR map

| # | Write | Read | Owner |
|---|-------|------|-------|
| 0 | `REG_WR_CTRL`: `[31]`=1 I2C address LUT, else IGPO byte `[30:24]` = `[7:0]` | IGPI word 0 | top level |
| 1 | `REG_I2C` command | I2C readback | `axis_i2c_dme_wrapper` |
| 2 | `REG_SPI0` | SPI0 data | `axis_spi_wrapper` |
| 3 | `REG_GPIO_CTRL` | EGPIO readback | `axis_gpio` |
| 4 | `REG_WR_RXDMA_CNF0` buffer confirm | `REG_RD_RXDMA_BST0` | `dma_rxrq_us` |
| 5 | `REG_WR_RXDMA_CTRL0` start / stop | `REG_RD_RXDMA_BST1` | `dma_rxrq_us` |
| 6 | `REG_WR_MBUS2_ADDR` | `REG_RD_RXDMA_STAT` | top level / `dma_rxrq_us` |
| 7 | `REG_WR_MBUS2_DATA` | 0 | MBUS2 target |
| 8 | `REG_WR_PNTFY_CFG` | 0 | `pcie_notification_gen_us` |
| 9 | `REG_WR_PNTFY_ACK` | 0 | `pcie_notification_gen_us` |
| 10 | `REG_WR_FLASHSPI_CMD` | `REG_RD_FLASHSPI_STAT` | `al_spi_memory_wrapper` |
| 11 | `REG_WR_FLASHSPI_ADDR` | `REG_RD_FLASHSPI_DATA` | `al_spi_memory_wrapper` |
| 12 | `REG_WR_TXDMA_CNF_L` (old interface) | 0 | `dma_tx_wrapper` |
| 13 | `REG_WR_TXDMA_CNF_T` (old interface) | 0 | `dma_tx_wrapper` |
| 14 | `REG_WR_TXDMA_COMB`: `[31]`=0 TX DMA control, `[31]`=1 timer command | 0 | `dma_tx_wrapper` / `time_sync` |
| 15 | `REG_INTS` event routing | 0 | `event_router` |
| 16–27 | ignored | IGPI words 0–11 | top level |
| 28 | `REG_WR_TXDMA_CFG0` | `REG_RD_TXDMA_STAT` | `dma_tx_wrapper` |
| 29 | `REG_WR_TXDMA_CFG1` | `REG_RD_TXDMA_STATM` | `dma_tx_wrapper` |
| 30 | `REG_WR_TXDMA_TS_HI` | `REG_RD_TXDMA_STATTS` | `dma_tx_wrapper` |
| 31 | `REG_WR_TXDMA_TS_LO` | `REG_RD_TXDMA_STAT_CPL` | `dma_tx_wrapper` |
| 48–50 | `REG_SPI1`–`REG_SPI3` | SPI1–SPI3 data | `axis_spi_wrapper` |
| 52 | `REG_LBDSP` (not implemented) | 0 | — |
| 54 | `REG_UART_TRX` TX byte | RX byte | `simple_uart_trx_axisfifo` |
| 56, 57 | `REG_CFG_PHY_0`, `REG_CFG_PHY_1` | PHY readback | `cfg_port_*` pins |
| 58 | `REG_SPI_EXT_CFG` | 0 | `axis_spi_ext_wrapper` |
| 59 | `REG_SPI_EXT_DATA` | SPI_EXT data | `axis_spi_ext_wrapper` |
| 60 | `REG_I2C2_CFG` I2C2 address LUT | 0 | top level |
| 61 | `REG_I2C2` command | I2C2 readback | second `axis_i2c_dme_wrapper` |
| 62 | `REG_RFFE` command | RFFE readback | `axis_rffe_wrapper` |

All other numbers ignore writes and read 0.

### MBUS2: the indirect bus

Two CSRs reach four targets that are not in the CSR map.

```
 CSR6 write, [31]=0 :  [9:8] target, low bits = register address inside the target
 CSR7 write         :  data, goes to the selected target (its ready stalls the write)

  [9:8]   target                    address      port
   00     dma_rxrq_us config        [7:0]        s_al       (m2_al)
   01     RX FE command             0 only       fe_simple_rx s_fifo_burst_cmd
   10     dma_tx_wrapper config     [7:0]        s_dmacfg   (m3_al)
   11     TX FE command             0 only       fe_simple_tx s_fe_cmd
```

## 5. RX front end

```
                  adc_clk                      :                 pclk
                                               :
 adc_realigned  -->+--------------+ -- fifo_burst_fill ----->+-------------+
 adc_fifo_valid -->|              | -- fifo_burst_skip ----->|             |
 adc_flags (n/c)   |              | -- fifo_burst_mlowmrk -->|             |
 rx_ready       <--| fe_simple_rx | -- fifo_burst_rst_ack -->| dma_rxrq_us |
 adc_enable     <--|              | <- fifo_burst_release ---|             |
 adc_ch_enable  <--|              | <- fifo_burst_rst -------|             |
 rx_streaming   <--|              |                          +-------------+
                   +--------------+ <- command: MBUS2 target 01
                          |         <- fifo_burst_timer_rst = !rx_timer_en   (time_sync)
                          |         <- cfg_mlowmrk = max packet size (section 3)
                          v
                 RX BRAM, port B (write)
```

- `fe_simple_rx` packs `adc_realigned` into bursts and writes them into the
  RX BRAM: 64 KiB, dual clock, port B is `ADC_CHANS * ADC_WIDTH` bits wide,
  port A is `C_DATA_WIDTH` bits wide.
- The burst handshake signals are in the `pclk` domain (`fifo_burst_clk`); the
  FE does the crossing inside when `ADC_ASYNC_CLK` is set.
- `fill`, `skip` and `mlowmrk` are toggles, one edge per event. `fill`: a
  burst is complete in the BRAM. `mlowmrk`: one more max-size packet of the
  current burst is in the BRAM, so the DMA engine can start before the burst
  ends. `skip`: a burst was dropped because the BRAM was full. `release`: the
  DMA engine has moved a burst out, its space can be reused. `rst` /
  `rst_ack`: 4-phase reset of the FE burst logic.
- `adc_ch_enable` and `rx_streaming` are also reported to `dma_rxrq_us`
  (`fe_stat`).
- The module name can be replaced with the `FE_RX_IPCORE` macro.
- `REG_RD_RXFE_PWR0/PWR1` and `REG_RD_TIMEEVENT` read 0; `adc_flags` is not
  used.

## 6. RX DMA

```
                           pclk                              :     hclk (PCIe) / pclk (USB)
                                                             :
 MBUS2 target 00 --- config --->+-------------+                     tran_usb_active
 CSR5 wr ------ start / stop -->|             |-- tcq: laddr, raddr,   0 --> al_ram_to_pcie_memwr
 CSR4 wr ---- buffer confirm -->| dma_rxrq_us |        length, tag --->|
 CSR4,5,6 rd <----- status -----|             |<- tcq done: ctag ------1 --> al_ram_to_rx_usbeps
                                +-------------+
                                  |    ^     |
              int 0 (PCIe only)   |    |     +-- inplace_cnf (USB only) --> al_ram_to_rx_usbeps
                                  v    |
                              events   +-- stat_cnf: the event generator has read CSR4,5,6

 PCIe:  RX BRAM port A ==> alrdwr_to_bram ==> al_ram_to_pcie_memwr ==> MemWr TLP ==> RQ mux port 2
 USB :  RX BRAM port A ==> alrdwr_to_bram ==> al_ram_to_rx_usbeps  ==> 32-bit stream ==> EP3 IN
```

1. `dma_rxrq_us` turns the FE burst events into transfer commands: local BRAM
   address, host address, length (up to 512 B), tag. One command at a time
   goes to the active mover, which answers with a completion.
2. PCIe: `al_ram_to_pcie_memwr` reads the BRAM and sends one MemWr TLP per
   command into the host DMA buffer.
3. USB: `al_ram_to_rx_usbeps` sends the same data as 32-bit words to EP3 IN.
   The host address is not used.
4. After a command completes, the engine releases the burst in the FE.
5. End of a host buffer, PCIe: interrupt source 0. The host reads the status
   (or gets it in the event record), then confirms the buffer with CSR4.
6. End of a host buffer, USB: no interrupt. `inplace_cnf` makes the USB mover
   add a 4-word status trailer to the stream: RX DMA buffer and burst
   counters (CSR4, CSR5), then the 64-bit TX deframer status `fetx_stat`
   (low word first).
7. `rx_streamingready` goes to `time_sync`, `rx_dmaactive` shows the applied
   start / stop state (not connected further).

### USB status trailer (128 bits)

`al_ram_to_rx_usbeps` adds the trailer after the last data word of each host
buffer, in the same USB transfer (`tlast` is on trailer word 3). The trailer
can also be sent alone, when the engine closes a buffer without data. The
values are sampled when each word is sent, not latched together.

```
 bit  127         96 95          64 63          32 31           0
     +--------------+--------------+--------------+--------------+
     |    word 3    |    word 2    |    word 1    |    word 0    |
     | fetx_stat hi | fetx_stat lo | rxdma_bursts | rxdma_buffs  |
     +--------------+--------------+--------------+--------------+
 sent      4th            3rd            2nd            1st
```

Word 0, bits `[31:0]`: `rxdma_buffs` (same as `REG_RD_RXDMA_BST0`, CSR4)

| Trailer bits | Word bits | Field |
|--------------|-----------|-------|
| `[23:0]` | `[23:0]` | Number of buffers skipped just before this buffer (all their bursts were dropped) |
| `[29:24]` | `[29:24]` | Host confirmation counter (`dbno_confirmed - dbno_xfred - 1`). Used for PCIe; USB does not use the confirmation window |
| `[30]` | `[30]` | Always 1 |
| `[31]` | `[31]` | 1 = all bursts of this buffer were filled |

Word 1, bits `[63:32]`: `rxdma_bursts` (same as `REG_RD_RXDMA_BST1`, CSR5)

| Trailer bits | Word bits | Field |
|--------------|-----------|-------|
| `[63:32]` | `[31:0]` | Burst fill bitmap of this buffer. With `B` bursts per buffer, burst `i` is word bit `32 - B + i`; 1 = filled, 0 = dropped |

Word 2, bits `[95:64]`: `fetx_stat[31:0]` (same as `REG_RD_TXDMA_STATM`, CSR29, on USB)

| Trailer bits | Word bits | Field |
|--------------|-----------|-------|
| `[66:64]` | `[2:0]` | TX deframer state, low 3 bits: 0 idle, 1–3 burst header words, 4 and up payload |
| `[67]` | `[3]` | The current TX packet is being dropped (late timestamp) |
| `[68]` | `[4]` | Burst descriptor output is busy (descriptor FIFO to the FE is full) |
| `[69]` | `[5]` | TX sample format bit |
| `[79:70]` | `[15:6]` | Free space in the TX BRAM in 256-byte units, after reserving one 512-byte packet. Word bit 15 set = full |
| `[95:80]` | `[31:16]` | Count of dropped (late) TX packets |

Word 3, bits `[127:96]`: `fetx_stat[63:32]`

| Trailer bits | Word bits | Field |
|--------------|-----------|-------|
| `[111:96]` | `[15:0]` | Count of TX packets pushed to the FE |
| `[112]` | `[16]` | TX deframer state, bit 3 (only used with a 256-bit bus) |
| `[126:113]` | `[30:17]` | 0 |
| `[127]` | `[31]` | TX BRAM full (same as word 2 bit 15) |

Words 2 and 3 are 0 when `NO_TX = 1`. The TX counters restart when the TX
stream is stopped.

## 7. TX DMA (PCIe)

```
                           pclk                              :             hclk
                                                             :
 CSR12,13 wr (old) ------------>+----------------+
 CSR28..31 wr (cfg, time) ----->|                |-- tcq: laddr, raddr, -->+-------------------+
 CSR14 wr, [31]=0 (control) --->| dma_tx_wrapper |        length, tag      | pcie_rq_rc_al_mem |
 MBUS2 target 10 (config) ----->|                |<- tcq done: ctag -------|                   |
 CSR28..31 rd <---- status -----|                |<- stat_notlp, ----------|                   |
                                +----------------+   stat_cpl_nodata       +-------------------+
                                  |    |    ^                               |        ^       |
                            int 1 |    |    | feedback from                 | MemRd  | CplD  | data
                                  v    |    | fe_simple_tx                  v        |       v
                              events   |    | (section 8)          RQ mux port 0     RC    TX BRAM
                                       v                                                   port A
                 burst descriptor {timestamp, sample count, RAM address}
                                       |
                                       v
                          mux on tran_usb_active --> descriptor FIFO --> fe_simple_tx
```

1. The host posts a buffer: length and timestamp (CSR12/13 for the old
   interface, CSR28..31 for the new one), start / stop through CSR14.
2. `dma_tx_wrapper` (`circ_dma_tx_engine` + `dma_tx_pcie`) splits each burst
   into read commands, limited by `cfg_max_read_req_size`.
3. `pcie_rq_rc_al_mem` sends MemRd TLPs on RQ and writes the completion data
   from RC into the TX BRAM. RC is used by this module only.
4. For each burst the engine sends one descriptor to the FE. The descriptor
   FIFO is a `[cc]` FIFO when `DAC_ASYNC_CLK` is set, else a 32-deep FIFO.
5. When the FE has played the last burst of a buffer, the engine raises
   interrupt source 1.
6. `tx_buffprecharged` goes to `time_sync` as `tx_streamingready`.
   `txdma_nactive` holds the FE and the descriptor FIFO in reset while TX is
   stopped.

USB does not use steps 1–3: `usbeps_tx_deframer` in `usb2_core` writes TX BRAM
port A and makes the descriptors (section 11). `dma_tx_wrapper` still does
start / stop and status.

## 8. TX front end

```
                 pclk                          :                 dac_clk
                                               :
 descriptor FIFO ------------------------------> s_descr  +--------------+ ==> dac_realigned
 MBUS2 target 11 ------------------------------> s_fe_cmd |              | --> dac_fifo_valid
 dma_tx_wrapper: fe_mute, fe_swap, fe_format --> cfg_*    | fe_simple_tx | --> dac_frame
 tx_timer_en (time_sync) -------[sync]---------> dac_sync |              | <-- tx_ready
 txdma_nactive -----------------[sync]---------> rst      |              |
                                                          +--------------+
 proc_idx        <-- burst played, RAM space is free --------'   |   ^
 fedma_ts        <-- current FE time ------------------------'   |   | samples
 fedma_ram_addr  <-- BRAM read pointer ----------------------'   v   |
 txdma_fe_underruns <-- [cc_counter] <-- sig_underrun      TX BRAM, port B (read)
```

- `fe_simple_tx` takes a descriptor, waits until the FE timer reaches the
  burst timestamp, reads the samples from the TX BRAM and drives the DAC bus.
  A 0 to 1 edge on `dac_sync` resets the FE timer.
- Feedback to `dma_tx_wrapper` (and to `usb2_core` on USB): `proc_idx` frees
  the burst, `fedma_ts` lets the engine drop late bursts, `fedma_ram_addr`
  shows how much of the BRAM is free. The FE does the crossing to `pclk`.
- `tx_streaming = !dac_rst`, so it is 1 while the TX DMA is active.
- TX BRAM: 128 KiB, port A `C_DATA_WIDTH` bits, port B `DAC_CHANS * 16` bits.
  With `ULTRA_SCALE = 0` and `TX_EX_CORE = 0` it is a 96 KiB RAM of 12-bit
  samples: the upper 12 bits of each 16-bit sample are stored and the lower
  4 bits read back as 0.
- The module name can be replaced with the `FE_TX_IPCORE` macro.

## 9. Timer start (time_sync)

```
 CSR14 write, [31]=1 --> time_sync      [18:16] start mode, [19] sysref generator on

 pps_on_in --[sync]--->+-----------+--> rx_timer_en --> fe_simple_rx (timer runs)
 rx_streamingready --->| time_sync |--> tx_timer_en --> fe_simple_tx dac_sync
 tx_streamingready --->|  (pclk)   |--> sysref_gen  =  pclk / 4096
                       +-----------+
```

| Mode | Timers start |
|------|--------------|
| 0 | never (both timers stopped) |
| 1 | at the next PPS (also turns the sysref generator off) |
| 2 | when RX is ready |
| 3 | when TX is ready |
| 4 | when RX and TX are ready |
| 5 | when RX or TX is ready |
| 6 | as mode 4, after a delay of 2^20 `pclk` cycles |
| 7 | immediately |

Both timers always start together. `time_sync` is inside the TX generate
block: with `NO_TX = 1` there is no `time_sync`, `rx_timer_en` is always 1 and
`sysref_gen` is 0.

## 10. Events, notification and interrupts

```
 sources (pclk)                              CSR15 REG_INTS: per event -> bus, number, bucket
  0  dma_rxrq_us    --+                                 |
  1  dma_tx_wrapper   |                                 v
  2..5  SPI0..SPI3    +--> event_serialzer --> event_router --- bus 0: MSI number -------+
  6  I2C              |                                 |                                |
  7  SPI_EXT          |                               bus 1                              |
  8  I2C2             |                                 v                                |
  9  RFFE           --+                          event_fifo_gen <-- egrb --> CSR read    |
                                                   |         |                           |
                               header + CSR values |         +--> event_deserialzer      |
                                                   v              --> dma_rxrq_us        |
                                               FIFO (16)              stat_cnf (event 0) |
                                                   |                                     |
                                          tran_usb_active                                |
                                      0 /                 \ 1                            |
                   pcie_notification_gen_us            usb2_core EP2 IN                  |
                      |              |                                                   v
       record MemWr   |              +--- MSI number (after the record is sent) --> priority mux
                      v                                                         (notification first)
              [cc] --> [pkt fifo] --> RQ mux port 1                                      |
                                                                                       [cc]
                                                                                         v
                                                              pci_msi_intrrupt (hclk) --> cfg_interrupt
```

- `REG_INTS` write: `[4:0]` event number, `[15:8]` number to dispatch (MSI
  vector), `[19:16]` bus (0 = MSI only, 1 = event with data, 15 = drop),
  `[25:20]` user data (`[21:20]` = notification bucket).
- Bus 0: only the MSI number goes out. The host then reads the status CSRs
  itself.
- Bus 1: `event_fifo_gen` reads the CSRs of the event through the same read
  mux as the host and sends them as event words. The host does not read
  these CSRs.

| # | Source | CSRs read on bus 1 | Event words |
|---|--------|--------------------|-------------|
| 0 | RX DMA | 4, 5, 6 (`RXDMA_BST0`, `BST1`, `STAT`) | 4 |
| 1 | TX DMA | 28, 29, 30 (`TXDMA_STAT`, `STATM`, `STATTS`) | 4 |
| 2 | SPI0 | 2 | 2 |
| 3 | SPI1 | 48 | 2 |
| 4 | SPI2 | 49 | 2 |
| 5 | SPI3 | 50 | 2 |
| 6 | I2C | 1 | 2 |
| 7 | SPI_EXT | 59 | 2 |
| 8 | I2C2 (when `I2C_COUNT > 1`) | 61 | 2 |
| 9 | RFFE (when `RFFE_PRESENT`) | 62 | 2 |

Event word format: first a header, then the CSR values.

```
 header:  [31:16] sequence number   [15:12] CSR count - 1   [11:6] aux   [5:0] event number
 aux   :  [1:0] bucket, upper bits = dispatched MSI number
```

- PCIe: `pcie_notification_gen_us` writes each event as a 16-byte record into
  a ring in host memory (one 4 KiB page of 256 records per bucket). The host
  sets the page address with `REG_WR_PNTFY_CFG` and acknowledges read records
  with `REG_WR_PNTFY_ACK`. After the record is sent, the module requests the
  MSI.
- The event MemWr crosses to `hclk`, then `axis_fifo_pkt` holds it until it is
  whole (`COLLAPSE_RQ_EVENT`). With a 256-bit RQ the top level puts the
  128-bit TLP into the right half of the bus (`FULLY_COMPATIBLE_256`).
- USB: the event words go to EP2 IN unchanged, no ring and no MSI.
- After event 0 has been read on bus 1, `event_fifo_gen` sends a confirm to
  `dma_rxrq_us` (`stat_cnf`), so the engine knows the host has the status.
- The UART has no interrupt connection.

## 11. USB2

```
        phy_clk  :                         pclk
                 :
 ULPI pins <--> usb2_ulpi_usbeps
 (phy_*)          |
                  +-- EP0      control, 64 B   : enumeration, handled inside usb2_ulpi_usbeps
                  |
                  +-- EP1 OUT  512 B --> csr_fifo (64) --> usbeps_al_bridge --> AL master uul --> CSR
                  +-- EP1 IN   512 B <-- read data <------------'
                  |
                  +-- EP2 IN    64 B <-- event words (section 10)
                  |
                  +-- EP3 OUT  512 B ==> usbeps_tx_deframer ==> TX BRAM port A
                  |                           |    ^                + burst descriptors --> fe_simple_tx
                  |                           |    +-- fedma_ram_addr, fedma_ts (flow control)
                  |                           +--> fetx_stat --> dma_tx_wrapper status CSRs
                  |
                  +-- EP3 IN   512 B <== al_ram_to_rx_usbeps <== RX BRAM port A
                                              ^
                                              +-- tcq commands, inplace_cnf from dma_rxrq_us
```

- `usb2_core` contains `usb2_ulpi_usbeps` (ULPI PHY layer `usb2_phy_chirp`,
  transaction layer `usb2_tran_if`, a 4 KiB packet RAM and the stream front
  ends `usb_fe_axis_rx` / `usb_fe_axis_tx`), the CSR bridge and the TX
  deframer.
- Internally the endpoints are streams 0, 1, 2 = EP1, EP2, EP3. There is no
  EP2 OUT.
- TX on USB: the deframer reads the burst header from the EP3 OUT data,
  writes the samples into the TX BRAM and makes the descriptor. It stops
  taking data when the BRAM is full (it compares with the FE read pointer).
  It is held in reset while `txdma_nactive` is set or USB is not active.
- RX on USB: see section 6.
- `usb_bus_reset` is an output for the board top. Without `USB2_PRESENT` all
  USB connections are tied off.

## 12. PCIe RQ arbitration

`axis_mux` (3 ports, `hclk`) shares the RQ interface.

| Port | Source | TLPs |
|------|--------|------|
| 2 | `al_ram_to_pcie_memwr` | RX data MemWr |
| 1 | `pcie_notification_gen_us` | event record MemWr |
| 0 | `pcie_rq_rc_al_mem` | TX data MemRd |

- RC goes only to `pcie_rq_rc_al_mem`. CQ and CC carry only register access.
- `s_axis_rq_tuser[11:0]` comes from the mux (first/last byte enables and the
  address offset). The other bits are 0.
- `us_rq_busy` is 0 unless the code is built with `SEQNUM_RQ`. Then the top
  level counts RQ packets against `pcieus_rq_seq_num0` and holds back the RX
  mover and the notification writer while too many packets are in the core.

## 13. Low-speed peripherals

All run on `pclk` and are reached only through their CSRs.

| Block | CSRs | Pins | Event |
|-------|------|------|-------|
| I2C (`axis_i2c_dme_wrapper`), 2 buses, address LUT from CSR0 | 1 | `sda/scl[1:0]` | 6 |
| I2C2, when `I2C_COUNT > 1`, address LUT from CSR60 | 61 | `sda/scl[3:2]` | 8 |
| MIPI RFFE (`axis_rffe_wrapper`), when `RFFE_PRESENT`: `RFFE_BUS_COUNT` buses with a common SCLK of at most `RFFE_SPEED` | 62 | `rffe_sclk`, `rffe_sdata_*` | 9 |
| SPI0–SPI3 (`axis_spi_wrapper`), width and divider from `SPI_WIDTH`, `SPI_DIV` | 2, 48–50 | `spi_*[3:0]` | 2–5 |
| SPI_EXT, 8 chip selects, when `SPI_EXT_PRESENT` | 58, 59 | `spi_ext_*` | 7 |
| QSPI flash (`al_spi_memory_wrapper`) + 128-byte buffer at `0x800` | 10, 11 | `flash_*` | — |
| UART 9600 baud, when `UART_PRESENT` | 54 | `uart_rxd/txd` | — |
| EGPIO with 2 alternative functions, when `EGPIO_PRESENT` | 3 | `egpio_*` | — |
| IGPO: `IGPO_COUNT` output bytes with a write strobe | 0 (write) | `igpo_data/strobe` | — |
| IGPI: up to 48 input bytes | 0, 16–27 (read) | `igpi_data` | — |
| PHY config ports, 2 ports with shared write data | 56, 57 | `cfg_port_*` | — |

## 14. Build options

| Parameter | Effect |
|-----------|--------|
| `NO_TX = 1` | No TX DMA, TX FE, TX BRAM, `time_sync`. TX CSRs read 0, writes are ignored, `m_axis_rc_tready = 1`, RX timer always on |
| `USB2_PRESENT = 0` | No `usb2_core`, no USB RX mover. `tran_usb_active` is always 0 |
| `ULTRA_SCALE` | UltraScale+ RQ/RC/CQ/CC format or 7-Series TLP format; selects the BRAM IP variants |
| `C_DATA_WIDTH` | 64, 128 or 256-bit PCIe bus. Must match one of the generated BRAM IPs |
| `USE_EXT_ADC_CLK`, `USE_EXT_DAC_CLK` | FE runs on `adc_clk_ext` / `dac_clk_ext` |
| `TX_EX_CORE` | Extended TX: 64-bit timestamps, late burst discard, wider descriptors |
| `TX_SUPPORT_4CH`, `TX_SUPPORT_8CH`, `DAC_CHANS`, `ADC_CHANS` | Channel count of the FE data buses |
| `COLLAPSE_CC_REPLY`, `COLLAPSE_RQ_EVENT` | Store whole packets before sending on CC / event RQ |
| `I2C_COUNT`, `SPI_EXT_PRESENT`, `EGPIO_PRESENT`, `UART_PRESENT`, `RFFE_PRESENT` | Optional peripherals; `I2C_COUNT > 1` or `RFFE_PRESENT` also widens the event number to 4 bits (16 event sources) |
