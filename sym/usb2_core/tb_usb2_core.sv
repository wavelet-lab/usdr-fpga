// usb2_core testbench: device -> host bulk IN throughput of one stream
// (s_axis_usbtx_* -> EP 0x83) over a high speed USB 2.0 bus.
//
//   ULPI PHY + HS wire model : ulpi_hs_phy.sv
//   host model               : this file (tasks below)
//
// Sequence
//   1. PHY power-on, link initialization (ULPI register writes), attach
//   2. bus reset with the high speed detection handshake (device chirp K,
//      host K-J chirps), SOFs every 125 us from then on
//   3. enumeration, Windows-like: GET_DESCRIPTOR(device, 64) at address 0,
//      second bus reset (from HS: 3 ms of squelch, revert to FS, SE0, chirp
//      again; +no_reset2 skips it), SET_ADDRESS, GET_DESCRIPTOR device /
//      configuration (9, then wTotalLength) / strings / device qualifier,
//      SET_CONFIGURATION(1). The descriptors are parsed and checked
//      (high speed, EP 0x83 bulk with 512 byte max packet).
//   4. streaming: the source keeps s_axis_usbtx_tvalid high (a 32-bit
//      counter, keep = 4'hf, tlast every +frame bytes); the host issues IN
//      tokens to EP 0x83 back to back, as fast as the bus allows, and checks
//      every packet (PID check, CRC16, DATA0/1 sequence, packet sizes, the
//      payload byte stream). After +warm microframes the bus is measured
//      for +uframes microframes.
//
// Host timing (bit times, 1 bt = 1/480 MHz; one 60 MHz ULPI clock = 8 bt)
//   +host_ipd=88      gap between two host packets / before a token (spec
//                     minimum inter-packet delay, 88 bt)
//   +host_resp=88     gap between the device DATA and the host ACK
//   +host_timeout=816 device response timeout (spec 736..816 bt)
//   SOF every 60000 bt (125 us); a transaction is started only if it ends
//   before the next SOF in the worst case (max packet, worst bit stuffing,
//   192 bt device response), as a USB 2.0 host schedules.
// The defaults are the fastest host the spec allows: the result is the
// upper bound for this device. Real hosts (xHCI) leave larger gaps.
//
// Plusargs: +uframes=N (40) +warm=N (2) +frame=BYTES (16384) +pclk_mhz=F
//   (125) +no_reset2 +squelch_in_rx=0|1 (1) +verbose
//   +dump=all|stream +dumpfile=NAME (waveforms, see run_iverilog.sh --vcd)
//   +host_ipd / +host_resp / +host_timeout / +eof_margin=BT (0)
//   +phy_rx_lat= +phy_rx_end= +phy_tx_start= PHY pipeline delays in cycles
//   (4 / 4 / 2), see ulpi_hs_phy.sv
//   Stress: +ack_drop=N (no ACK for every Nth bulk DATA: the device must send
//   it again), +src_rate=P (source tvalid in P % of the cycles), +ctrl_every=N
//   (GET_DESCRIPTOR every N bulk packets while streaming)
//   +budget_nostuff: budget transactions without bit stuffing (the 13 x 512 B
//   per microframe of the USB 2.0 spec table); default worst case stuffing
//
// Timing checks: device response times, the reset / chirp handshake, control
// transfer deadlines and the host model's own timing are measured and checked
// against the USB 2.0 limits (out of spec = error); report() lists them with
// min / avg / max, the spec range and the section.
//
// Result: "PASS" / "FAIL" line at the end, statistics before it.
`timescale 1ns/1ps

module tb_usb2_core;

`include "usb_enums.vh"

localparam [15:0] USDR_PID  = 16'hdea9;
localparam [6:0]  DEV_ADDR  = 7'h2a;
localparam        STREAM_EP = 4'h3;      // stream 2 of usb2_core -> EP 3 IN
localparam        UFRAME_BT = 60000;     // 125 us

// ---------------------------------------------------------------- clocks
reg     phy_clk = 1'b0;
reg     pclk    = 1'b0;
real    pclk_half = 4.0;
always #(8.33333) phy_clk = ~phy_clk;     // 60 MHz ULPI clock
always #(pclk_half) pclk  = ~pclk;

reg     phy_rst = 1'b1;
reg     prst    = 1'b1;

// ---------------------------------------------------------------- DUT
wire [7:0] phy_do, phy_di;
wire       phy_doe, phy_dir, phy_nxt, phy_stp;

wire        src_tready;
reg         src_en = 1'b0;
reg  [31:0] src_word = 0;
integer     src_fpos = 0;            // word in the current frame
integer     frame_bytes = 16384;
wire        src_tlast = (src_fpos == frame_bytes / 4 - 1);

wire        m_al_wvalid, m_al_arvalid, m_al_rready, s_evd_ready;
wire        usb_bus_reset;
wire [31:0] usb_debug_p0, usb_debug_p1;

usb2_core #(
    .USDR_PID(USDR_PID)
) dut (
    .phy_rst(phy_rst),
    .phy_clk(phy_clk),
    .phy_do(phy_do),
    .phy_di(phy_di),
    .phy_doe(phy_doe),
    .phy_dir(phy_dir),
    .phy_nxt(phy_nxt),
    .phy_stp(phy_stp),

    .clk(pclk),
    .rst(prst),

    .m_al_waddr(),
    .m_al_wdata(),
    .m_al_wvalid(m_al_wvalid),
    .m_al_wready(1'b1),
    .m_al_araddr(),
    .m_al_arvalid(m_al_arvalid),
    .m_al_arready(1'b1),
    .m_al_rdata(32'h0),
    .m_al_rvalid(1'b0),
    .m_al_rready(m_al_rready),

    .s_evd_data(32'h0),
    .s_evd_last(1'b0),
    .s_evd_valid(1'b0),
    .s_evd_ready(s_evd_ready),

    .tx_nactive(1'b1),
    .fetx_mode_format(1'b0),
    .fetx_stat(),
    .txfe_out_rd_addr({10{1'b0}}),
    .txfe_out_rd_time({48{1'b0}}),
    .mem_tvalid(),
    .mem_tready(1'b1),
    .mem_taddr(),
    .mem_tdata(),
    .mem_tkeep(),
    .m_usbs_burst_data(),
    .m_usbs_burst_valid(),
    .m_usbs_burst_ready(1'b1),
    .m_usbs_burst_busy(1'b1),

    .s_axis_usbtx_tready(src_tready),
    .s_axis_usbtx_tdata(src_word),
    .s_axis_usbtx_tlast(src_tlast),
    .s_axis_usbtx_tvalid(src_v),
    .s_axis_usbtx_tkeep(4'hf),

    .usb_bus_reset(usb_bus_reset),
    .usb_debug_p0(usb_debug_p0),
    .usb_debug_p1(usb_debug_p1)
);

ulpi_hs_phy phy (
    .clk(phy_clk),
    .link_do(phy_do),
    .link_doe(phy_doe),
    .stp(phy_stp),
    .dir(phy_dir),
    .nxt(phy_nxt),
    .di(phy_di)
);

wire usb_hs         = dut.usb2_ulpi_usbeps.cfg_usb_highspeed;
wire usb_configured = dut.usb2_ulpi_usbeps.usb_configured;
wire [6:0] usb_addr = dut.usb2_ulpi_usbeps.self_usb_addr;

// ---------------------------------------------------------------- source
// 32-bit counter, one word per beat; tvalid always high once enabled, or
// high in +src_rate=P percent of the cycles (held until the beat is taken)
integer src_rate  = 100;
reg     src_v     = 1'b0;
integer src_beats = 0;
integer src_cycles = 0;          // pclk cycles with src_en, window only
integer src_rdy_cycles = 0;      // ... with tready
integer src_win_beats = 0;
reg     win_active = 1'b0;

always @(posedge pclk) begin
  if (!src_v || src_tready)
    src_v <= src_en && (src_rate >= 100 || ($random & 32'h7fffffff) % 100 < src_rate);
  if (src_v && src_tready) begin
    src_word  <= src_word + 1;
    src_fpos  <= src_tlast ? 0 : src_fpos + 1;
    src_beats <= src_beats + 1;
  end
  if (win_active && src_en) begin
    src_cycles <= src_cycles + 1;
    if (src_tready) begin
      src_rdy_cycles <= src_rdy_cycles + 1;
      src_win_beats  <= src_win_beats + 1;
    end
  end
end

// ---------------------------------------------------------------- host
integer errors = 0;
integer verbose = 0;
integer host_ipd = 88, host_resp = 88, host_timeout = 816, eof_margin = 0;

task terr(input [8*96-1:0] msg);
  begin
    errors = errors + 1;
    $display("[%0d] TB ERROR: %0s", phy.cyc, msg);
  end
endtask

task fatal(input [8*96-1:0] msg);
  begin
    terr(msg);
    report();
    $display("FAIL tb_usb2_core");
    $finish;
  end
endtask

task tick;
  begin @(posedge phy_clk); #1; end
endtask

task wait_cyc(input integer n);
  integer i;
  begin for (i = 0; i < n; i = i + 1) tick; end
endtask

task wait_bt(input integer t);
  begin while (phy.cyc * 8 < t) tick; end
endtask

// --- CRCs (independent of the RTL), reflected form, LSB first on the wire
function [4:0] crc5(input [10:0] d);
  integer i;
  reg [4:0] c;
  begin
    c = 5'h1f;
    for (i = 0; i < 11; i = i + 1)
      c = ((c[0] ^ d[i]) ? ((c >> 1) ^ 5'h14) : (c >> 1));
    crc5 = ~c;
  end
endfunction

reg [15:0] crc16_acc;
task crc16_byte(input [7:0] b);
  integer k;
  begin
    crc16_acc = crc16_acc ^ b;
    for (k = 0; k < 8; k = k + 1)
      crc16_acc = crc16_acc[0] ? ((crc16_acc >> 1) ^ 16'ha001) : (crc16_acc >> 1);
  end
endtask

// wire length of a packet of n bytes (PID..CRC) for the microframe budget:
// worst case bit stuffing (default) or none (+budget_nostuff)
integer budget_stuff = 1;
function integer wc_bits(input integer n);
  wc_bits = 32 + (budget_stuff ? (n * 8 * 7 + 5) / 6 : n * 8) + 8;
endfunction

// --- bus statistics
localparam K_SOF = 0, K_TOKEN = 1, K_HDATA = 2, K_HHS = 3, K_DDATA = 4, K_DHS = 5, K_NUM = 6;
integer busy_bt [0:K_NUM-1];
integer win_start_bt = 0, win_end_bt = 0;

task stat_pkt(input integer kind, input integer s, input integer e);
  begin
    if (win_active && s >= win_start_bt) busy_bt[kind] = busy_bt[kind] + (e - s);
  end
endtask

// --- timing checks against the USB 2.0 specification
// Every measurement goes through chk(): min / avg / max are kept, a value
// outside [lo, hi] (a negative limit = none) is an error. The table is
// printed by report().
localparam U_BT = 0, U_US = 1, U_CLK = 2;
localparam G_DEV = 0, G_LINK = 1, G_RESET = 2, G_CTRL = 3, G_HOST = 4, G_NUM = 5;
localparam
  C_IN0_DATA   = 0,   // device response times (bt)
  C_IN_DATA    = 1,
  C_IN_NAK     = 2,
  C_IN_STALL   = 3,
  C_SETUP_ACK  = 4,
  C_OUT_ACK    = 5,
  C_OUT_NAK    = 6,
  C_OUT_STALL  = 7,
  C_OUT_NYET   = 8,
  C_TURN       = 9,   // ULPI link turnaround (clk)
  C_FILTSE0    = 10,  // reset / chirp (us)
  C_WTREV      = 11,
  C_WTRSTHS    = 12,
  C_UCH        = 13,
  C_UCHEND     = 14,
  C_HSSWITCH   = 15,
  C_REQ_DATA1  = 16,  // control transfers (us)
  C_REQ_DATAN  = 17,
  C_REQ_STATUS = 18,
  C_REQ_NODATA = 19,
  C_SETADDR    = 20,
  C_H_IPD      = 21,  // host model
  C_H_AFTERDEV = 22,
  C_H_HSGAP    = 23,
  C_H_SOF      = 24,
  C_H_WTDCH    = 25,
  C_H_DCHBIT   = 26,
  NCHK         = 27;

reg [8*46-1:0] chk_name [0:NCHK-1];
reg [8*12-1:0] chk_ref  [0:NCHK-1];
integer        chk_grp  [0:NCHK-1];
integer        chk_unit [0:NCHK-1];
integer        chk_cnt  [0:NCHK-1];
integer        chk_bad  [0:NCHK-1];
real           chk_lo   [0:NCHK-1];
real           chk_hi   [0:NCHK-1];
real           chk_min  [0:NCHK-1];
real           chk_max  [0:NCHK-1];
real           chk_sum  [0:NCHK-1];

task chk_def(input integer i, input integer grp, input integer un, input real lo, input real hi,
             input [8*46-1:0] name, input [8*12-1:0] sref);
  begin
    chk_name[i] = name; chk_ref[i] = sref;
    chk_grp[i]  = grp;  chk_unit[i] = un;
    chk_lo[i]   = lo;   chk_hi[i]   = hi;
    chk_cnt[i]  = 0;    chk_bad[i]  = 0;
    chk_sum[i]  = 0.0;
  end
endtask

function [8*24-1:0] unit_name(input integer u);
  unit_name = (u == U_BT) ? "bt" : (u == U_US) ? "us" : "clk";
endfunction

task chk(input integer i, input real v);
  begin
    if (chk_cnt[i] == 0 || v < chk_min[i]) chk_min[i] = v;
    if (chk_cnt[i] == 0 || v > chk_max[i]) chk_max[i] = v;
    chk_sum[i] = chk_sum[i] + v;
    chk_cnt[i] = chk_cnt[i] + 1;
    if ((chk_lo[i] >= 0.0 && v < chk_lo[i]) || (chk_hi[i] >= 0.0 && v > chk_hi[i])) begin
      chk_bad[i] = chk_bad[i] + 1;
      errors     = errors + 1;
      if (chk_bad[i] <= 3)
        $display("[%0d] TB ERROR: out of spec: %0s = %0.3f %0s (%0s)", phy.cyc, chk_name[i], v,
                 unit_name(chk_unit[i]), chk_ref[i]);
    end
  end
endtask

// device response (rx_resp, bt) of class i + the ULPI link turnaround
task chk_resp(input integer i);
  begin
    chk(i, rx_resp);
    chk(C_TURN, phy.turn_last);
  end
endtask

task chk_init;
  begin
    // response time, 7.1.18.2: a device answers 8..192 bt after the host EOP
    // (at its connector; the cable delay is not modelled)
    chk_def(C_IN0_DATA,  G_DEV, U_BT, 8, 192, "IN (EP0) -> DATA0/1", "7.1.18.2");
    chk_def(C_IN_DATA,   G_DEV, U_BT, 8, 192, "IN (bulk EP 0x83) -> DATA0/1", "7.1.18.2");
    chk_def(C_IN_NAK,    G_DEV, U_BT, 8, 192, "IN -> NAK", "7.1.18.2");
    chk_def(C_IN_STALL,  G_DEV, U_BT, 8, 192, "IN -> STALL", "7.1.18.2");
    chk_def(C_SETUP_ACK, G_DEV, U_BT, 8, 192, "SETUP DATA0 -> ACK", "7.1.18.2");
    chk_def(C_OUT_ACK,   G_DEV, U_BT, 8, 192, "OUT DATAx -> ACK", "7.1.18.2");
    chk_def(C_OUT_NAK,   G_DEV, U_BT, 8, 192, "OUT DATAx -> NAK", "7.1.18.2");
    chk_def(C_OUT_STALL, G_DEV, U_BT, 8, 192, "OUT DATAx -> STALL", "7.1.18.2");
    chk_def(C_OUT_NYET,  G_DEV, U_BT, 8, 192, "OUT DATAx -> NYET", "7.1.18.2");
    // response = (RX_END + turn + 1 + TX_START) * 8 + (0..7) bt <= 192 bt;
    // at least 2 cycles: the RxActive = 0 RXCMD, then the dir turnaround
    chk_def(C_TURN, G_LINK, U_CLK, 2, 23 - phy.rx_end_cyc - 1 - phy.tx_start_cyc,
            "RxActive low (RXCMD) -> TXCMD on the bus", "192 bt");
    // reset and high speed detection handshake, 7.1.7.5 / Table 7-14
    chk_def(C_FILTSE0, G_RESET, U_US, 2.5, -1, "FS idle: SE0 start -> device chirp K", "T_FILTSE0");
    chk_def(C_WTREV,   G_RESET, U_US, 3000, 3125, "HS idle: bus idle -> revert to FS (45h)", "T_WTREV");
    chk_def(C_WTRSTHS, G_RESET, U_US, 100, 875, "HS idle: revert to FS -> chirp K (SE0 seen)", "T_WTRSTHS");
    chk_def(C_UCH,     G_RESET, U_US, 1000, -1, "device chirp K duration", "T_UCH");
    chk_def(C_UCHEND,  G_RESET, U_US, -1, 7000, "reset detected -> device chirp K end", "T_UCHEND");
    chk_def(C_HSSWITCH, G_RESET, U_US, 2.5, 502.5, "3rd host chirp J start -> device HS (40h)", "7.1.7.5");
    // control transfers, 9.2.6
    chk_def(C_REQ_DATA1,  G_CTRL, U_US, -1, 500000, "SETUP -> 1st data stage DATA", "9.2.6.4");
    chk_def(C_REQ_DATAN,  G_CTRL, U_US, -1, 500000, "data stage: ACK -> next DATA", "9.2.6.4");
    chk_def(C_REQ_STATUS, G_CTRL, U_US, -1, 50000, "data stage end -> status ACK", "9.2.6.4");
    chk_def(C_REQ_NODATA, G_CTRL, U_US, -1, 50000, "no-data request: SETUP -> status ZLP", "9.2.6.4");
    chk_def(C_SETADDR,    G_CTRL, U_US, -1, 2000, "SET_ADDRESS status end -> new address used", "9.2.6.3");
    // host model: the stimulus itself must be legal
    chk_def(C_H_IPD,      G_HOST, U_BT, 88, -1, "host packet after a host packet", "7.1.18.2");
    chk_def(C_H_AFTERDEV, G_HOST, U_BT, 8, -1, "host packet after a device packet", "7.1.18.2");
    chk_def(C_H_HSGAP,    G_HOST, U_BT, 8, 192, "device DATA -> host ACK", "7.1.18.2");
    chk_def(C_H_SOF,      G_HOST, U_US, 124.9375, 125.0625, "SOF interval", "7.1.12");
    chk_def(C_H_WTDCH,    G_HOST, U_US, -1, 100, "device chirp end -> host chirp start", "T_WTDCH");
    chk_def(C_H_DCHBIT,   G_HOST, U_US, 40, 60, "host chirp K / J", "T_DCHBIT");
  end
endtask

function string limit_str(input integer i);
  begin
    if (chk_lo[i] >= 0.0 && chk_hi[i] >= 0.0)
      limit_str = $sformatf("%0.7g..%0.7g %0s", chk_lo[i], chk_hi[i], unit_name(chk_unit[i]));
    else if (chk_lo[i] >= 0.0)
      limit_str = $sformatf(">= %0.7g %0s", chk_lo[i], unit_name(chk_unit[i]));
    else
      limit_str = $sformatf("<= %0.7g %0s", chk_hi[i], unit_name(chk_unit[i]));
  end
endfunction

task report_timing;
  integer g, i;
  string  res;
  begin
    $display("");
    $display("==================== timing vs USB 2.0 specification ====================================================");
    for (g = 0; g < G_NUM; g = g + 1) begin
      case (g)
      G_DEV:   $display("Device response: host EOP end -> device SYNC start (bt = bit time; 1 ULPI clock = 8 bt)");
      G_LINK:  $display("ULPI link turnaround (clocks; budget for <= 192 bt with PHY RX end %0d + TX start %0d clocks)",
                        phy.rx_end_cyc, phy.tx_start_cyc);
      G_RESET: $display("Reset / high speed detection handshake (7.1.7.5, Table 7-14)");
      G_CTRL:  $display("Control transfers (9.2.6)");
      G_HOST:  $display("Host model (stimulus, must be in spec for the results to hold)");
      endcase
      $display("  %-46s %6s %10s %10s %10s  %-22s %-10s %s", "", "n", "min", "avg", "max", "spec", "ref", "result");
      for (i = 0; i < NCHK; i = i + 1) if (chk_grp[i] == g) begin
        if (chk_cnt[i] == 0)
          $display("  %-46s %6d %10s %10s %10s  %-22s %-10s %s", chk_name[i], 0, "-", "-", "-",
                   limit_str(i), chk_ref[i], "not exercised");
        else begin
          if (chk_bad[i]) res = $sformatf("FAIL x%0d", chk_bad[i]);
          else            res = "OK";
          if (chk_unit[i] == U_BT)
            $display("  %-46s %6d %10.1f %10.1f %10.1f  %-22s %-10s %0s  (%0.1f..%0.1f clk)", chk_name[i], chk_cnt[i],
                     chk_min[i], chk_sum[i] / chk_cnt[i], chk_max[i], limit_str(i), chk_ref[i],
                     res, chk_min[i] / 8.0, chk_max[i] / 8.0);
          else
            $display("  %-46s %6d %10.3f %10.3f %10.3f  %-22s %-10s %0s", chk_name[i], chk_cnt[i],
                     chk_min[i], chk_sum[i] / chk_cnt[i], chk_max[i], limit_str(i), chk_ref[i], res);
        end
      end
    end
    $display("PHY delays are model assumptions (+phy_rx_lat / +phy_rx_end / +phy_tx_start); the cable delay is not modelled.");
  end
endtask

// --- SOF / microframe scheduling
reg     sof_en = 1'b0;
integer next_sof_bt = 0;
integer uframe_idx  = 0;        // microframes since SOFs started
integer frame_no    = 0;
integer win_start_uf = -1, win_uframes = 40, warm_uframes = 2;
reg     win_done = 1'b0;
integer uf_data = 0, uf_nak = 0;
integer uf_min = 0, uf_max = 0, uf_sum = 0, uf_cnt = 0;
integer uf_hist [0:16];
integer sof_late = 0;
integer eof_idle_bt = 0;        // window: last packet end -> SOF (unused end of microframe)
integer resp_win_bt = 0;        // window: device response time (bus idle waiting for the device)

integer seen_tx = 0;            // device packets the host has looked at
integer last_host_end = 0;
integer last_host_start = 0;
integer tok_start = 0;          // start of the token of the current transaction
reg     last_pkt_dev = 1'b0;    // the last packet on the wire came from the device
integer prev_sof_bt = -1;       // start of the previous SOF (-1: none since the reset)

task check_unexpected;
  begin
    if (phy.dev_tx_count != seen_tx) begin
      terr("unexpected device packet (no request pending)");
      while (phy.dev_pkt_count < phy.dev_tx_count) tick;
      seen_tx = phy.dev_tx_count;
    end
  end
endtask

// hbuf (phy.hbuf) holds the packet; send it after `gap` bt of idle bus
task host_send(input integer n, input integer gap, input integer kind);
  integer s, e, wf;
  begin
    check_unexpected;
    while (phy.cyc * 8 < phy.wire_free_bt + gap) tick;
    wf = phy.wire_free_bt;
    phy.host_commit(n, s, e);
    // inter-packet delays: back-to-back packets only (longer = idle bus)
    if (kind == K_HHS)               chk(C_H_HSGAP, s - wf);
    else if (s - wf > 1000)          ;
    else if (last_pkt_dev)           chk(C_H_AFTERDEV, s - wf);
    else                             chk(C_H_IPD, s - wf);
    last_pkt_dev = 1'b0;
    stat_pkt(kind, s, e);
    last_host_start = s;
    last_host_end   = e;
    wait_bt(e);
  end
endtask

task send_sof;
  reg [4:0] c;
  integer i;
  begin
    if (win_active) begin
      if (uf_cnt == 0 || uf_data < uf_min) uf_min = uf_data;
      if (uf_cnt == 0 || uf_data > uf_max) uf_max = uf_data;
      uf_sum = uf_sum + uf_data;
      uf_cnt = uf_cnt + 1;
      uf_hist[(uf_data > 16) ? 16 : uf_data] = uf_hist[(uf_data > 16) ? 16 : uf_data] + 1;
    end
    uf_data = 0; uf_nak = 0;
    if (win_active) eof_idle_bt = eof_idle_bt + (next_sof_bt - phy.wire_free_bt);
    if (win_start_uf >= 0 && uframe_idx == win_start_uf) begin
      win_active   = 1'b1;
      win_start_bt = next_sof_bt;
      for (i = 0; i < K_NUM; i = i + 1) busy_bt[i] = 0;
    end else if (win_active && uframe_idx == win_start_uf + win_uframes) begin
      win_active = 1'b0;
      win_end_bt = next_sof_bt;
      win_done   = 1'b1;
    end
    c = crc5(frame_no[10:0]);
    phy.hbuf[0] = {~R_PID_SOF, R_PID_SOF};
    phy.hbuf[1] = frame_no[7:0];
    phy.hbuf[2] = {c, frame_no[10:8]};
    if (phy.wire_free_bt + host_ipd > next_sof_bt) sof_late = sof_late + 1;
    host_send(3, host_ipd, K_SOF);
    if (prev_sof_bt >= 0) chk(C_H_SOF, (last_host_start - prev_sof_bt) / 480.0);
    prev_sof_bt = last_host_start;
    next_sof_bt = next_sof_bt + UFRAME_BT;
    uframe_idx  = uframe_idx + 1;
    if (uframe_idx % 8 == 0) frame_no = frame_no + 1;
  end
endtask

// pass time (SOFs keep going when enabled)
task idle_until(input integer t);
  begin
    while (sof_en && next_sof_bt <= t) begin
      wait_bt(next_sof_bt);
      send_sof;
    end
    wait_bt(t);
  end
endtask

task idle_us(input integer us);
  begin idle_until(phy.cyc * 8 + us * 480); end
endtask

// make sure a transaction of `bits` fits before the next SOF
task reserve(input integer bits);
  begin
    if (sof_en && phy.cyc * 8 + bits + host_ipd > next_sof_bt - eof_margin)
      idle_until(next_sof_bt);
  end
endtask

// --- packets
task send_token(input [3:0] pid, input [6:0] addr, input [3:0] ep);
  reg [10:0] d;
  reg [4:0]  c;
  begin
    d = {ep, addr};
    c = crc5(d);
    phy.hbuf[0] = {~pid, pid};
    phy.hbuf[1] = d[7:0];
    phy.hbuf[2] = {c, d[10:8]};
    host_send(3, host_ipd, K_TOKEN);
    tok_start = last_host_start;
  end
endtask

task send_handshake(input [3:0] pid);
  begin
    phy.hbuf[0] = {~pid, pid};
    host_send(1, host_resp, K_HHS);
  end
endtask

reg [7:0] obuf [0:1023];          // OUT / SETUP payload

task send_data(input tog, input integer n);
  integer i;
  begin
    phy.hbuf[0] = tog ? {~R_PID_DATA1, R_PID_DATA1} : {~R_PID_DATA0, R_PID_DATA0};
    crc16_acc = 16'hffff;
    for (i = 0; i < n; i = i + 1) begin
      phy.hbuf[1 + i] = obuf[i];
      crc16_byte(obuf[i]);
    end
    crc16_acc = ~crc16_acc;
    phy.hbuf[1 + n] = crc16_acc[7:0];
    phy.hbuf[2 + n] = crc16_acc[15:8];
    host_send(n + 3, host_ipd, K_HDATA);
  end
endtask

// --- device packet reception
reg [7:0] rbuf [0:1100];
integer   rlen = 0;
integer   rx_resp = 0;              // response time of the last packet

// got = 0: timeout
task host_recv(output integer got);
  integer deadline;
  begin
    deadline = last_host_end + host_timeout;
    while (phy.dev_tx_count == seen_tx && phy.cyc * 8 <= deadline) tick;
    if (phy.dev_tx_count == seen_tx) begin
      got = 0;
    end else begin
      seen_tx = seen_tx + 1;
      rx_resp = phy.dtx_start_bt - last_host_end;
      if (win_active) resp_win_bt = resp_win_bt + rx_resp;
      if (phy.dtx_start_bt > deadline) terr("device response after the host timeout");
      while (phy.dev_pkt_count < seen_tx) tick;
      rlen = phy.dpkt_len;
      for (got = 0; got < rlen && got <= 1100; got = got + 1) rbuf[got] = phy.dpkt[got];
      stat_pkt((rlen == 1) ? K_DHS : K_DDATA, phy.dpkt_start_bt, phy.dpkt_end_bt);
      last_pkt_dev = 1'b1;
      got = 1;
    end
  end
endtask

function [8*8-1:0] pid_name(input [3:0] pid);
  case (pid)
  R_PID_OUT:   pid_name = "OUT";
  R_PID_IN:    pid_name = "IN";
  R_PID_SOF:   pid_name = "SOF";
  R_PID_SETUP: pid_name = "SETUP";
  R_PID_DATA0: pid_name = "DATA0";
  R_PID_DATA1: pid_name = "DATA1";
  R_PID_ACK:   pid_name = "ACK";
  R_PID_NAK:   pid_name = "NAK";
  R_PID_STALL: pid_name = "STALL";
  R_PID_NYET:  pid_name = "NYET";
  default:     pid_name = "?";
  endcase
endfunction

// --- transactions
localparam R_TIMEOUT = 0, R_ACK = 1, R_NAK = 2, R_STALL = 3, R_DATA = 4, R_BAD = 5, R_NYET = 6, R_NOACK = 7;
reg     drop_ack = 1'b0;           // do not ACK the next DATA (in_txn)
integer rx_tog;                    // toggle of the last DATA received
integer rx_plen;                   // payload length of the last DATA
integer n_timeout = 0, n_nak_total = 0;

task in_txn(input [6:0] addr, input [3:0] ep, input integer maxp, output integer res);
  integer got, i;
  reg [3:0] pid;
  begin
    reserve(wc_bits(3) + 192 + wc_bits(maxp + 3) + host_resp + wc_bits(1));
    send_token(R_PID_IN, addr, ep);
    host_recv(got);
    if (!got) begin
      res = R_TIMEOUT;
      n_timeout = n_timeout + 1;
    end else begin
      pid = rbuf[0][3:0];
      if (rbuf[0][7:4] != ~rbuf[0][3:0]) terr("device PID check bits wrong");
      if (pid == R_PID_DATA0 || pid == R_PID_DATA1) begin
        chk_resp((ep == 0) ? C_IN0_DATA : C_IN_DATA);
        rx_tog  = (pid == R_PID_DATA1);
        rx_plen = rlen - 3;
        crc16_acc = 16'hffff;
        for (i = 1; i < rlen - 2; i = i + 1) crc16_byte(rbuf[i]);
        crc16_acc = ~crc16_acc;
        if (rlen < 3 || crc16_acc != {rbuf[rlen - 1], rbuf[rlen - 2]}) begin
          terr("bad CRC16 in a device DATA packet");
          res = R_BAD;               // no handshake
        end else begin
          if (rx_plen > maxp) terr("device DATA packet longer than the max packet size");
          if (drop_ack) begin
            res = R_NOACK;             // as after a host side CRC error
          end else begin
            send_handshake(R_PID_ACK);
            res = R_DATA;
          end
        end
      end else begin
        if (rlen != 1) terr("device handshake packet with extra bytes");
        if (pid == R_PID_NAK)   chk_resp(C_IN_NAK);
        if (pid == R_PID_STALL) chk_resp(C_IN_STALL);
        if (pid == R_PID_NAK) begin
          res = R_NAK;
          n_nak_total = n_nak_total + 1;
          uf_nak = uf_nak + 1;
        end else if (pid == R_PID_STALL) res = R_STALL;
        else begin
          terr("unexpected PID in response to IN");
          res = R_BAD;
        end
      end
    end
    if (verbose && res != R_NAK)
      $display("[%0d]   IN  %0d.%0d -> %0s len %0d resp %0d bt", phy.cyc, addr, ep,
               got ? pid_name(pid) : "timeout", (res == R_DATA) ? rx_plen : 0, rx_resp);
  end
endtask

// OUT / SETUP transaction with obuf[0..n-1]
task out_txn(input [3:0] tok, input [6:0] addr, input [3:0] ep, input tog, input integer n,
             output integer res);
  integer got;
  reg [3:0] pid;
  begin
    reserve(wc_bits(3) + host_ipd + wc_bits(n + 3) + 192 + wc_bits(1));
    send_token(tok, addr, ep);
    send_data(tog, n);
    host_recv(got);
    if (!got) begin
      res = R_TIMEOUT;
      n_timeout = n_timeout + 1;
    end else begin
      pid = rbuf[0][3:0];
      if (tok == R_PID_SETUP)      chk_resp(C_SETUP_ACK);
      else if (pid == R_PID_ACK)   chk_resp(C_OUT_ACK);
      else if (pid == R_PID_NAK)   chk_resp(C_OUT_NAK);
      else if (pid == R_PID_STALL) chk_resp(C_OUT_STALL);
      else if (pid == R_PID_NYET)  chk_resp(C_OUT_NYET);
      if (rlen != 1 || rbuf[0][7:4] != ~rbuf[0][3:0]) terr("bad device handshake packet");
      res = (pid == R_PID_ACK)   ? R_ACK   :
            (pid == R_PID_NAK)   ? R_NAK   :
            (pid == R_PID_STALL) ? R_STALL :
            (pid == R_PID_NYET)  ? R_NYET  : R_BAD;
      if (res == R_BAD) terr("unexpected PID in response to OUT / SETUP data");
    end
    if (verbose)
      $display("[%0d]   %0s %0d.%0d DATA%0d len %0d -> %0s", phy.cyc, pid_name(tok), addr, ep,
               tog, n, got ? pid_name(pid) : "timeout");
  end
endtask

// --- control transfers on EP0 (max packet 64)
reg [7:0] cbuf [0:1023];

task setup_stage(input [6:0] addr, input [7:0] bm, input [7:0] br, input [15:0] wv,
                 input [15:0] wi, input [15:0] wl);
  integer res, tries;
  begin
    obuf[0] = bm; obuf[1] = br;
    obuf[2] = wv[7:0]; obuf[3] = wv[15:8];
    obuf[4] = wi[7:0]; obuf[5] = wi[15:8];
    obuf[6] = wl[7:0]; obuf[7] = wl[15:8];
    res = R_TIMEOUT;
    for (tries = 0; tries < 3 && res != R_ACK; tries = tries + 1) begin
      out_txn(R_PID_SETUP, addr, 0, 1'b0, 8, res);
      if (res != R_ACK) terr("SETUP not ACKed");
    end
    if (res != R_ACK) fatal("device does not answer SETUP");
  end
endtask

task ctrl_read(input [6:0] addr, input [7:0] bm, input [7:0] br, input [15:0] wv,
               input [15:0] wi, input [15:0] wl, output integer n, output integer stalled);
  integer res, tog, done, tries, i, t_ref;
  begin
    if (verbose) $display("[%0d] control read %02h %02h %04h %04h %0d", phy.cyc, bm, br, wv, wi, wl);
    setup_stage(addr, bm, br, wv, wi, wl);
    t_ref = phy.dpkt_end_bt;               // end of the SETUP ACK
    n = 0; stalled = 0; done = 0; tries = 0; tog = 1;
    while (!done) begin
      in_txn(addr, 0, 64, res);
      tries = tries + 1;
      if (tries > 20000) fatal("control data stage: no data (NAK forever)");
      case (res)
      R_NAK, R_TIMEOUT: ;
      R_STALL: begin stalled = 1; done = 1; end
      R_DATA: begin
        chk((n == 0) ? C_REQ_DATA1 : C_REQ_DATAN, (phy.dpkt_start_bt - t_ref) / 480.0);
        t_ref = last_host_end;             // end of the host ACK
        if (rx_tog != tog) terr("control data stage: wrong data toggle");
        for (i = 0; i < rx_plen; i = i + 1) if (n + i < 1024) cbuf[n + i] = rbuf[1 + i];
        n = n + rx_plen;
        tog = !tog;
        if (rx_plen < 64 || n >= wl) done = 1;
      end
      default: fatal("control data stage failed");
      endcase
    end
    if (n > wl) terr("control read returned more than wLength bytes");
    done = stalled;
    while (!done) begin
      out_txn(R_PID_OUT, addr, 0, 1'b1, 0, res);
      tries = tries + 1;
      if (tries > 20000) fatal("control status stage: no ACK");
      if (res == R_ACK) begin
        chk(C_REQ_STATUS, (phy.dpkt_start_bt - t_ref) / 480.0);
        done = 1;
      end
      else if (res == R_STALL) begin stalled = 1; done = 1; end
    end
  end
endtask

task ctrl_nodata(input [6:0] addr, input [7:0] bm, input [7:0] br, input [15:0] wv,
                 input [15:0] wi, output integer stalled);
  integer res, done, tries, t_ref;
  begin
    if (verbose) $display("[%0d] control no-data %02h %02h %04h %04h", phy.cyc, bm, br, wv, wi);
    setup_stage(addr, bm, br, wv, wi, 16'h0);
    t_ref = phy.dpkt_end_bt;               // end of the SETUP ACK
    stalled = 0; done = 0; tries = 0;
    while (!done) begin
      in_txn(addr, 0, 64, res);
      tries = tries + 1;
      if (tries > 20000) fatal("control status stage: no ZLP");
      if (res == R_STALL) begin stalled = 1; done = 1; end
      else if (res == R_DATA) begin
        chk(C_REQ_NODATA, (phy.dpkt_start_bt - t_ref) / 480.0);
        if (rx_plen != 0 || rx_tog != 1) terr("control status stage: expected a DATA1 ZLP");
        done = 1;
      end
    end
  end
endtask

// --- bus reset with the high speed handshake
integer reset_count = 0;

// times in us from ULPI clock counts
function real cyc_us(input integer c);
  cyc_us = c / 60.0;
endfunction

task bus_reset_hs;
  integer t0, tc, te, tdet, tj3, i, fs0, from_hs;
  begin
    sof_en = 1'b0;
    while (phy.cyc * 8 < phy.wire_free_bt) tick;
    reset_count = reset_count + 1;
    prev_sof_bt = -1;
    from_hs = usb_hs;
    fs0 = phy.fs_wr_cyc;
    phy.host_line = 2'd0;                     // SE0
    // from HS the bus is already SE0 (squelch): the reset starts with the
    // end of the last packet
    t0 = from_hs ? (phy.wire_free_bt + 7) / 8 : phy.cyc;
    // FS idle: SE0 for 2.5 us; HS idle: 3 ms squelch, revert to FS, SE0
    while (!phy.dev_chirp && phy.cyc - t0 < 6 * 60000) tick;
    if (!phy.dev_chirp) fatal("no device chirp K after bus reset (full speed only)");
    tc = phy.chirp_start_cyc;
    if (from_hs) begin
      if (phy.fs_wr_cyc == fs0) fatal("reset from HS: the device did not revert to FS");
      chk(C_WTREV,   cyc_us(phy.fs_wr_cyc - t0));
      chk(C_WTRSTHS, cyc_us(tc - phy.fs_wr_cyc));
      tdet = phy.fs_wr_cyc;
    end else begin
      chk(C_FILTSE0, cyc_us(tc - t0));
      tdet = t0;
    end
    $display("[%0d] host: bus reset %0d (from %0s), device chirp K after %0d us", phy.cyc, reset_count,
             from_hs ? "HS" : "FS", (tc - t0) / 60);
    while (phy.dev_chirp && phy.cyc - tc < 8 * 60000) tick;
    if (phy.dev_chirp) fatal("device chirp K longer than 8 ms");
    te = phy.chirp_end_cyc;
    chk(C_UCH,    cyc_us(te - tc));
    chk(C_UCHEND, cyc_us(te - tdet));
    $display("[%0d] host: device chirp K %0d us", phy.cyc, (te - tc) / 60);
    wait_cyc(600);                            // 10 us (<= 100 us)
    chk(C_H_WTDCH, cyc_us(phy.cyc - te));
    for (i = 0; i < 8; i = i + 1) begin       // host chirp K-J, 50 us each
      phy.host_line = 2'd2; wait_cyc(3000);
      chk(C_H_DCHBIT, cyc_us(3000));
      if (i == 2) tj3 = phy.cyc;
      phy.host_line = 2'd1; wait_cyc(3000);
      chk(C_H_DCHBIT, cyc_us(3000));
    end
    phy.host_line = 2'd0;                     // HS idle (squelch)
    wait_cyc(1200);
    if (!usb_hs || phy.func_reg != 8'h40) fatal("device did not enter high speed");
    chk(C_HSSWITCH, cyc_us(phy.hs_wr_cyc - tj3));
    $display("[%0d] host: device in high speed (Function Control %02h)", phy.cyc, phy.func_reg);
    sof_en      = 1'b1;
    next_sof_bt = phy.cyc * 8 + 8;
  end
endtask

// --- descriptor helpers
reg [15:0] dev_bcd_usb, dev_vid, dev_pid;
integer dev_mps0, dev_iman, dev_iprod, dev_iser;
integer ep_found = 0, ep_mps = 0, ep_attr = 0;

task print_string(input integer n);
  integer i;
  reg [8*64-1:0] s;
  begin
    s = "";
    for (i = 2; i + 1 < n && i < 128; i = i + 2) s = {s[8*63-1:0], cbuf[i]};
    $display("           \"%0s\"", s);
  end
endtask

task enumerate;
  integer n, st, i, total, lang, p;
  begin
    // 1. device descriptor at address 0, 64 bytes asked
    ctrl_read(0, 8'h80, GET_DESCRIPTOR, 16'h0100, 0, 64, n, st);
    if (st || n != 18 || cbuf[0] != 18 || cbuf[1] != 1) fatal("bad device descriptor (64 byte request)");
    dev_mps0 = cbuf[7];
    $display("[%0d] host: device descriptor (addr 0): bMaxPacketSize0 %0d", phy.cyc, dev_mps0);
    if (dev_mps0 != 64) terr("bMaxPacketSize0 must be 64 in high speed");

    // 2. second bus reset (Windows)
    if (!$test$plusargs("no_reset2")) bus_reset_hs;

    // 3. SET_ADDRESS
    ctrl_nodata(0, 8'h00, SET_ADDRESS, DEV_ADDR, 0, st);
    if (st) fatal("SET_ADDRESS stalled");
    // the new address must be in use within the 2 ms recovery interval
    p = last_host_end;                        // end of the status stage ACK
    while (usb_addr != DEV_ADDR && phy.cyc * 8 - p < 2100 * 480) idle_until(phy.cyc * 8 + 8);
    chk(C_SETADDR, (phy.cyc * 8 - p) / 480.0);
    idle_us(50);                              // recovery (spec 2 ms, shortened)
    if (usb_addr != DEV_ADDR) fatal("device address not set");
    $display("[%0d] host: address %0d", phy.cyc, DEV_ADDR);

    // 4. device descriptor
    ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0100, 0, 18, n, st);
    if (st || n != 18) fatal("bad device descriptor");
    dev_bcd_usb = {cbuf[3], cbuf[2]};
    dev_vid     = {cbuf[9], cbuf[8]};
    dev_pid     = {cbuf[11], cbuf[10]};
    dev_iman = cbuf[14]; dev_iprod = cbuf[15]; dev_iser = cbuf[16];
    $display("[%0d] host: device bcdUSB %04h VID %04h PID %04h class %02h configs %0d",
             phy.cyc, dev_bcd_usb, dev_vid, dev_pid, cbuf[4], cbuf[17]);
    if (dev_pid != USDR_PID) terr("idProduct is not USDR_PID");

    // 5. configuration descriptor
    ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0200, 0, 9, n, st);
    if (st || n != 9 || cbuf[1] != 2) fatal("bad configuration descriptor (9 bytes)");
    total = {cbuf[3], cbuf[2]};
    ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0200, 0, total, n, st);
    if (st || n != total) fatal("configuration descriptor: wrong length");
    $display("[%0d] host: configuration %0d bytes, %0d interface(s), bConfigurationValue %0d, bmAttributes %02h, %0d mA",
             phy.cyc, total, cbuf[4], cbuf[5], cbuf[7], cbuf[8] * 2);
    i = 0;
    while (i < total) begin
      if (cbuf[i] < 2) fatal("configuration descriptor: bad bLength");
      if (cbuf[i + 1] == 4)
        $display("           interface %0d alt %0d: %0d endpoint(s), class %02h/%02h/%02h",
                 cbuf[i + 2], cbuf[i + 3], cbuf[i + 4], cbuf[i + 5], cbuf[i + 6], cbuf[i + 7]);
      if (cbuf[i + 1] == 5) begin
        $display("           endpoint %02h: %0s, max packet %0d",
                 cbuf[i + 2], (cbuf[i + 3][1:0] == 2) ? "bulk" : (cbuf[i + 3][1:0] == 3) ? "interrupt" : "isochronous",
                 {cbuf[i + 5][2:0], cbuf[i + 4]});
        if (cbuf[i + 2] == {4'h8, STREAM_EP}) begin
          ep_found = 1;
          ep_attr  = cbuf[i + 3];
          ep_mps   = {cbuf[i + 5][2:0], cbuf[i + 4]};
        end
      end
      i = i + cbuf[i];
    end
    if (!ep_found) fatal("EP 0x83 not in the configuration descriptor");
    if (ep_attr[1:0] != 2 || ep_mps != 512) terr("EP 0x83 must be bulk with 512 byte max packet (HS)");

    // 6. strings
    ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0300, 0, 255, n, st);
    if (st || n < 4) terr("no string descriptor 0");
    else begin
      lang = {cbuf[3], cbuf[2]};
      if (dev_iman) begin
        ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0300 | dev_iman, lang, 255, n, st);
        $display("[%0d] host: iManufacturer", phy.cyc);
        if (st) terr("iManufacturer stalled"); else print_string(n);
      end
      if (dev_iprod) begin
        ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0300 | dev_iprod, lang, 255, n, st);
        $display("[%0d] host: iProduct", phy.cyc);
        if (st) terr("iProduct stalled"); else print_string(n);
      end
      if (dev_iser) begin
        ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0300 | dev_iser, lang, 255, n, st);
        $display("[%0d] host: iSerialNumber", phy.cyc);
        if (st) terr("iSerialNumber stalled"); else print_string(n);
      end
    end

    // Windows probes string 0xEE (MS OS 1.0 descriptor); a STALL is legal
    ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h03ee, 0, 18, n, st);
    $display("[%0d] host: string 0xEE (MS OS descriptor probe): %0s", phy.cyc, st ? "STALL" : "present");

    // 7. device qualifier (a high speed capable device must have one)
    ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0600, 0, 10, n, st);
    if (st) $display("[%0d] host: WARNING: device qualifier descriptor STALLed (required for HS capable devices)", phy.cyc);
    else $display("[%0d] host: device qualifier %0d bytes", phy.cyc, n);

    // 8. BOS (bcdUSB >= 2.01)
    if (dev_bcd_usb >= 16'h0201) begin
      ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0f00, 0, 5, n, st);
      if (st || n != 5) terr("bcdUSB >= 2.01 but no BOS descriptor");
      else begin
        total = {cbuf[3], cbuf[2]};
        ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0f00, 0, total, n, st);
        if (st || n != total) terr("BOS descriptor: wrong length");
        else $display("[%0d] host: BOS %0d bytes, %0d capabilities", phy.cyc, total, cbuf[4]);
      end
    end

    // 9. SET_CONFIGURATION(1)
    ctrl_nodata(DEV_ADDR, 8'h00, SET_CONFIGURATION, 16'h0001, 0, st);
    if (st) fatal("SET_CONFIGURATION stalled");
    idle_us(5);
    if (!usb_configured) fatal("device not configured");
    $display("[%0d] host: configured", phy.cyc);
  end
endtask

// --- bulk IN streaming
integer exp_idx   = 0;            // next payload byte expected
integer exp_fpos  = 0;            // byte position in the source frame
integer stream_tog = 0;
integer data_err_prints = 0;
integer s_pkts = 0, s_bytes = 0, s_naks = 0, s_short = 0;     // window
integer t_pkts = 0, t_bytes = 0;                               // total
integer txn_sum = 0, txn_cnt = 0;    // IN token start -> ACK end, DATA txns in window

integer ack_drop_n = 0, n_data_resp = 0, n_ack_dropped = 0;

task stream_in_once;
  integer res, i, exp_len, ts;
  reg [7:0] eb;
  reg [31:0] w;
  begin
    drop_ack = (ack_drop_n > 0) && ((n_data_resp + 1) % ack_drop_n == 0);
    in_txn(DEV_ADDR, STREAM_EP, ep_mps, res);
    drop_ack = 1'b0;
    if (res == R_DATA || res == R_NOACK) n_data_resp = n_data_resp + 1;
    case (res)
    R_NOACK: n_ack_dropped = n_ack_dropped + 1;   // the device must send it again
    R_DATA: begin
      if (rx_tog != stream_tog) terr("bulk IN: wrong data toggle (repeated or lost packet)");
      stream_tog = !rx_tog;
      exp_len = frame_bytes - exp_fpos;
      if (exp_len > ep_mps) exp_len = ep_mps;
      if (rx_plen != exp_len) begin
        terr("bulk IN: unexpected packet length");
        $display("           got %0d, expected %0d (frame position %0d)", rx_plen, exp_len, exp_fpos);
      end
      for (i = 0; i < rx_plen; i = i + 1) begin
        w  = exp_idx >> 2;
        eb = w >> (8 * (exp_idx & 3));
        if (rbuf[1 + i] !== eb) begin
          if (data_err_prints < 10)
            $display("[%0d] TB ERROR: payload byte %0d: got %02h, expected %02h", phy.cyc, exp_idx, rbuf[1 + i], eb);
          data_err_prints = data_err_prints + 1;
          errors = errors + 1;
        end
        exp_idx = exp_idx + 1;
      end
      exp_fpos = exp_fpos + rx_plen;
      if (exp_fpos >= frame_bytes) exp_fpos = 0;
      t_pkts = t_pkts + 1; t_bytes = t_bytes + rx_plen;
      uf_data = uf_data + 1;
      if (win_active) begin
        s_pkts = s_pkts + 1; s_bytes = s_bytes + rx_plen;
        if (rx_plen < ep_mps) s_short = s_short + 1;
        txn_sum = txn_sum + (last_host_end - tok_start);
        txn_cnt = txn_cnt + 1;
      end
    end
    R_NAK: if (win_active) s_naks = s_naks + 1;
    R_TIMEOUT: terr("bulk IN: device did not respond");
    R_STALL:   terr("bulk IN: endpoint STALLed");
    default:   terr("bulk IN: bad response");
    endcase
  end
endtask

// ---------------------------------------------------------------- report
integer reported = 0;
task report;
  integer i, win, busy, tot;
  real us, mbps;
  begin
    if (!reported) begin
      reported = 1;
      win = win_end_bt - win_start_bt;
      report_timing;
      $display("");
      $display("==================== USB 2.0 HS bulk IN, EP 0x83, stream s_axis_usbtx ====================");
      $display("host timing: IPD %0d bt, ACK gap %0d bt, timeout %0d bt, EOF margin %0d bt, budget %0s; PHY RX %0d / %0d, TX %0d cycles",
               host_ipd, host_resp, host_timeout, eof_margin, budget_stuff ? "worst case stuffing" : "no stuffing",
               phy.rx_lat_cyc, phy.rx_end_cyc, phy.tx_start_cyc);
      $display("source: tlast every %0d bytes, clk %0.1f MHz", frame_bytes, 500.0 / pclk_half);
      if (win > 0) begin
        us   = win / 480.0;
        mbps = s_bytes / us;              // bytes / us = MB/s
        busy = 0;
        for (i = 0; i < K_NUM; i = i + 1) busy = busy + busy_bt[i];
        $display("window: %0d microframes (%0.1f us)", uf_cnt, us);
        $display("payload: %0d bytes in %0d DATA packets (%0d short), %0d NAKs", s_bytes, s_pkts, s_short, s_naks);
        $display("throughput: %0.3f MB/s = %0.1f %% of 53.248 MB/s (13 x 512 B per microframe, USB 2.0 max), %0.1f %% of 60 MB/s raw",
                 mbps, 100.0 * mbps / 53.248, 100.0 * mbps / 60.0);
        $display("DATA packets per microframe: min %0d avg %0.2f max %0d", uf_min, 1.0 * uf_sum / uf_cnt, uf_max);
        for (i = 0; i <= 16; i = i + 1)
          if (uf_hist[i]) $display("    %2d packets: %0d microframes", i, uf_hist[i]);
        $display("bus busy %0.1f %% (SYNC..EOP of all packets):", 100.0 * busy / win);
        $display("    SOF                 %5.1f %%", 100.0 * busy_bt[K_SOF] / win);
        $display("    host tokens         %5.1f %%", 100.0 * busy_bt[K_TOKEN] / win);
        $display("    host DATA           %5.1f %%", 100.0 * busy_bt[K_HDATA] / win);
        $display("    host handshakes     %5.1f %%", 100.0 * busy_bt[K_HHS] / win);
        $display("    device DATA         %5.1f %%  (payload alone %0.1f %%)", 100.0 * busy_bt[K_DDATA] / win, 100.0 * s_bytes * 8 / win);
        $display("    device handshakes   %5.1f %%", 100.0 * busy_bt[K_DHS] / win);
        $display("    idle                %5.1f %%", 100.0 * (win - busy) / win);
        $display("      end of microframe %5.1f %%  (no room for one more transaction)", 100.0 * eof_idle_bt / win);
        $display("      device response   %5.1f %%  (host EOP -> device SYNC)", 100.0 * resp_win_bt / win);
        $display("      host gaps         %5.1f %%  (IPD before tokens / SOF, ACK gap)", 100.0 * (win - busy - eof_idle_bt - resp_win_bt) / win);
        if (txn_cnt) $display("IN transaction with data (token start .. ACK end): avg %0.1f bt", 1.0 * txn_sum / txn_cnt);
        $display("source: tready %0.1f %% of clk cycles, %0.3f MB/s accepted",
                 src_cycles ? 100.0 * src_rdy_cycles / src_cycles : 0.0, 4.0 * src_win_beats / us);
      end
      $display("timeouts: %0d, late SOFs: %0d, host packets delayed by the PHY: %0d",
               n_timeout, sof_late, phy.host_rx_delayed);
      $display("total: %0d DATA packets, %0d bytes checked, %0d NAKs, bus resets %0d",
               t_pkts, t_bytes, n_nak_total, reset_count);
      if (n_ack_dropped || n_ctrl_stream || src_rate < 100)
        $display("stress: %0d DATA not ACKed (resent), %0d control reads while streaming, source rate %0d %%",
                 n_ack_dropped, n_ctrl_stream, src_rate);
      tot = errors + phy.errors;
      $display("errors: %0d (testbench %0d, PHY %0d)", tot, errors, phy.errors);
      $display("============================================================================================");
    end
  end
endtask

// ---------------------------------------------------------------- main
integer p, st;
integer ctrl_every = 0, next_ctrl = 0, n_ctrl_stream = 0;
reg [8*16-1:0]  dump_mode;
reg [8*256-1:0] dump_file;
initial begin
  for (p = 0; p < K_NUM; p = p + 1) busy_bt[p] = 0;
  for (p = 0; p <= 16; p = p + 1) uf_hist[p] = 0;

  if ($value$plusargs("uframes=%d", win_uframes)) ;
  if ($value$plusargs("warm=%d", warm_uframes)) ;
  if ($value$plusargs("frame=%d", frame_bytes)) ;
  if ($value$plusargs("host_ipd=%d", host_ipd)) ;
  if ($value$plusargs("host_resp=%d", host_resp)) ;
  if ($value$plusargs("host_timeout=%d", host_timeout)) ;
  if ($value$plusargs("eof_margin=%d", eof_margin)) ;
  if ($value$plusargs("squelch_in_rx=%d", p)) phy.ls_squelch_in_rx = p;
  if ($value$plusargs("pclk_mhz=%d", p)) pclk_half = 500.0 / p;
  if ($test$plusargs("verbose")) verbose = 1;
  if ($test$plusargs("budget_nostuff")) budget_stuff = 0;
  if ($value$plusargs("ack_drop=%d", ack_drop_n)) ;
  if ($value$plusargs("src_rate=%d", src_rate)) ;
  if ($value$plusargs("ctrl_every=%d", ctrl_every)) ;
  if (frame_bytes < 4 || frame_bytes % 4) begin
    $display("+frame must be a multiple of 4");
    $finish;
  end
  // waveform dump: +dump=all (whole run) or +dump=stream (from the start of
  // streaming), file +dumpfile=NAME (tb_usb2_core.vcd); +vcd = +dump=all.
  // The format follows the vvp option (-vcd default, -fst, -lxt2).
  dump_mode = "";
  if ($value$plusargs("dump=%s", dump_mode)) ;
  else if ($test$plusargs("vcd")) dump_mode = "all";
  if (!$value$plusargs("dumpfile=%s", dump_file)) dump_file = "tb_usb2_core.vcd";
  if (dump_mode == "all" || dump_mode == "stream") begin
    // +enum_only (formal snapshot): dump from 1 ns, after the memory models
    // ran their initial blocks (no x at time 0 for the yosys replay)
    if ($test$plusargs("enum_only")) #1;
    $dumpfile(dump_file);
    $dumpvars(0, tb_usb2_core);
    if (dump_mode == "stream") $dumpoff;
    $display("waveform dump (%0s): %0s", dump_mode, dump_file);
  end else if (dump_mode != "") begin
    $display("+dump must be all or stream");
    $finish;
  end

  // power on
  wait_cyc(10);
  chk_init;                                 // after the PHY read its plusargs
  phy_rst = 1'b0;
  wait_cyc(20);
  prst = 1'b0;
  // link initializes the PHY: wait for FS idle (Function Control 45h)
  while (phy.func_reg != 8'h45 && phy.cyc < 20000) tick;
  if (phy.func_reg != 8'h45) fatal("link did not initialize the PHY");
  $display("[%0d] host: PHY initialized", phy.cyc);
  // attach (device pull-up on D+: J), debounce shortened to 20 us
  phy.attached  = 1'b1;
  phy.host_line = 2'd1;
  wait_cyc(1200);

  bus_reset_hs;
  idle_us(20);
  enumerate;

  // +enum_only: stop on an idle bus 2 us after the next SOF (snapshot of
  // the configured device for sym/usb2_ulpi_usbeps/formal)
  if ($test$plusargs("enum_only")) begin
    idle_until(next_sof_bt);
    idle_us(2);
    $display("ENUM_ONLY_DONE time_ps=%0.0f cyc=%0d addr=%0h", $realtime * 1000.0, phy.cyc, usb_addr);
    if (errors + phy.errors == 0) $display("PASS tb_usb2_core");
    else $display("FAIL tb_usb2_core");
    $finish;
  end

  // streaming
  $display("[%0d] host: streaming EP 0x83", phy.cyc);
  if (dump_mode == "stream") $dumpon;
  src_en       = 1'b1;
  win_start_uf = uframe_idx + warm_uframes;
  next_ctrl = ctrl_every;
  while (!win_done) begin
    stream_in_once;
    if (ctrl_every > 0 && t_pkts >= next_ctrl) begin
      // control transfer between bulk transactions (EP0 IN uses the same
      // read path of usb2_tran_if)
      ctrl_read(DEV_ADDR, 8'h80, GET_DESCRIPTOR, 16'h0100, 0, 18, p, st);
      if (st || p != 18 || cbuf[0] != 18 || {cbuf[11], cbuf[10]} != dev_pid)
        terr("device descriptor read during streaming is wrong");
      n_ctrl_stream = n_ctrl_stream + 1;
      next_ctrl = next_ctrl + ctrl_every;
    end
  end

  report;
  if (errors + phy.errors == 0 && s_pkts > 0) $display("PASS tb_usb2_core");
  else $display("FAIL tb_usb2_core");
  $finish;
end

// watchdog: 100 ms of simulated time
initial begin
  #(100_000_000);
  fatal("watchdog timeout");
end

endmodule
