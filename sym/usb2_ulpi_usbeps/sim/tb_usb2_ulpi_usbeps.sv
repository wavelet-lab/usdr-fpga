// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
//
// usb2_ulpi_usbeps data path testbench: bulk EP1 / EP3, both directions,
// 512 byte max packets, user AXI-S on clk asynchronous to the 60 MHz ULPI
// phy_clk. Checks that every byte moves exactly once, in order, with the
// right packet / frame boundaries.
//
//   ULPI PHY + HS wire model : sym/usb2_core/ulpi_hs_phy.sv
//   BRAM / ram_sxp / VIO     : sym/usb2_core/sim_models.v
//   USB host model           : this file
//
// DUT configuration as in usb2_core: AUX_BUS_RX = AUX_BUS_TX = 3, default
// stream map (stream k <-> EP k+1), PUSH_ZERO_DP = 0. Tested streams:
//   s = 0: DUT stream 0 <-> EP1 (OUT ring 576 B, IN ring 576 B)
//   s = 1: DUT stream 2 <-> EP3 (OUT ring 1280 B, IN ring 1280 B)
// DUT stream 1 (EP2 IN) is idle; its OUT sink must never see data.
//
// Sequence: PHY init, attach, bus reset with the HS chirp handshake,
// SET_ADDRESS, GET_DESCRIPTOR(configuration) (EP 01 / 81 / 03 / 83 must be
// bulk, 512 B), SET_CONFIGURATION(1), then traffic until all data has moved,
// then drain and final checks. SOFs every 125 us throughout.
//
// Traffic (all randomized from +seed):
//   OUT (host -> sink): transfers of +len_mode lengths, cut into 512 B
//     packets + a short remainder; after a transfer that is a multiple of
//     512 B the host sometimes sends a ZLP (dropped by the DUT,
//     PUSH_ZERO_DP = 0). DATA0/1 per endpoint. After NAK / NYET the host
//     PINGs (or retries the OUT directly); +ping_pct: PING at other times too.
//   IN (source -> host): frames of +len_mode lengths; the DUT cuts each frame
//     into 512 B packets + a short packet (no ZLP after a multiple of 512).
//   The host picks the next transaction (IN / OUT, EP1 / EP3, sometimes a
//   GET_DESCRIPTOR on EP0) at random, with random idle gaps.
//   Error injection, traffic phase only (control transfers included):
//   +err_pct: IN DATA "lost" (host discards it, no ACK: the device must
//     resend), IN ACK lost (accepted, no ACK sent) or IN ACK corrupted (one
//     PID bit flipped): the device must resend with the old toggle and the
//     same bytes; OUT ACK lost (the host ignores it and resends the packet
//     with the same toggle: the DUT must ACK and drop it).
//   +fuzz_pct: OUT / SETUP DATA with a bad CRC16 or bad PID check bits: the
//     DUT must not answer and must not take the data.
//   +tok_pct: IN / OUT / PING / SETUP tokens with a bad CRC5, another device
//     address (good CRC5) or bad PID check bits = a token the device missed:
//     no answer to IN / PING; for OUT / SETUP the DATA that follows arrives
//     without a token and must be ignored (no handshake, not delivered).
//     SOFs with a bad CRC5 (ignored). The host retries every one of them.
//   +rxerr_pct: the PHY reports RxError (RXCMD RxEvent = 11) for a host
//     token, OUT / SETUP DATA, ACK or SOF, before a random byte or after the
//     last one (EOP error), with the rest of the packet intact, garbled or
//     dropped (ulpi_hs_phy.sv). The device must treat the packet as not
//     received: no answer to a token / DATA, the data not taken, an ACK not
//     taken (the IN packet is sent again with the old toggle).
//   Sources: valid in +src_rate % of the clk cycles (also inside frames).
//   Sinks: ready in +snk_rate % of the cycles, busy in +busy_pct %.
//
// Checks (error = FAIL):
//   OUT: every sink frame equals the next non-zero OUT packet the host sent
//     to that endpoint (bytes, length); keep = f on non-last beats, 1/3/7/f
//     on the last beat; valid / data / last / keep stable until ready; at
//     most one stream valid; nothing on stream 1; no byte that was not sent;
//     at the end every ACKed byte has arrived, nothing more.
//   IN: every accepted DATA packet has a good CRC16, the expected toggle,
//     length = min(512, rest of the source frame) and the source bytes; a
//     repeated toggle (after a lost ACK) carries the same packet; at the end
//     the host has every source byte.
//   Protocol: device response 8..192 bt after the host EOP, no device packet
//     without a request, no STALL / unexpected PIDs, no answer to any
//     corrupted host packet; PHY model checks (ulpi_hs_phy errors).
//   +inj_cover: every kind of corrupted packet was sent at least once
//     (kinds whose rate is 0 excluded: tokens / SOF +tok_pct, OUT / SETUP
//     DATA +fuzz_pct, IN ACK +err_pct, RxError +rxerr_pct).
//
// Plusargs (defaults in brackets):
//   +seed=N (1)  +pclk_khz=F (125000)  +bytes=N per direction and endpoint
//   (49152)  +len_mode=M (0: mixed around 512, 1: multiples of 512 only,
//   2: 1..64, 3: uniform 1..2048)  +src_rate=P (80)  +snk_rate=P (80)
//   +busy_pct=P (10)  +err_pct=P (4)  +fuzz_pct=P (2)  +tok_pct=P (2)
//   +ctrl_pct=P (1)  +ping_pct=P PING before an OUT without a NAK (3)
//   +rxerr_pct=P (0)  +inj_cover
//   +host_gap=BT max idle gap between transactions (300)  +verbose
//   +dump=all +dumpfile=NAME  +timeout_ms=N (400 simulated)
`timescale 1ns/1ps

module tb_usb2_ulpi_usbeps #(
    parameter RX_HOLD_LAST = 1   // usb2_phy_chirp RX_HOLD_LAST (run_iverilog.sh: RX_HOLD_LAST=0 env)
);

`include "usb_enums.vh"

localparam [6:0] DEV_ADDR  = 7'h2a;
localparam       MPS       = 512;
localparam       UFRAME_BT = 60000;
localparam       NS        = 2;          // tested streams
localparam       MAXB      = 1 << 18;    // bytes per stream and direction
localparam       MAXF      = 1 << 14;    // frames / packets per stream

// ---------------------------------------------------------------- clocks
reg  phy_clk = 1'b0;
reg  pclk    = 1'b0;
real pclk_half = 4.0;
real pclk_phase = 0.0;
always #(8.33333) phy_clk = ~phy_clk;     // 60 MHz ULPI clock
initial begin
  #1;                                     // after the plusargs are read
  #(pclk_phase);
  forever #(pclk_half) pclk = ~pclk;
end

reg  phy_rst = 1'b1;
reg  prst    = 1'b1;

// ---------------------------------------------------------------- random
reg [31:0] rs_h = 1, rs_c = 7;            // xorshift32 state: host (phy_clk) / user side (clk)
function integer rnd_h(input integer n);  // 0..n-1
  begin
    rs_h = rs_h ^ (rs_h << 13); rs_h = rs_h ^ (rs_h >> 17); rs_h = rs_h ^ (rs_h << 5);
    rnd_h = ((rs_h & 32'h7fffffff) % n);
  end
endfunction
function integer rnd_c(input integer n);
  begin
    rs_c = rs_c ^ (rs_c << 13); rs_c = rs_c ^ (rs_c >> 17); rs_c = rs_c ^ (rs_c << 5);
    rnd_c = ((rs_c & 32'h7fffffff) % n);
  end
endfunction
// payload byte streams: one generator per stream and direction
reg [31:0] rs_d [0:2*NS-1];
function [7:0] data_byte(input integer g);
  reg [31:0] x;
  begin
    x = rs_d[g];
    x = x ^ (x << 13); x = x ^ (x >> 17); x = x ^ (x << 5);
    rs_d[g] = x;
    data_byte = x[15:8];
  end
endfunction

integer len_mode = 0;
function integer pick_len(input integer which);   // which: 0 host, 1 clk side
  integer r, v;
  begin
    r = which ? rnd_c(1000) : rnd_h(1000);
    case (len_mode)
    1: v = MPS * (1 + r % 4);
    2: v = 1 + r % 64;
    3: v = 1 + r % 2048;
    default:
      case (r % 12)
      0:       v = 512;
      1:       v = 1024;
      2:       v = 511;
      3:       v = 513;
      4:       v = 1 + (r / 12) % 4;
      5:       v = 1536 + 512 * ((r / 12) % 2);
      6:       v = 1023 + (r / 12) % 3;
      default: v = 1 + (which ? rnd_c(2048) : rnd_h(2048));
      endcase
    endcase
    pick_len = v;
  end
endfunction

// ---------------------------------------------------------------- DUT
wire [7:0] phy_do, phy_di;
wire       phy_doe, phy_dir, phy_nxt, phy_stp;

// IN sources (clk): s = 0 -> DUT stream 0, s = 1 -> DUT stream 2
reg  [NS-1:0] sv = 0, sl = 0;
reg  [31:0]   sd [0:NS-1];
reg  [3:0]    sk [0:NS-1];
wire [2:0]    rx_ready;
wire [NS-1:0] srdy = {rx_ready[2], rx_ready[0]};

// OUT sinks (clk)
reg  [2:0]    kr = 3'b010, kb = 3'b000;   // stream 1: ready, never busy
wire [2:0]    tx_valid;
wire          tx_last;
wire [31:0]   tx_data;
wire [3:0]    tx_keep;
wire          usb_bus_reset;

usb2_ulpi_usbeps #(
    .AUX_BUS_RX(3),
    .AUX_BUS_TX(3),
    .USDR_PID(16'hdea9),
    .ULTRA_SCALE(0),
    .RX_HOLD_LAST(RX_HOLD_LAST)
) dut (
    .phy_rst(phy_rst),
    .phy_clk(phy_clk),
    .phy_do(phy_do),
    .phy_di(phy_di),
    .phy_doe(phy_doe),
    .phy_dir(phy_dir),
    .phy_nxt(phy_nxt),
    .phy_stp(phy_stp),
    .cfg_usb2_en(1'b1),
    .usb2_stat(),
    .usb2_stat2(),
    .usb_bus_reset(usb_bus_reset),
    .clk(pclk),
    .rst(prst),
    .sn_axis_endpoint_rx_valid({sv[1], 1'b0, sv[0]}),
    .sn_axis_endpoint_rx_ready(rx_ready),
    .sn_axis_endpoint_rx_last({sl[1], 1'b0, sl[0]}),
    .sn_axis_endpoint_rx_data({sd[1], 32'h0, sd[0]}),
    .sn_axis_endpoint_rx_keep({sk[1], 4'h0, sk[0]}),
    .sn_axis_endpoint_rx_stall(3'b000),
    .mn_axis_endpoint_tx_busy(kb),
    .mn_axis_endpoint_tx_valid(tx_valid),
    .mn_axis_endpoint_tx_ready(kr),
    .m_axis_endpoint_tx_last(tx_last),
    .m_axis_endpoint_tx_data(tx_data),
    .m_axis_endpoint_tx_keep(tx_keep)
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

wire       usb_hs         = dut.cfg_usb_highspeed;
wire       usb_configured = dut.usb_configured;
wire [6:0] usb_addr       = dut.self_usb_addr;

// ---------------------------------------------------------------- errors
integer errors = 0, err_prints = 0;
integer verbose = 0;
integer seed = 1;
reg [6:0] cur_addr = 7'd0;                // device address used by the host
task terr(input [8*100-1:0] msg);
  begin
    errors = errors + 1;
    err_prints = err_prints + 1;
    if (err_prints <= 40) $display("[%0d] TB ERROR: %0s", phy.cyc, msg);
  end
endtask

// ---------------------------------------------------------------- parameters
integer bytes_target = 49152;
integer src_rate = 80, snk_rate = 80, busy_pct = 10;
integer err_pct = 4, fuzz_pct = 2, ctrl_pct = 1, host_gap = 300, tok_pct = 2, ping_pct = 3, rxerr_pct = 0;
reg     traffic_on = 1'b0;                // clk side starts with the traffic
reg     inj_on = 1'b0;                    // corrupted packets (traffic phase only)

// corrupted host packets: inj_cnt[type * 5 + kind]
localparam J_IN = 0, J_OUT = 1, J_PING = 2, J_SETUP = 3, J_ODATA = 4, J_SDATA = 5, J_ACK = 6, J_SOF = 7, J_NUM = 8;
localparam K_CRC = 1, K_ADDR = 2, K_PID = 3;   // bad CRC5 / CRC16, other address, PID check bits
localparam K_RXE = 4;                          // PHY reports RxError (see ulpi_hs_phy.sv)
integer inj_cnt [0:5 * J_NUM-1];
integer last_inj = 0;                     // the last transaction had a corrupted host packet
integer rxe_mode_cnt [0:2];               // RxError: bytes kept / garbage / truncated
integer rxe_end_cnt = 0;                  // RxError after the last byte (EOP error)

// the PHY reports RxError for the next host packet of n bytes
task set_rxerr(input integer n);
  begin
    phy.next_rxerr_pos  = rnd_h(n + 1);
    phy.next_rxerr_mode = rnd_h(3);
    rxe_mode_cnt[phy.next_rxerr_mode] = rxe_mode_cnt[phy.next_rxerr_mode] + 1;
    if (phy.next_rxerr_pos == n) rxe_end_cnt = rxe_end_cnt + 1;
  end
endtask

// ================================================================= IN sources
// in_bytes: every byte the DUT accepted, in order; in_fend: cumulative byte
// position of each frame end
reg  [7:0] in_bytes [0:NS*MAXB-1];
integer    in_fend  [0:NS*MAXF-1];
integer    in_pos   [0:NS-1];             // bytes accepted by the DUT
integer    in_nf    [0:NS-1];             // frames completed
integer    src_asg  [0:NS-1];             // bytes assigned to frames
integer    src_left [0:NS-1];             // bytes left in the current frame
integer    src_frames512 [0:NS-1];        // frames that are a multiple of 512

always @(posedge pclk) begin : src_proc
  integer s, k, nb, L;
  reg [31:0] d;
  for (s = 0; s < NS; s = s + 1) begin
    if (sv[s] && srdy[s]) begin
      nb = sk[s][3] ? 4 : sk[s][2] ? 3 : sk[s][1] ? 2 : 1;
      if (sl[s] == 1'b0 && sk[s] != 4'hf) terr("source model: keep != f on a non-last beat");
      for (k = 0; k < nb; k = k + 1) in_bytes[s * MAXB + in_pos[s] + k] = sd[s][8 * k +: 8];
      in_pos[s] = in_pos[s] + nb;
      if (sl[s] && in_nf[s] >= MAXF) fatal("too many IN frames for MAXF");
      if (sl[s]) begin
        in_fend[s * MAXF + in_nf[s]] = in_pos[s];
        in_nf[s] = in_nf[s] + 1;
      end
    end
    if (!sv[s] || srdy[s]) begin
      if (traffic_on && src_left[s] == 0 && src_asg[s] < bytes_target) begin
        L = pick_len(1);
        if (L > bytes_target - src_asg[s]) L = bytes_target - src_asg[s];
        if (L % MPS == 0) src_frames512[s] = src_frames512[s] + 1;
        src_left[s] = L;
        src_asg[s]  = src_asg[s] + L;
      end
      if (src_left[s] > 0 && rnd_c(100) < src_rate) begin
        nb = (src_left[s] >= 4) ? 4 : src_left[s];
        d = 32'h0;
        for (k = 0; k < nb; k = k + 1) d[8 * k +: 8] = data_byte(2 * s + 1);
        for (k = nb; k < 4; k = k + 1) d[8 * k +: 8] = rnd_c(256);   // junk in unused lanes
        src_left[s] = src_left[s] - nb;
        sv[s] <= 1'b1;
        sd[s] <= d;
        sk[s] <= (nb == 4) ? 4'hf : (nb == 3) ? 4'h7 : (nb == 2) ? 4'h3 : 4'h1;
        sl[s] <= (src_left[s] == 0);
      end else begin
        sv[s] <= 1'b0;
      end
    end
  end
end

// ================================================================= OUT sinks
// out_bytes: the bytes of every OUT packet the host generated, in order;
// out_plen: lengths of the non-zero packets
reg  [7:0] out_bytes [0:NS*MAXB-1];
integer    out_plen  [0:NS*MAXF-1];
integer    out_gen   [0:NS-1];            // bytes generated by the host
integer    out_npk   [0:NS-1];            // non-zero packets generated
integer    out_acked [0:NS-1];            // bytes of ACKed packets
integer    snk_pos   [0:NS-1];            // bytes received by the sink
integer    snk_k     [0:NS-1];            // frames received
integer    snk_flen  [0:NS-1];            // bytes in the current frame
integer    snk_beats = 0, snk_stall_cyc = 0;
reg  [2:0]  pv = 0, pr = 0;               // previous edge: valid / ready
reg         pl;
reg  [31:0] pd;
reg  [3:0]  pk;

function integer sidx(input integer dut_stream);
  sidx = (dut_stream == 0) ? 0 : (dut_stream == 2) ? 1 : -1;
endfunction

always @(posedge pclk) begin : snk_proc
  integer j, s, k, nb, base;
  if (!prst) begin
    // AXI-S rules
    if ((tx_valid & (tx_valid - 3'd1)) != 0) terr("OUT: more than one sink stream valid");
    if (tx_valid[1]) terr("OUT: data on stream 1 (EP2 OUT is not configured)");
    for (j = 0; j < 3; j = j + 1)
      if (pv[j] && !pr[j]) begin
        if (!tx_valid[j]) terr("OUT: valid dropped without ready");
        else if (tx_data !== pd || tx_last !== pl || tx_keep !== pk)
          terr("OUT: data / last / keep changed while valid and not ready");
      end
    pv = tx_valid; pr = kr; pd = tx_data; pl = tx_last; pk = tx_keep;
    // beats
    for (j = 0; j < 3; j = j + 1) if (tx_valid[j] && kr[j] && j != 1) begin
      s = sidx(j);
      snk_beats = snk_beats + 1;
      if (!tx_last && tx_keep != 4'hf) terr("OUT: keep != f on a non-last beat");
      if (tx_last && tx_keep != 4'h1 && tx_keep != 4'h3 && tx_keep != 4'h7 && tx_keep != 4'hf)
        terr("OUT: bad keep on the last beat");
      nb = tx_keep[3] ? 4 : tx_keep[2] ? 3 : tx_keep[1] ? 2 : tx_keep[0] ? 1 : 0;
      base = s * MAXB;
      for (k = 0; k < nb; k = k + 1) begin
        if (snk_pos[s] >= out_gen[s]) begin
          terr("OUT: sink got a byte the host never sent");
        end else if (tx_data[8 * k +: 8] !== out_bytes[base + snk_pos[s]]) begin
          terr("OUT: sink data mismatch");
          if (err_prints <= 40)
            $display("           EP%0d byte %0d (frame %0d offset %0d): got %02h expected %02h",
                     s ? 3 : 1, snk_pos[s], snk_k[s], snk_flen[s], tx_data[8 * k +: 8], out_bytes[base + snk_pos[s]]);
        end
        snk_pos[s]  = snk_pos[s] + 1;
        snk_flen[s] = snk_flen[s] + 1;
      end
      if (snk_k[s] < out_npk[s] && snk_flen[s] > out_plen[s * MAXF + snk_k[s]] && snk_flen[s] - nb <= out_plen[s * MAXF + snk_k[s]])
        terr("OUT: sink frame longer than its USB packet");
      if (tx_last) begin
        if (snk_k[s] >= out_npk[s]) terr("OUT: sink frame without a USB packet");
        else if (snk_flen[s] != out_plen[s * MAXF + snk_k[s]]) begin
          terr("OUT: sink frame length != USB packet length");
          if (err_prints <= 40)
            $display("           EP%0d frame %0d: %0d bytes, packet %0d bytes", s ? 3 : 1, snk_k[s],
                     snk_flen[s], out_plen[s * MAXF + snk_k[s]]);
        end
        snk_k[s]    = snk_k[s] + 1;
        snk_flen[s] = 0;
      end
    end
    if ((tx_valid & ~kr) != 0) snk_stall_cyc = snk_stall_cyc + 1;
    // next ready / busy (stream 1 stays ready, not busy)
    kr <= {rnd_c(100) < snk_rate, 1'b1, rnd_c(100) < snk_rate};
    kb <= {rnd_c(100) < busy_pct, 1'b0, rnd_c(100) < busy_pct};
  end
end

// ================================================================= host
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

function integer wc_bits(input integer n);      // worst case stuffing
  wc_bits = 32 + (n * 8 * 7 + 5) / 6 + 8;
endfunction

// device response time (host EOP end -> device SYNC start), 7.1.18.2
integer resp_min = 1 << 30, resp_max = 0, resp_cnt = 0, resp_bad = 0;
task chk_resp(input integer v);
  begin
    resp_cnt = resp_cnt + 1;
    if (v < resp_min) resp_min = v;
    if (v > resp_max) resp_max = v;
    if (v < 8 || v > 192) begin
      resp_bad = resp_bad + 1;
      terr("device response time outside 8..192 bt");
    end
  end
endtask

// --- SOF scheduling
reg     sof_en = 1'b0;
integer next_sof_bt = 0, frame_no = 0, uframe_idx = 0;
integer host_ipd = 88, host_resp = 88, host_timeout = 816;
integer seen_tx = 0, last_host_end = 0, last_host_start = 0;

task check_unexpected;
  begin
    if (phy.dev_tx_count != seen_tx) begin
      terr("unexpected device packet (no request pending)");
      while (phy.dev_pkt_count < phy.dev_tx_count) tick;
      seen_tx = phy.dev_tx_count;
    end
  end
endtask

task host_send(input integer n, input integer gap);
  integer s, e;
  begin
    check_unexpected;
    while (phy.cyc * 8 < phy.wire_free_bt + gap) tick;
    phy.host_commit(n, s, e);
    last_host_start = s;
    last_host_end   = e;
    wait_bt(e);
  end
endtask

task send_sof;
  reg [4:0] c;
  begin
    c = crc5(frame_no[10:0]);
    phy.hbuf[0] = {~R_PID_SOF, R_PID_SOF};
    phy.hbuf[1] = frame_no[7:0];
    phy.hbuf[2] = {c, frame_no[10:8]};
    if (inj_on && rnd_h(100) < tok_pct) begin        // the device must ignore it
      inj_cnt[J_SOF * 5 + K_CRC] = inj_cnt[J_SOF * 5 + K_CRC] + 1;
      phy.hbuf[2] = phy.hbuf[2] ^ (8'd8 << rnd_h(5));
    end else if (inj_on && rxerr_pct > 0 && rnd_h(100) < rxerr_pct) begin
      inj_cnt[J_SOF * 5 + K_RXE] = inj_cnt[J_SOF * 5 + K_RXE] + 1;
      set_rxerr(3);
    end
    host_send(3, host_ipd);
    next_sof_bt = next_sof_bt + UFRAME_BT;
    uframe_idx  = uframe_idx + 1;
    if (uframe_idx % 8 == 0) frame_no = frame_no + 1;
  end
endtask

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

task reserve(input integer bits);
  begin
    if (sof_en && phy.cyc * 8 + bits + host_ipd > next_sof_bt)
      idle_until(next_sof_bt);
  end
endtask

// --- packets
// kind: 0 good, K_CRC bad CRC5, K_ADDR another device address (good CRC5),
// K_PID one PID bit flipped (check bits do not match), K_RXE PHY RxError
task send_token(input [3:0] pid, input [6:0] addr, input [3:0] ep, input integer kind);
  reg [10:0] d;
  reg [4:0]  c;
  begin
    if (kind == K_ADDR) addr = addr ^ (7'd1 + rnd_h(127));
    d = {ep, addr};
    c = crc5(d);
    if (kind == K_CRC) c = c ^ (5'd1 << rnd_h(5));
    phy.hbuf[0] = {~pid, pid};
    if (kind == K_PID) phy.hbuf[0] = phy.hbuf[0] ^ (8'd1 << rnd_h(8));
    phy.hbuf[1] = d[7:0];
    phy.hbuf[2] = {c, d[10:8]};
    if (kind == K_RXE) set_rxerr(3);
    host_send(3, host_ipd);
  end
endtask

// bad: 0 good, K_PID one bit of the handshake PID flipped, K_RXE PHY RxError
task send_handshake(input [3:0] pid, input integer bad);
  begin
    phy.hbuf[0] = {~pid, pid};
    if (bad == K_PID) phy.hbuf[0] = phy.hbuf[0] ^ (8'd1 << rnd_h(8));
    if (bad == K_RXE) set_rxerr(1);
    host_send(1, host_resp);
  end
endtask

// token corruption for the next transaction (traffic phase, +tok_pct)
function integer pick_tok(input integer dummy);
  begin
    pick_tok = 0;
    if (inj_on && rnd_h(100) < tok_pct) pick_tok = 1 + rnd_h(3);
    else if (inj_on && rxerr_pct > 0 && rnd_h(100) < rxerr_pct) pick_tok = K_RXE;
  end
endfunction

reg [7:0] obuf [0:1023];
// bad: 0 good, K_CRC bad CRC16, K_PID one PID bit flipped, K_RXE PHY RxError
task send_data(input tog, input integer n, input integer bad);
  integer i;
  begin
    phy.hbuf[0] = tog ? {~R_PID_DATA1, R_PID_DATA1} : {~R_PID_DATA0, R_PID_DATA0};
    crc16_acc = 16'hffff;
    for (i = 0; i < n; i = i + 1) begin
      phy.hbuf[1 + i] = obuf[i];
      crc16_byte(obuf[i]);
    end
    crc16_acc = ~crc16_acc;
    if (bad == K_CRC) crc16_acc = crc16_acc ^ (16'h0001 << rnd_h(16));
    if (bad == K_PID) phy.hbuf[0] = phy.hbuf[0] ^ (8'd1 << rnd_h(8));
    phy.hbuf[1 + n] = crc16_acc[7:0];
    phy.hbuf[2 + n] = crc16_acc[15:8];
    if (bad == K_RXE) set_rxerr(n + 3);
    host_send(n + 3, host_ipd);
  end
endtask

reg [7:0] rbuf [0:1100];
integer   rlen = 0, rx_resp = 0;
task host_recv(output integer got);
  integer deadline;
  begin
    deadline = last_host_end + host_timeout;
    while (phy.dev_tx_count == seen_tx && phy.cyc * 8 <= deadline) tick;
    if (phy.dev_tx_count == seen_tx) got = 0;
    else begin
      seen_tx = seen_tx + 1;
      rx_resp = phy.dtx_start_bt - last_host_end;
      while (phy.dev_pkt_count < seen_tx) tick;
      rlen = phy.dpkt_len;
      for (got = 0; got < rlen && got <= 1100; got = got + 1) rbuf[got] = phy.dpkt[got];
      got = 1;
    end
  end
endtask

// --- transactions
localparam R_TIMEOUT = 0, R_ACK = 1, R_NAK = 2, R_STALL = 3, R_DATA = 4, R_BAD = 5, R_NYET = 6;
integer rx_tog, rx_plen;

// IN token + response; for DATA the caller sends (or not) the ACK
// details of an RxError packet the device took (first few); back: the
// packet is the back-th last host packet
integer rxe_fail_prints = 0, rxe_print_max = 8;
task rxe_report_n(input integer kind, input integer back);
  integer q;
  begin
    if (kind == K_RXE && rxe_fail_prints < rxe_print_max) begin
      rxe_fail_prints = rxe_fail_prints + 1;
      q = (phy.hq_wr - back) % phy.QN;
      $display("           RxError before byte %0d of %0d, %0s", phy.hq_epos[q], phy.hq_len[q],
               phy.hq_emode[q] == 0 ? "bytes intact" :
               phy.hq_emode[q] == 1 ? "garbage after the error" : "packet truncated");
    end
  end
endtask
task rxe_report(input integer kind);
  begin rxe_report_n(kind, 1); end
endtask

// a corrupted token (last_inj != 0): the device must not answer
task in_raw(input [3:0] ep, input integer maxp, output integer res);
  integer got, i, tk;
  reg [3:0] pid;
  begin
    reserve(wc_bits(3) + 192 + wc_bits(maxp + 3) + host_resp + wc_bits(1));
    tk = pick_tok(0);
    last_inj = tk;
    if (tk) inj_cnt[J_IN * 5 + tk] = inj_cnt[J_IN * 5 + tk] + 1;
    send_token(R_PID_IN, cur_addr, ep, tk);
    host_recv(got);
    res = R_TIMEOUT;
    if (got && tk) begin
      terr(tk == K_CRC ? "device answered an IN token with a bad CRC5" :
           tk == K_ADDR ? "device answered an IN token for another address" :
           tk == K_PID ? "device answered an IN token with bad PID check bits" :
                         "device answered an IN token the PHY flagged with RxError");
      rxe_report(tk);
    end else if (got) begin
      chk_resp(rx_resp);
      pid = rbuf[0][3:0];
      if (rbuf[0][7:4] != ~rbuf[0][3:0]) terr("device PID check bits wrong");
      if (pid == R_PID_DATA0 || pid == R_PID_DATA1) begin
        rx_tog  = (pid == R_PID_DATA1);
        rx_plen = rlen - 3;
        crc16_acc = 16'hffff;
        for (i = 1; i < rlen - 2; i = i + 1) crc16_byte(rbuf[i]);
        crc16_acc = ~crc16_acc;
        if (rlen < 3 || crc16_acc != {rbuf[rlen - 1], rbuf[rlen - 2]}) begin
          terr("bad CRC16 in a device DATA packet");
          res = R_BAD;
        end else begin
          if (rx_plen > maxp) terr("device DATA packet longer than the max packet size");
          res = R_DATA;
        end
      end else begin
        if (rlen != 1) terr("device handshake packet with extra bytes");
        res = (pid == R_PID_NAK) ? R_NAK : (pid == R_PID_STALL) ? R_STALL : R_BAD;
        if (res == R_BAD) terr("unexpected PID in response to IN");
      end
    end
  end
endtask

// OUT / SETUP token + DATA (obuf[0..n-1]) + handshake
// corrupted token and / or DATA (last_inj != 0): the device must not answer
// (a bad token = DATA without a token) and must not take the data
task out_raw(input [3:0] tok, input [3:0] ep, input tog, input integer n, output integer res);
  integer got, tk, dk;
  reg [3:0] pid;
  begin
    reserve(wc_bits(3) + host_ipd + wc_bits(n + 3) + 192 + wc_bits(1));
    tk = pick_tok(0);
    dk = (inj_on && rnd_h(100) < fuzz_pct) ? (rnd_h(2) ? K_PID : K_CRC) :
         (inj_on && rxerr_pct > 0 && rnd_h(100) < rxerr_pct) ? K_RXE : 0;
    last_inj = tk || dk;
    if (tk) inj_cnt[(tok == R_PID_SETUP ? J_SETUP : J_OUT) * 5 + tk] = inj_cnt[(tok == R_PID_SETUP ? J_SETUP : J_OUT) * 5 + tk] + 1;
    if (dk) inj_cnt[(tok == R_PID_SETUP ? J_SDATA : J_ODATA) * 5 + dk] = inj_cnt[(tok == R_PID_SETUP ? J_SDATA : J_ODATA) * 5 + dk] + 1;
    send_token(tok, cur_addr, ep, tk);
    send_data(tog, n, dk);
    host_recv(got);
    res = R_TIMEOUT;
    if (got && last_inj) begin
      terr(tk == K_CRC ? "device answered DATA after an OUT / SETUP token with a bad CRC5" :
           tk == K_ADDR ? "device answered DATA after an OUT / SETUP token for another address" :
           tk == K_PID ? "device answered DATA after an OUT / SETUP token with bad PID check bits" :
           tk == K_RXE ? "device answered DATA after an OUT / SETUP token the PHY flagged with RxError" :
           dk == K_CRC ? "device answered an OUT / SETUP DATA packet with a bad CRC16" :
           dk == K_PID ? "device answered an OUT / SETUP DATA packet with bad PID check bits" :
                         "device answered an OUT / SETUP DATA packet the PHY flagged with RxError");
      rxe_report_n(tk ? tk : dk, tk ? 2 : 1);
    end else if (got) begin
      chk_resp(rx_resp);
      pid = rbuf[0][3:0];
      if (rlen != 1 || rbuf[0][7:4] != ~rbuf[0][3:0]) terr("bad device handshake packet");
      res = (pid == R_PID_ACK)   ? R_ACK   :
            (pid == R_PID_NAK)   ? R_NAK   :
            (pid == R_PID_STALL) ? R_STALL :
            (pid == R_PID_NYET)  ? R_NYET  : R_BAD;
      if (res == R_BAD) terr("unexpected PID in response to OUT / SETUP data");
    end
  end
endtask

task ping_raw(input [3:0] ep, output integer res);
  integer got, tk;
  reg [3:0] pid;
  begin
    reserve(wc_bits(3) + 192 + wc_bits(1));
    tk = pick_tok(0);
    last_inj = tk;
    if (tk) inj_cnt[J_PING * 5 + tk] = inj_cnt[J_PING * 5 + tk] + 1;
    send_token(R_PID_PING, cur_addr, ep, tk);
    host_recv(got);
    res = R_TIMEOUT;
    if (got && tk) begin
      terr(tk == K_RXE ? "device answered a PING token the PHY flagged with RxError" :
                         "device answered a corrupted PING token");
      rxe_report(tk);
    end else if (got) begin
      chk_resp(rx_resp);
      pid = rbuf[0][3:0];
      if (rlen != 1 || rbuf[0][7:4] != ~rbuf[0][3:0]) terr("bad device handshake packet (PING)");
      res = (pid == R_PID_ACK) ? R_ACK : (pid == R_PID_NAK) ? R_NAK : (pid == R_PID_STALL) ? R_STALL : R_BAD;
      if (res == R_BAD || res == R_STALL) terr("unexpected PID in response to PING");
    end
  end
endtask

// --- control transfers on EP0
reg [7:0] cbuf [0:1023];
task setup_stage(input [7:0] bm, input [7:0] br, input [15:0] wv, input [15:0] wi, input [15:0] wl);
  integer res, tries;
  begin
    obuf[0] = bm; obuf[1] = br;
    obuf[2] = wv[7:0]; obuf[3] = wv[15:8];
    obuf[4] = wi[7:0]; obuf[5] = wi[15:8];
    obuf[6] = wl[7:0]; obuf[7] = wl[15:8];
    res = R_TIMEOUT;
    for (tries = 0; tries < 10 && res != R_ACK; tries = tries + 1) begin
      out_raw(R_PID_SETUP, 0, 1'b0, 8, res);
      if (res != R_ACK && !last_inj) terr("SETUP not ACKed");
    end
    if (res != R_ACK) fatal("device does not answer SETUP");
  end
endtask

task ctrl_read(input [7:0] bm, input [7:0] br, input [15:0] wv, input [15:0] wi, input [15:0] wl,
               output integer n, output integer stalled);
  integer res, tog, done, tries, i;
  begin
    setup_stage(bm, br, wv, wi, wl);
    n = 0; stalled = 0; done = 0; tries = 0; tog = 1;
    while (!done) begin
      in_raw(0, 64, res);
      tries = tries + 1;
      if (tries > 20000) fatal("control data stage: no data");
      case (res)
      R_NAK, R_TIMEOUT: ;
      R_STALL: begin stalled = 1; done = 1; end
      R_DATA: begin
        send_handshake(R_PID_ACK, 0);
        if (rx_tog != tog) terr("control data stage: wrong data toggle");
        for (i = 0; i < rx_plen; i = i + 1) if (n + i < 1024) cbuf[n + i] = rbuf[1 + i];
        n = n + rx_plen;
        tog = !tog;
        if (rx_plen < 64 || n >= wl) done = 1;
      end
      default: fatal("control data stage failed");
      endcase
    end
    done = stalled;
    while (!done) begin
      out_raw(R_PID_OUT, 0, 1'b1, 0, res);
      tries = tries + 1;
      if (tries > 20000) fatal("control status stage: no ACK");
      if (res == R_ACK) done = 1;
      else if (res == R_STALL) begin stalled = 1; done = 1; end
    end
  end
endtask

task ctrl_nodata(input [7:0] bm, input [7:0] br, input [15:0] wv, input [15:0] wi, output integer stalled);
  integer res, done, tries;
  begin
    setup_stage(bm, br, wv, wi, 16'h0);
    stalled = 0; done = 0; tries = 0;
    while (!done) begin
      in_raw(0, 64, res);
      tries = tries + 1;
      if (tries > 20000) fatal("control status stage: no ZLP");
      if (res == R_STALL) begin stalled = 1; done = 1; end
      else if (res == R_DATA) begin
        send_handshake(R_PID_ACK, 0);
        if (rx_plen != 0 || rx_tog != 1) terr("control status stage: expected a DATA1 ZLP");
        done = 1;
      end
    end
  end
endtask

// --- bus reset with the high speed handshake (checked in detail by
// sym/usb2_core; here it only has to work)
task bus_reset_hs;
  integer t0, tc, i;
  begin
    sof_en = 1'b0;
    while (phy.cyc * 8 < phy.wire_free_bt) tick;
    phy.host_line = 2'd0;                     // SE0
    t0 = phy.cyc;
    while (!phy.dev_chirp && phy.cyc - t0 < 6 * 60000) tick;
    if (!phy.dev_chirp) fatal("no device chirp K after bus reset");
    tc = phy.chirp_start_cyc;
    while (phy.dev_chirp && phy.cyc - tc < 8 * 60000) tick;
    if (phy.dev_chirp) fatal("device chirp K longer than 8 ms");
    wait_cyc(600);
    for (i = 0; i < 8; i = i + 1) begin
      phy.host_line = 2'd2; wait_cyc(3000);
      phy.host_line = 2'd1; wait_cyc(3000);
    end
    phy.host_line = 2'd0;
    wait_cyc(1200);
    if (!usb_hs || phy.func_reg != 8'h40) fatal("device did not enter high speed");
    $display("[%0d] host: device in high speed", phy.cyc);
    sof_en      = 1'b1;
    next_sof_bt = phy.cyc * 8 + 8;
  end
endtask

task enumerate;
  integer n, st, i, total, ep, mps, found;
  begin
    ctrl_nodata(8'h00, SET_ADDRESS, DEV_ADDR, 0, st);
    if (st) fatal("SET_ADDRESS stalled");
    idle_us(50);
    if (usb_addr != DEV_ADDR) fatal("device address not set");
    cur_addr = DEV_ADDR;
    ctrl_read(8'h80, GET_DESCRIPTOR, 16'h0200, 0, 9, n, st);
    if (st || n != 9 || cbuf[1] != 2) fatal("bad configuration descriptor (9 bytes)");
    total = {cbuf[3], cbuf[2]};
    ctrl_read(8'h80, GET_DESCRIPTOR, 16'h0200, 0, total, n, st);
    if (st || n != total) fatal("configuration descriptor: wrong length");
    found = 0;
    i = 0;
    while (i < total) begin
      if (cbuf[i] < 2) fatal("configuration descriptor: bad bLength");
      if (cbuf[i + 1] == 5) begin
        ep  = cbuf[i + 2];
        mps = {cbuf[i + 5][2:0], cbuf[i + 4]};
        $display("           endpoint %02h: %0s, max packet %0d", ep[7:0],
                 (cbuf[i + 3][1:0] == 2) ? "bulk" : (cbuf[i + 3][1:0] == 3) ? "interrupt" : "isochronous", mps);
        if (ep == 8'h01 || ep == 8'h81 || ep == 8'h03 || ep == 8'h83) begin
          if (cbuf[i + 3][1:0] != 2 || mps != MPS) terr("EP 01 / 81 / 03 / 83 must be bulk, 512 B max packet");
          found = found + 1;
        end
      end
      i = i + cbuf[i];
    end
    if (found != 4) terr("EP 01 / 81 / 03 / 83 not all in the configuration descriptor");
    ctrl_nodata(8'h00, SET_CONFIGURATION, 16'h0001, 0, st);
    if (st) fatal("SET_CONFIGURATION stalled");
    idle_us(5);
    if (!usb_configured) fatal("device not configured");
    $display("[%0d] host: configured, address %0h", phy.cyc, DEV_ADDR);
  end
endtask

// ================================================================= bulk traffic
// statistics per stream (s) and direction
integer o_pk [0:NS-1], o_full [0:NS-1], o_short [0:NS-1], o_zlp [0:NS-1];
integer o_nak [0:NS-1], o_nyet [0:NS-1], o_ping [0:NS-1], o_pingnak [0:NS-1];
integer o_acklost [0:NS-1], o_fuzz [0:NS-1], o_xfer512 [0:NS-1];
integer i_pk [0:NS-1], i_full [0:NS-1], i_short [0:NS-1], i_nak [0:NS-1];
integer i_datalost [0:NS-1], i_acklost [0:NS-1], i_dup [0:NS-1], i_ackbad [0:NS-1], i_tokbad [0:NS-1];
integer i_ackrxe [0:NS-1];         // ACKs sent with RxError
integer ack_rxe_pend [0:NS-1];     // the last ACK had RxError: the device must resend
integer ack_rxe_pos [0:NS-1], ack_rxe_mode [0:NS-1];
integer n_ctrl = 0;

// OUT state
integer o_left  [0:NS-1];          // bytes left in the current transfer
integer o_zlpp  [0:NS-1];          // ZLP pending after the transfer
integer o_cur   [0:NS-1];          // current packet: -1 none, else length
integer o_start [0:NS-1];          // its first byte position
integer o_tog   [0:NS-1];
integer o_ping_mode [0:NS-1];

function integer out_done(input integer s);
  out_done = (out_gen[s] >= bytes_target) && o_cur[s] < 0 && o_left[s] == 0 && !o_zlpp[s];
endfunction

task out_next(input integer s);
  integer L, n, i;
  begin
    if (o_cur[s] >= 0) ;
    else if (o_left[s] == 0 && o_zlpp[s]) begin
      o_zlpp[s] = 0;
      o_cur[s]  = 0;
      o_start[s] = out_gen[s];
    end else begin
      if (o_left[s] == 0) begin
        L = pick_len(0);
        if (L > bytes_target - out_gen[s]) L = bytes_target - out_gen[s];
        o_left[s] = L;
        if (L % MPS == 0) o_xfer512[s] = o_xfer512[s] + 1;
      end
      n = (o_left[s] > MPS) ? MPS : o_left[s];
      o_left[s]  = o_left[s] - n;
      if (o_left[s] == 0 && n == MPS && rnd_h(2)) o_zlpp[s] = 1;
      o_cur[s]   = n;
      o_start[s] = out_gen[s];
      for (i = 0; i < n; i = i + 1) out_bytes[s * MAXB + out_gen[s] + i] = data_byte(2 * s);
      out_gen[s] = out_gen[s] + n;
      if (out_npk[s] >= MAXF) fatal("too many OUT packets for MAXF");
      out_plen[s * MAXF + out_npk[s]] = n;
      out_npk[s] = out_npk[s] + 1;
    end
  end
endtask

task out_once(input integer s);
  integer res, n, i, ep, bad, lose;
  begin
    out_next(s);
    ep = s ? 3 : 1;
    n  = o_cur[s];
    if (o_ping_mode[s] || rnd_h(100) < ping_pct) begin  // PING after NAK / NYET, or any time
      ping_raw(ep, res);
      o_ping[s] = o_ping[s] + 1;
      if (last_inj) ;                                     // retried later
      else if (res == R_ACK) o_ping_mode[s] = 0;
      else if (res == R_NAK) o_pingnak[s] = o_pingnak[s] + 1;
      else terr("bulk OUT: PING not answered with ACK / NAK");
    end else begin
      for (i = 0; i < n; i = i + 1) obuf[i] = out_bytes[s * MAXB + o_start[s] + i];
      out_raw(R_PID_OUT, ep, o_tog[s], n, res);
      bad = last_inj;
      if (bad) begin
        o_fuzz[s] = o_fuzz[s] + 1;                        // no answer (checked), resent later
      end else begin
        case (res)
        R_ACK, R_NYET: begin
          lose = (rnd_h(100) < err_pct);
          if (res == R_NYET) begin o_nyet[s] = o_nyet[s] + 1; o_ping_mode[s] = 1; end
          if (lose) o_acklost[s] = o_acklost[s] + 1;     // resent with the same toggle
          else begin
            o_tog[s] = !o_tog[s];
            o_pk[s]  = o_pk[s] + 1;
            if (n == MPS) o_full[s] = o_full[s] + 1;
            else if (n == 0) o_zlp[s] = o_zlp[s] + 1;
            else o_short[s] = o_short[s] + 1;
            out_acked[s] = out_acked[s] + n;
            o_cur[s] = -1;
          end
        end
        R_NAK: begin
          o_nak[s] = o_nak[s] + 1;
          if (rnd_h(4) != 0) o_ping_mode[s] = 1;          // HS: PING after NAK (mostly)
        end
        R_TIMEOUT: terr("bulk OUT: no handshake");
        R_STALL:   terr("bulk OUT: endpoint STALLed");
        default:   terr("bulk OUT: bad handshake");
        endcase
      end
      if (verbose)
        $display("[%0d]   OUT EP%0d DATA%0d len %0d%0s -> %0d", phy.cyc, ep, o_tog[s], n, bad ? " (corrupted)" : "", res);
    end
  end
endtask

// IN state
integer h_pos [0:NS-1];            // bytes accepted by the host
integer h_f   [0:NS-1];            // current source frame
integer h_tog [0:NS-1];
reg [7:0] h_last [0:NS*MPS-1];     // last accepted packet (for duplicates)
integer h_last_len [0:NS-1];
integer h_last_tog [0:NS-1];       // toggle of that packet, -1 = none

function integer in_done(input integer s);
  in_done = (in_pos[s] >= bytes_target) && h_pos[s] >= in_pos[s];
endfunction

// ACK with bad PID check bits (mode 3) or flagged with RxError by the PHY
// (mode 4): the device must not take it and must send the packet again.
// For the host it was an ACK either way, its transfer state moves on.
task send_bad_ack(input integer s, input integer mode);
  begin
    if (mode == 3) begin
      i_ackbad[s] = i_ackbad[s] + 1;
      inj_cnt[J_ACK * 5 + K_PID] = inj_cnt[J_ACK * 5 + K_PID] + 1;
      send_handshake(R_PID_ACK, K_PID);
    end else begin
      i_ackrxe[s] = i_ackrxe[s] + 1;
      inj_cnt[J_ACK * 5 + K_RXE] = inj_cnt[J_ACK * 5 + K_RXE] + 1;
      send_handshake(R_PID_ACK, K_RXE);
      ack_rxe_pos[s]  = phy.hq_epos[(phy.hq_wr - 1) % phy.QN];
      ack_rxe_mode[s] = phy.hq_emode[(phy.hq_wr - 1) % phy.QN];
      ack_rxe_pend[s] = 1;
    end
  end
endtask

task in_once(input integer s);
  integer res, ep, i, fe, exp_len, mode, base, bad;
  begin
    ep = s ? 3 : 1;
    in_raw(ep, MPS, res);
    if (last_inj) begin
      i_tokbad[s] = i_tokbad[s] + 1;                      // corrupted token: no answer (checked)
      res = -1;
    end
    case (res)
    -1: ;
    R_NAK: i_nak[s] = i_nak[s] + 1;
    R_DATA: begin
      // 1 DATA lost, 2 ACK lost, 3 ACK corrupted (bad PID check bits),
      // 4 ACK the PHY flags with RxError
      mode = (rnd_h(100) < err_pct) ? 1 + rnd_h(3) : (rxerr_pct > 0 && rnd_h(100) < rxerr_pct) ? 4 : 0;
      if (ack_rxe_pend[s] && rx_tog == h_tog[s]) begin
        terr("bulk IN: device took an ACK the PHY flagged with RxError (sent new data)");
        if (rxe_fail_prints < rxe_print_max) begin
          rxe_fail_prints = rxe_fail_prints + 1;
          $display("           EP%0d: RxError before byte %0d of 1, %0s", ep, ack_rxe_pos[s],
                   ack_rxe_mode[s] == 0 ? "bytes intact" : ack_rxe_mode[s] == 1 ? "garbage after the error" : "packet truncated");
        end
      end
      ack_rxe_pend[s] = 0;
      if (rx_tog != h_tog[s]) begin
        // repeated packet: the device did not see our ACK
        if (h_last_tog[s] != rx_tog) terr("bulk IN: wrong data toggle");
        else begin
          i_dup[s] = i_dup[s] + 1;
          bad = (rx_plen != h_last_len[s]);
          for (i = 0; i < rx_plen && !bad; i = i + 1) if (rbuf[1 + i] !== h_last[s * MPS + i]) bad = 1;
          if (bad) terr("bulk IN: repeated packet (same toggle) with different data");
        end
        if (mode == 1) i_datalost[s] = i_datalost[s] + 1;
        else if (mode >= 3) send_bad_ack(s, mode);
        else send_handshake(R_PID_ACK, 0);
      end else if (mode == 1) begin
        i_datalost[s] = i_datalost[s] + 1;                // discarded, no ACK
      end else begin
        // expected length: min(512, rest of the source frame)
        while (h_f[s] < in_nf[s] && in_fend[s * MAXF + h_f[s]] <= h_pos[s]) h_f[s] = h_f[s] + 1;
        fe = (h_f[s] < in_nf[s]) ? in_fend[s * MAXF + h_f[s]] : -1;
        exp_len = (fe < 0 || fe - h_pos[s] > MPS) ? MPS : fe - h_pos[s];
        if (rx_plen != exp_len) begin
          terr("bulk IN: wrong packet length");
          if (err_prints <= 40)
            $display("           EP%0d at byte %0d: got %0d, expected %0d (frame %0d %0s)", ep, h_pos[s],
                     rx_plen, exp_len, h_f[s], (fe < 0) ? "open" : "closed");
        end
        base = s * MAXB;
        bad = 0;
        for (i = 0; i < rx_plen; i = i + 1) begin
          if (h_pos[s] + i >= in_pos[s]) bad = bad | 2;
          else if (rbuf[1 + i] !== in_bytes[base + h_pos[s] + i]) begin
            if (!(bad & 1) && err_prints < 40)
              $display("           EP%0d byte %0d (packet offset %0d): got %02h expected %02h", ep,
                       h_pos[s] + i, i, rbuf[1 + i], in_bytes[base + h_pos[s] + i]);
            bad = bad | 1;
          end
          h_last[s * MPS + i] = rbuf[1 + i];
        end
        if (bad & 1) terr("bulk IN: payload mismatch");
        if (bad & 2) terr("bulk IN: payload byte the source never gave");
        h_last_len[s] = rx_plen;
        h_last_tog[s] = rx_tog;
        h_pos[s] = h_pos[s] + rx_plen;
        h_tog[s] = !h_tog[s];
        i_pk[s]  = i_pk[s] + 1;
        if (rx_plen == MPS) i_full[s] = i_full[s] + 1; else i_short[s] = i_short[s] + 1;
        if (mode == 2) i_acklost[s] = i_acklost[s] + 1;   // accepted, ACK lost
        else if (mode >= 3) send_bad_ack(s, mode);       // accepted, ACK corrupted
        else send_handshake(R_PID_ACK, 0);
      end
      if (verbose)
        $display("[%0d]   IN  EP%0d DATA%0d len %0d mode %0d", phy.cyc, ep, rx_tog, rx_plen, mode);
    end
    R_TIMEOUT: terr("bulk IN: device did not respond");
    R_STALL:   terr("bulk IN: endpoint STALLed");
    default:   terr("bulk IN: bad response");
    endcase
  end
endtask

// ================================================================= report
integer reported = 0;
task report;
  integer s;
  begin
    if (!reported) begin
      reported = 1;
      $display("");
      $display("==================== usb2_ulpi_usbeps bulk EP1 / EP3, 512 B ====================");
      $display("clk %0.3f MHz (phy_clk 60 MHz), seed %0d, len_mode %0d, %0d bytes per direction and EP",
               500.0 / pclk_half, seed, len_mode, bytes_target);
      $display("source valid %0d %%, sink ready %0d %%, sink busy %0d %%, errors injected %0d %%, bad CRC %0d %%",
               src_rate, snk_rate, busy_pct, err_pct, fuzz_pct);
      for (s = 0; s < NS; s = s + 1) begin
        $display("EP%0d OUT: %0d / %0d bytes ACKed, sink %0d bytes in %0d frames; packets %0d (512 B %0d, short %0d, ZLP %0d)",
                 s ? 3 : 1, out_acked[s], out_gen[s], snk_pos[s], snk_k[s], o_pk[s], o_full[s], o_short[s], o_zlp[s]);
        $display("         transfers of n x 512 B %0d; NAK %0d, NYET %0d, PING %0d (NAKed %0d), ACK lost %0d, corrupted %0d",
                 o_xfer512[s], o_nak[s], o_nyet[s], o_ping[s], o_pingnak[s], o_acklost[s], o_fuzz[s]);
        $display("EP%0d IN:  %0d / %0d bytes, %0d frames (n x 512 B %0d); packets %0d (512 B %0d, short %0d)",
                 s ? 3 : 1, h_pos[s], in_pos[s], in_nf[s], src_frames512[s], i_pk[s], i_full[s], i_short[s]);
        $display("         NAK %0d, DATA lost %0d, ACK lost %0d, ACK corrupted %0d / RxError %0d, repeated DATA %0d, bad token %0d",
                 i_nak[s], i_datalost[s], i_acklost[s], i_ackbad[s], i_ackrxe[s], i_dup[s], i_tokbad[s]);
      end
      $display("EP0 GET_DESCRIPTOR during traffic: %0d", n_ctrl);
      $display("corrupted host packets (bad CRC5 / CRC16, other address, PID check bits, PHY RxError):");
      $display("    IN token    %5d %5d %5d %5d   OUT token  %5d %5d %5d %5d   PING token %5d %5d %5d %5d",
               inj_cnt[J_IN*5+1], inj_cnt[J_IN*5+2], inj_cnt[J_IN*5+3], inj_cnt[J_IN*5+4],
               inj_cnt[J_OUT*5+1], inj_cnt[J_OUT*5+2], inj_cnt[J_OUT*5+3], inj_cnt[J_OUT*5+4],
               inj_cnt[J_PING*5+1], inj_cnt[J_PING*5+2], inj_cnt[J_PING*5+3], inj_cnt[J_PING*5+4]);
      $display("    SETUP token %5d %5d %5d %5d   OUT DATA   %5d     - %5d %5d   SETUP DATA %5d     - %5d %5d",
               inj_cnt[J_SETUP*5+1], inj_cnt[J_SETUP*5+2], inj_cnt[J_SETUP*5+3], inj_cnt[J_SETUP*5+4],
               inj_cnt[J_ODATA*5+1], inj_cnt[J_ODATA*5+3], inj_cnt[J_ODATA*5+4],
               inj_cnt[J_SDATA*5+1], inj_cnt[J_SDATA*5+3], inj_cnt[J_SDATA*5+4]);
      $display("    IN ACK          -     - %5d %5d   SOF        %5d     -     - %5d",
               inj_cnt[J_ACK*5+3], inj_cnt[J_ACK*5+4], inj_cnt[J_SOF*5+1], inj_cnt[J_SOF*5+4]);
      if (rxerr_pct > 0)
        $display("    RxError: %0d sent by the PHY; bytes intact %0d, garbage after %0d, truncated %0d; after the last byte %0d",
                 phy.rxerr_sent, rxe_mode_cnt[0], rxe_mode_cnt[1], rxe_mode_cnt[2], rxe_end_cnt);
      $display("device response: %0d, min %0d max %0d bt (8..192), out of spec %0d", resp_cnt, resp_min, resp_max, resp_bad);
      $display("sink beats %0d, sink stall cycles %0d, PHY host packets delayed %0d", snk_beats, snk_stall_cyc, phy.host_rx_delayed);
      $display("simulated %0.3f ms", $realtime / 1.0e6);
      $display("errors: %0d (testbench %0d, PHY %0d)", errors + phy.errors, errors, phy.errors);
      $display("================================================================================");
    end
  end
endtask

task fatal(input [8*100-1:0] msg);
  begin
    terr(msg);
    report;
    $display("FAIL tb_usb2_ulpi_usbeps");
    $finish;
  end
endtask

// ================================================================= main
integer p, st, s, pick, ncand, t_end, khz = 125000, timeout_ms = 400;
integer cand [0:4];
reg [8*16-1:0]  dump_mode;
reg [8*256-1:0] dump_file;
initial begin
  if ($value$plusargs("seed=%d", seed)) ;
  if ($value$plusargs("pclk_khz=%d", khz)) ;
  if ($value$plusargs("bytes=%d", bytes_target)) ;
  if ($value$plusargs("len_mode=%d", len_mode)) ;
  if ($value$plusargs("src_rate=%d", src_rate)) ;
  if ($value$plusargs("snk_rate=%d", snk_rate)) ;
  if ($value$plusargs("busy_pct=%d", busy_pct)) ;
  if ($value$plusargs("err_pct=%d", err_pct)) ;
  if ($value$plusargs("fuzz_pct=%d", fuzz_pct)) ;
  if ($value$plusargs("ctrl_pct=%d", ctrl_pct)) ;
  if ($value$plusargs("host_gap=%d", host_gap)) ;
  if ($value$plusargs("tok_pct=%d", tok_pct)) ;
  if ($value$plusargs("ping_pct=%d", ping_pct)) ;
  if ($value$plusargs("rxerr_pct=%d", rxerr_pct)) ;
  if ($value$plusargs("rxe_prints=%d", rxe_print_max)) ;
  for (p = 0; p < 3; p = p + 1) rxe_mode_cnt[p] = 0;
  for (p = 0; p < 5 * J_NUM; p = p + 1) inj_cnt[p] = 0;
  if ($value$plusargs("timeout_ms=%d", timeout_ms)) ;
  if ($test$plusargs("verbose")) verbose = 1;
  if (bytes_target > MAXB || bytes_target < 1) begin
    $display("+bytes too large (max %0d)", MAXB);
    $finish;
  end
  pclk_half  = 500000.0 / khz;
  rs_h = 32'h2545f491 ^ (seed * 32'h9e3779b9);
  rs_c = 32'h6c078965 ^ (seed * 32'h85ebca6b);
  if (rs_h == 0) rs_h = 1;
  if (rs_c == 0) rs_c = 1;
  for (s = 0; s < 2 * NS; s = s + 1) rs_d[s] = 32'h1234567 * (s + 1) ^ seed * 32'h27d4eb2d | 1;
  pclk_phase = (rnd_h(1000) / 1000.0) * 2.0 * pclk_half;
  for (s = 0; s < NS; s = s + 1) begin
    sd[s] = 0; sk[s] = 0;
    in_pos[s] = 0; in_nf[s] = 0; src_asg[s] = 0; src_left[s] = 0; src_frames512[s] = 0;
    out_gen[s] = 0; out_npk[s] = 0; out_acked[s] = 0;
    snk_pos[s] = 0; snk_k[s] = 0; snk_flen[s] = 0;
    o_pk[s] = 0; o_full[s] = 0; o_short[s] = 0; o_zlp[s] = 0; o_nak[s] = 0; o_nyet[s] = 0;
    o_ping[s] = 0; o_pingnak[s] = 0; o_acklost[s] = 0; o_fuzz[s] = 0; o_xfer512[s] = 0;
    i_pk[s] = 0; i_full[s] = 0; i_short[s] = 0; i_nak[s] = 0; i_datalost[s] = 0; i_acklost[s] = 0; i_dup[s] = 0; i_ackbad[s] = 0; i_tokbad[s] = 0;
    i_ackrxe[s] = 0; ack_rxe_pend[s] = 0;
    o_left[s] = 0; o_zlpp[s] = 0; o_cur[s] = -1; o_start[s] = 0; o_tog[s] = 0; o_ping_mode[s] = 0;
    h_pos[s] = 0; h_f[s] = 0; h_tog[s] = 0; h_last_len[s] = 0; h_last_tog[s] = -1;
  end

  dump_mode = "";
  if ($value$plusargs("dump=%s", dump_mode)) ;
  if (!$value$plusargs("dumpfile=%s", dump_file)) dump_file = "tb_usb2_ulpi_usbeps.vcd";
  if (dump_mode == "all") begin
    $dumpfile(dump_file);
    $dumpvars(0, tb_usb2_ulpi_usbeps);
  end

  // power on, PHY init, attach, HS reset, enumeration
  wait_cyc(10);
  phy_rst = 1'b0;
  wait_cyc(20);
  prst = 1'b0;
  while (phy.func_reg != 8'h45 && phy.cyc < 20000) tick;
  if (phy.func_reg != 8'h45) fatal("link did not initialize the PHY");
  phy.attached  = 1'b1;
  phy.host_line = 2'd1;
  wait_cyc(1200);
  bus_reset_hs;
  idle_us(20);
  enumerate;

  // traffic
  $display("[%0d] host: traffic, clk %0.3f MHz (phase %0.2f ns)", phy.cyc, 500.0 / pclk_half, pclk_phase);
  traffic_on = 1'b1;
  inj_on     = 1'b1;
  while (!(out_done(0) && out_done(1) && in_done(0) && in_done(1))) begin
    ncand = 0;
    for (s = 0; s < NS; s = s + 1) begin
      if (!out_done(s)) begin cand[ncand] = s; ncand = ncand + 1; end
      if (!in_done(s))  begin cand[ncand] = 2 + s; ncand = ncand + 1; end
    end
    if (rnd_h(100) < ctrl_pct) begin
      ctrl_read(8'h80, GET_DESCRIPTOR, 16'h0100, 0, 18, p, st);
      if (st || p != 18 || cbuf[0] != 18 || cbuf[1] != 1) terr("device descriptor read during traffic is wrong");
      n_ctrl = n_ctrl + 1;
    end else begin
      pick = cand[rnd_h(ncand)];
      if (pick < 2) out_once(pick);
      else          in_once(pick - 2);
    end
    if (host_gap > 0 && rnd_h(4) == 0) idle_until(phy.cyc * 8 + rnd_h(host_gap));
  end

  inj_on = 1'b0;
  // drain: the sinks get the rest
  t_end = phy.cyc + 60000 * 5;
  while ((snk_pos[0] < out_acked[0] || snk_pos[1] < out_acked[1]) && phy.cyc < t_end) idle_us(10);
  idle_us(50);

  // final checks
  for (s = 0; s < NS; s = s + 1) begin
    if (snk_pos[s] != out_acked[s] || out_acked[s] != bytes_target)
      terr("OUT: sink byte count != bytes ACKed / sent");
    if (snk_k[s] != out_npk[s]) terr("OUT: sink frame count != non-zero OUT packets");
    if (snk_flen[s] != 0) terr("OUT: sink frame not finished");
    if (h_pos[s] != bytes_target || in_pos[s] != bytes_target) terr("IN: host byte count != source bytes");
    if (len_mode != 2 && (o_full[s] == 0 || i_full[s] == 0)) terr("coverage: no 512 B packet in one direction");
  end
  // +inj_cover: every kind of corrupted packet must have been sent
  if ($test$plusargs("inj_cover")) begin
    for (p = 0; p < J_NUM; p = p + 1)
      for (s = 1; s <= 4; s = s + 1)
        // each kind needs the rate that drives it
        if (inj_cnt[p * 5 + s] == 0 &&
            ((s == K_RXE)                      ? rxerr_pct > 0 :
             (p == J_ODATA || p == J_SDATA)    ? fuzz_pct > 0  :
             (p == J_ACK)                      ? err_pct > 0   : tok_pct > 0) &&
            !((p == J_ODATA || p == J_SDATA) && s == K_ADDR) && !(p == J_ACK && s < K_PID) &&
            !(p == J_SOF && (s == K_ADDR || s == K_PID))) begin
          terr("coverage: a corrupted packet kind was never sent");
          $display("           type %0d kind %0d", p, s);
        end
  end
  report;
  if (errors + phy.errors == 0) $display("PASS tb_usb2_ulpi_usbeps");
  else $display("FAIL tb_usb2_ulpi_usbeps");
  $finish;
end

initial begin
  #1;
  #(timeout_ms * 1.0e6);
  fatal("watchdog timeout");
end

endmodule
