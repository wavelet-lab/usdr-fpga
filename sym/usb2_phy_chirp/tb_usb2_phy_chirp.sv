// Testbench for usb2_phy_chirp: ULPI link layer + USB 2.0 reset / HS
// detection handshake (chirp), suspend / resume, packet RX / TX.
//
// One scenario per run, selected with +test=<name> (see run_iverilog.sh):
//   hs_chirp        attach, host reset, device chirp K, host K-J x N -> HS,
//                   then HS packet traffic (tokens, DATA, handshakes, CRC)
//   hs_from_susp    attach, 3 ms idle -> suspend, reset from suspend -> HS
//   hs_reset_again  HS, then a new bus reset -> revert to FS, chirp, HS again
//   hs_susp_resume  HS, 3 ms idle -> FS / suspend, resume K + EOP -> HS
//   fs_host         FS-only host (no host chirp): device reverts to FS in
//                   T_WTFS, FS packet traffic incl. FS TX abort (stp + FFh)
//   usb2_disabled   cfg_usb2_en = 0: no chirp, FS
//   fs_susp_reset   cfg_usb2_en = 0: suspend, then reset: FS must work again
//                   (Function Control back to 45h, not left at 55h)
//   bad_chirp_short host K / J shorter than T_FILT (2.5 us): stay FS
//   bad_chirp_2kj   host sends only K-J-K-J: stay FS
//   bad_chirp_late  host chirp starts after T_WTFS: stay FS
//   bad_chirp_se0   host chirp K-J pairs separated by SE0 glitches only
//   collide_tx      PHY RXCMD collides with the TXCMD of DATA / handshake
//   collide_regw    register write aborted by dir in TXCMD and data phase
//   collide_rx      RXCMD + RX packet in the same dir burst over a pending TX
//   tx_ready_gap    upstream presents a packet while the link is busy
//
// Spec timing checked (60 MHz ULPI clock, 1 us = 60 cycles):
//   chirp only after >= 2.5 us SE0 (T_WTRSTFS / T_FILTSE0)
//   device chirp K >= 1.0 ms (T_UCH), done <= 7.0 ms after SE0 start (T_UCHEND)
//   HS (Function Control = 40h) <= 500 us after the K-J-K-J-K-J (T_WTHS)
//   no host chirp: revert to FS 1.0 .. 2.5 ms after the device chirp (T_WTFS)
//   HS idle: revert to FS 3.0 .. 3.125 ms after the last activity (T_WTREV)
//   then sample the line 100 .. 875 us later (T_WTRSTHS)
`timescale 1ns/1ps
module tb_usb2_phy_chirp;

localparam integer US = 60;
localparam integer MS = 1000 * US;

reg clk = 0;
always #8.333 clk = ~clk;

reg         reset = 1;
reg         cfg_usb2_en = 1;
reg  [6:0]  cfg_usb_addr = 7'd0;

wire [7:0]  phy_do, phy_di;
wire        phy_doe, phy_dir, phy_nxt, phy_stp;

wire [7:0]  rx_data;
wire        rx_valid, rx_last, rx_error;

reg  [7:0]  out_data = 0;
reg         out_valid = 0, out_last = 0, out_txerror = 0;
wire        out_ready;

wire        stat_usb_hs, stat_phy_ready, stat_usb_reset, host_disconnected;
wire [9:0]  debug_state;

usb2_phy_chirp #(.NO_ADDR_CHECK(0)) dut (
  .phy_clk(clk),
  .phy_do(phy_do), .phy_di(phy_di), .phy_doe(phy_doe),
  .phy_dir(phy_dir), .phy_nxt(phy_nxt), .phy_stp(phy_stp),
  .reset(reset),
  .axis_usb_rx_data(rx_data), .axis_usb_rx_valid(rx_valid),
  .axis_usb_rx_last(rx_last), .axis_usb_rx_error(rx_error),
  .usb_out_data(out_data), .usb_out_valid(out_valid),
  .usb_out_txerror(out_txerror), .usb_out_last(out_last),
  .usb_out_ready(out_ready),
  .cfg_usb2_en(cfg_usb2_en), .cfg_usb_addr(cfg_usb_addr),
  .stat_usb_hs(stat_usb_hs), .stat_phy_ready(stat_phy_ready),
  .stat_usb_reset(stat_usb_reset), .host_disconnected(host_disconnected),
  .debug_state(debug_state)
);

ulpi_phy_model #(.SEED(7)) phy (
  .clk(clk), .link_do(phy_do), .link_doe(phy_doe), .stp(phy_stp),
  .dir(phy_dir), .nxt(phy_nxt), .di(phy_di)
);

localparam [1:0] L_SE0 = 0, L_J = 1, L_K = 2, L_HSACT = 3;

`include "usb_enums.vh"

// ------------------------------------------------------------------ utils
integer errors = 0;
integer cyc = 0;
always @(posedge clk) cyc <= cyc + 1;

task fail(input [8*96-1:0] msg);
  begin
    errors = errors + 1;
    $display("[%0d] ERROR: %0s", cyc, msg);
  end
endtask

task wait_cyc(input integer n);
  repeat (n) @(posedge clk);
endtask

// wait for a condition with a timeout (cycles); returns 1 on success
integer wf_t;
`define WAIT_FOR(cond, tmo, msg) \
  begin \
    wf_t = 0; \
    while (!(cond) && wf_t < (tmo)) begin @(posedge clk); wf_t = wf_t + 1; end \
    if (!(cond)) fail(msg); \
  end

task line(input [1:0] l);
  phy.host_line = l;
endtask

// ------------------------------------------------------------------ CRCs
function [4:0] crc5(input [10:0] d);
  integer i; reg [4:0] c; reg b;
  begin
    c = 5'h1f;
    for (i = 0; i < 11; i = i + 1) begin
      b = d[i] ^ c[4];
      c = {c[3:0], 1'b0} ^ (b ? 5'h05 : 5'h00);
    end
    c = ~c;
    crc5 = {c[0], c[1], c[2], c[3], c[4]};   // field bit 0 is sent first
  end
endfunction

reg [7:0] pkt [0:1100];
function [15:0] crc16(input integer first, input integer n);
  integer i, j; reg [15:0] c;
  begin
    c = 16'hffff;
    for (i = first; i < first + n; i = i + 1)
      for (j = 0; j < 8; j = j + 1)
        c = (c[0] ^ pkt[i][j]) ? ((c >> 1) ^ 16'ha001) : (c >> 1);
    crc16 = ~c;
  end
endfunction

function [7:0] pidb(input [3:0] p);
  pidb = {~p, p};
endfunction

// ------------------------------------------------------------------ RX side
// received AXI-S packets from the DUT
reg [7:0] rxs [0:1100];
reg       rxs_err;
integer   rxs_len = 0, rxs_count = 0, rxs_cur = 0;
always @(posedge clk) begin
  if (rx_valid) begin
    rxs[rxs_cur] <= rx_data;
    rxs_cur = rxs_cur + 1;
    if (rx_last) begin
      rxs_len   <= rxs_cur;
      rxs_err   <= rx_error;
      rxs_count <= rxs_count + 1;
      rxs_cur = 0;
    end
  end
end

// host -> device packet, pkt[0..n-1] already contains PID .. CRC
task host_send(input integer n, input err_ev);
  integer i;
  reg hs;
  begin
    hs = phy.hs_rx && phy.host_line == L_SE0;
    if (hs) begin line(L_HSACT); wait_cyc(8); end   // squelch off
    @(posedge clk);
    for (i = 0; i < n; i = i + 1) phy.rxq[i] = pkt[i];
    phy.rxq_len = n;
    phy.rxq_err = err_ev;
    phy.rxq_req = 1'b1;
    `WAIT_FOR(!phy.rxq_req, 4000, "RX packet was not taken by the PHY model")
    if (hs) line(L_SE0);
    wait_cyc(8);
  end
endtask

task host_token(input [3:0] pid, input [6:0] addr, input [3:0] ep, input bad_crc);
  reg [4:0] c;
  begin
    c = crc5({ep, addr}) ^ (bad_crc ? 5'h01 : 5'h00);
    pkt[0] = pidb(pid);
    pkt[1] = {ep[0], addr};
    pkt[2] = {c, ep[3:1]};
    host_send(3, 1'b0);
  end
endtask

task host_handshake(input [3:0] pid);
  begin
    pkt[0] = pidb(pid);
    host_send(1, 1'b0);
  end
endtask

// payload must be in pkt[1..n]
task host_data(input [3:0] pid, input integer n, input bad_crc, input err_ev);
  reg [15:0] c;
  begin
    pkt[0] = pidb(pid);
    c = crc16(1, n) ^ (bad_crc ? 16'h0100 : 16'h0000);
    pkt[n + 1] = c[7:0];
    pkt[n + 2] = c[15:8];
    host_send(n + 3, err_ev);
  end
endtask

task fill_payload(input integer n, input integer seed);
  integer i;
  for (i = 1; i <= n; i = i + 1) pkt[i] = (i * 37 + seed) & 8'hff;
endtask

// expect the next DUT RX packet (count increases by one)
task expect_rx(input integer bef, input [7:0] b0, input integer n, input err);
  integer i;
  begin
    `WAIT_FOR(rxs_count > bef, 2000, "expected RX packet not delivered")
    if (rxs_count != bef + 1) fail("more than one RX packet delivered");
    if (rxs_len != n) begin
      fail("RX packet length mismatch");
      $display("    got %0d expected %0d", rxs_len, n);
    end
    if (rxs[0] !== b0) begin
      fail("RX packet first byte mismatch");
      $display("    got %02h expected %02h", rxs[0], b0);
    end
    for (i = 1; i < n && i < rxs_len; i = i + 1)
      if (rxs[i] !== pkt[i]) begin
        fail("RX payload mismatch");
        $display("    byte %0d got %02h expected %02h", i, rxs[i], pkt[i]);
      end
    if (rxs_err !== err) fail("RX error flag mismatch");
  end
endtask

task expect_no_rx(input integer bef);
  begin
    wait_cyc(200);
    if (rxs_count != bef) fail("unexpected RX packet delivered");
  end
endtask

// ------------------------------------------------------------------ TX side
reg [7:0] txb [0:1100];
integer   tx_underrun_at = -1;     // drop valid at this byte index
reg       tx_gap_before = 0;       // valid gap of a few cycles bef PID

task dev_send(input integer n, input txerr);
  integer i, t;
  begin
    @(posedge clk);
    i = 0;
    while (i < n) begin
      if (i == tx_underrun_at) begin
        // stop presenting data until the link signals the underrun (ready
        // while not valid), then terminate the packet like usb2_tran_if
        out_valid <= 1'b0;
        @(posedge clk);
        t = 0;
        while (!out_ready && t < 200) begin @(posedge clk); t = t + 1; end
        out_data <= 8'h00; out_last <= 1'b1; out_txerror <= 1'b1; out_valid <= 1'b1;
        @(posedge clk);
        while (!out_ready) @(posedge clk);
        out_valid <= 1'b0; out_last <= 1'b0; out_txerror <= 1'b0;
        i = n;
      end else begin
        out_data    <= txb[i];
        out_last    <= (i == n - 1);
        out_txerror <= (i == n - 1) && txerr;
        out_valid   <= 1'b1;
        @(posedge clk);
        t = 0;
        while (!out_ready && t < 100000) begin @(posedge clk); t = t + 1; end
        if (!out_ready) begin fail("usb_out_ready never asserted"); i = n; end
        i = i + 1;
      end
    end
    out_valid <= 1'b0; out_last <= 1'b0; out_txerror <= 1'b0;
  end
endtask

// expect the PHY to have transmitted txb[0..n-1] (+ CRC16 for DATA PIDs)
task expect_tx(input integer bef, input integer n, input is_data, input crc_bad, input ff_abort);
  integer i, m;
  reg [15:0] c;
  begin
    `WAIT_FOR(phy.tx_count > bef, 4000, "expected TX packet not seen by the PHY")
    if (phy.tx_count != bef + 1) fail("more than one TX packet");
    m = n + (is_data && !ff_abort ? 2 : 0);
    if (phy.txpkt_len != m) begin
      fail("TX packet length mismatch");
      $display("    got %0d expected %0d", phy.txpkt_len, m);
    end
    for (i = 0; i < n && i < phy.txpkt_len; i = i + 1)
      if (phy.txpkt[i] !== txb[i]) begin
        fail("TX byte mismatch");
        $display("    byte %0d got %02h expected %02h", i, phy.txpkt[i], txb[i]);
      end
    if (is_data && !ff_abort) begin
      for (i = 0; i < n; i = i + 1) pkt[i] = txb[i];
      c = crc16(1, n - 1);
      if (crc_bad) c = ~c;
      if (phy.txpkt[n] !== c[7:0] || phy.txpkt[n + 1] !== c[15:8]) begin
        fail(crc_bad ? "TX CRC16 not inverted on error" : "TX CRC16 mismatch");
        $display("    got %02h%02h expected %02h%02h", phy.txpkt[n + 1], phy.txpkt[n], c[15:8], c[7:0]);
      end
    end
    if (phy.txpkt_ff !== ff_abort) fail(ff_abort ? "FS abort (stp + FFh) expected" : "unexpected FFh abort");
  end
endtask

task fill_tx(input [3:0] pid, input integer n, input integer seed);
  integer i;
  begin
    txb[0] = pidb(pid);
    for (i = 1; i < n; i = i + 1) txb[i] = (i * 11 + seed) & 8'hff;
  end
endtask

// ------------------------------------------------------------------ spec monitors
integer se0_start = 0;
reg     se0_on = 0;
always @(posedge clk)
  if (phy.attached && phy.host_line == L_SE0 && !phy.dev_chirp) begin
    if (!se0_on) se0_start <= cyc;
    se0_on <= 1;
  end else if (!phy.dev_chirp) se0_on <= 0;

// chirp checks
integer chirps_seen = 0;
always @(posedge clk) begin
  if (phy.dev_chirp && phy.chirp_count != chirps_seen) begin
    chirps_seen = phy.chirp_count;
    if (phy.chirp_func !== 8'h54) fail("chirp with Function Control != 54h (HS xcvr, TermSelect, OpMode 10)");
    if (!se0_on || cyc - se0_start < 150) fail("device chirp bef 2.5 us of SE0");
  end
end
reg chirp_d = 0;
always @(posedge clk) begin
  chirp_d <= phy.dev_chirp;
  if (chirp_d && !phy.dev_chirp) begin
    $display("[%0d] device chirp K %0d cycles (%0d us), ends %0d us after SE0 start",
             cyc, phy.chirp_end_cyc - phy.chirp_start_cyc,
             (phy.chirp_end_cyc - phy.chirp_start_cyc) / US, (cyc - se0_start) / US);
    if (phy.chirp_end_cyc - phy.chirp_start_cyc < 1 * MS) fail("device chirp K shorter than T_UCH = 1.0 ms");
    if (cyc - se0_start > 7 * MS) fail("device chirp completed later than T_UCHEND = 7 ms");
  end
end

// HS register write monitor: must only follow a valid host chirp
integer kj_pairs = 0;     // valid (>= 2.5 us) K then J seen since chirp end
integer kj_last_j = 0;    // cycle when the 3rd valid J was confirmed
reg     want_hs = 0;
integer regw_seen = 0;
integer hs_entries = 0, fs_reverts = 0;
integer last_fs_write = 0;
always @(posedge clk) begin
  if (phy.regw_count != regw_seen) begin
    regw_seen = phy.regw_count;
    if (phy.last_regw_addr == 6'h04 && phy.last_regw_data == 8'h40) begin
      hs_entries = hs_entries + 1;
      if (!want_hs) fail("device switched to HS without a valid host K-J-K-J-K-J");
      else if (cyc - kj_last_j > 500 * US) fail("HS entered later than T_WTHS = 500 us");
      want_hs = 0;
    end
    if (phy.last_regw_addr == 6'h04 && phy.last_regw_data == 8'h45) begin
      fs_reverts = fs_reverts + 1;
      last_fs_write = cyc;
    end
  end
end

// host chirp: after the device chirp ends, wait `dly`, then `pairs` K-J of
// `len` cycles each; hold J afterwards (SE0 only if end_se0)
task host_chirp(input integer dly, input integer pairs, input integer len);
  integer i;
  begin
    `WAIT_FOR(chirp_d && !phy.dev_chirp, 8 * MS, "no device chirp")
    wait_cyc(dly);
    for (i = 0; i < pairs; i = i + 1) begin
      line(L_K); wait_cyc(len);
      line(L_J);
      if (i == 2 && len >= 150) begin want_hs = 1; kj_last_j = cyc; end
      wait_cyc(len);
    end
  end
endtask

// standard USB reset with HS handshake; returns at the end of reset (SE0 idle)
integer rst_start = 0;
task bus_reset_hs;
  integer t0;
  begin
    t0 = cyc;
    rst_start = cyc;
    line(L_SE0);
    fork
      host_chirp(20 * US, 3, 50 * US);
    join
    // host keeps chirping until the end of reset (T_DRST >= 10 ms)
    while (cyc - t0 < 10 * MS) begin
      line(L_K); wait_cyc(50 * US);
      line(L_J); wait_cyc(50 * US);
    end
    line(L_SE0);                // HS idle (squelch)
    `WAIT_FOR(stat_usb_hs && stat_phy_ready && !stat_usb_reset, 1 * MS, "HS idle not reached after reset")
    if (phy.func_reg !== 8'h40) fail("Function Control != 40h in HS");
    if (phy.otg_reg  !== 8'h00) fail("OTG Control pull-downs not cleared");
  end
endtask

task power_up_attach;
  begin
    reset = 1;
    wait_cyc(20);
    reset = 0;
    `WAIT_FOR(phy.func_reg == 8'h45 && dut.phyctrl_state == 4, 2000, "PHY init (reset, OTG, FS) did not complete")
    if (phy.otg_reg !== 8'h00) fail("OTG Control (pull-downs) not cleared");
    phy.attached = 1;
    line(L_J);
    wait_cyc(100 * US);
  end
endtask

// a short HS traffic burst (keeps the device out of suspend)
task hs_sof;
  begin
    line(L_HSACT); wait_cyc(10);
    host_token(R_PID_SOF, 7'h12, 4'h3, 1'b0);   // SOF fields: frame number
    line(L_SE0); wait_cyc(10);
  end
endtask

// ------------------------------------------------------------------ packet tests
task hs_packet_tests(input fs);
  integer b;
  begin
    // SETUP addr 0 ep 0 + DATA0 8 bytes
    cfg_usb_addr = 7'd0;
    b = rxs_count; host_token(R_PID_SETUP, 7'd0, 4'd0, 1'b0);
    expect_rx(b, {4'h0, R_PID_SETUP}, 1, 1'b0);
    fill_payload(8, 1);
    b = rxs_count; host_data(R_PID_DATA0, 8, 1'b0, 1'b0);
    expect_rx(b, {4'h0, R_PID_DATA0}, 9, 1'b0);

    // device ACK
    b = phy.tx_count; txb[0] = pidb(R_PID_ACK); dev_send(1, 1'b0);
    expect_tx(b, 1, 1'b0, 1'b0, 1'b0);

    // known token encodings: SETUP 0/0 = 2D 00 10, IN 3Ah/Ah
    if (crc5(11'h000) !== 5'h02) fail("TB crc5 self-check");

    // OUT to addr 5 ep 1 (we are addr 5), DATA1 with 64 bytes
    cfg_usb_addr = 7'd5;
    b = rxs_count; host_token(R_PID_OUT, 7'd5, 4'd1, 1'b0);
    expect_rx(b, {4'd1, R_PID_OUT}, 1, 1'b0);
    fill_payload(64, 9);
    b = rxs_count; host_data(R_PID_DATA1, 64, 1'b0, 1'b0);
    expect_rx(b, {4'h0, R_PID_DATA1}, 65, 1'b0);

    // zero-length DATA0
    b = rxs_count; host_token(R_PID_OUT, 7'd5, 4'd1, 1'b0);
    expect_rx(b, {4'd1, R_PID_OUT}, 1, 1'b0);
    b = rxs_count; host_data(R_PID_DATA0, 0, 1'b0, 1'b0);
    expect_rx(b, {4'h0, R_PID_DATA0}, 1, 1'b0);

    // one-byte DATA0
    b = rxs_count; host_token(R_PID_OUT, 7'd5, 4'd1, 1'b0);
    expect_rx(b, {4'd1, R_PID_OUT}, 1, 1'b0);
    fill_payload(1, 3);
    b = rxs_count; host_data(R_PID_DATA0, 1, 1'b0, 1'b0);
    expect_rx(b, {4'h0, R_PID_DATA0}, 2, 1'b0);

    // bad CRC16 -> error flag on last
    b = rxs_count; host_token(R_PID_OUT, 7'd5, 4'd1, 1'b0);
    expect_rx(b, {4'd1, R_PID_OUT}, 1, 1'b0);
    fill_payload(16, 5);
    b = rxs_count; host_data(R_PID_DATA0, 16, 1'b1, 1'b0);
    expect_rx(b, {4'h0, R_PID_DATA0}, 17, 1'b1);

    // RxError from the PHY -> error flag
    b = rxs_count; host_token(R_PID_OUT, 7'd5, 4'd1, 1'b0);
    expect_rx(b, {4'd1, R_PID_OUT}, 1, 1'b0);
    fill_payload(16, 6);
    b = rxs_count; host_data(R_PID_DATA0, 16, 1'b0, 1'b1);
    expect_rx(b, {4'h0, R_PID_DATA0}, 17, 1'b1);

    // RxError reported in the middle, later RXCMDs without error -> error
    b = rxs_count; host_token(R_PID_OUT, 7'd5, 4'd1, 1'b0);
    expect_rx(b, {4'd1, R_PID_OUT}, 1, 1'b0);
    fill_payload(12, 7);
    phy.rxq_err_mid = 6;
    b = rxs_count; host_data(R_PID_DATA0, 12, 1'b0, 1'b0);
    expect_rx(b, {4'h0, R_PID_DATA0}, 13, 1'b1);

    // token for another address: no output, following DATA ignored
    b = rxs_count; host_token(R_PID_OUT, 7'd6, 4'd1, 1'b0);
    expect_no_rx(b);
    fill_payload(8, 2);
    host_data(R_PID_DATA0, 8, 1'b0, 1'b0);
    expect_no_rx(b);
    host_handshake(R_PID_ACK);
    expect_no_rx(b);

    // token with bad CRC5: dropped
    b = rxs_count; host_token(R_PID_IN, 7'd5, 4'd1, 1'b1);
    expect_no_rx(b);

    // bad PID check bits: dropped
    pkt[0] = 8'h69 ^ 8'h10; pkt[1] = 8'h05; pkt[2] = 8'h00;
    host_send(3, 1'b0);
    expect_no_rx(b);

    // SOF is not forwarded
    host_token(R_PID_SOF, 7'h12, 4'h3, 1'b0);
    expect_no_rx(b);

    // IN to us: device DATA1 32 bytes, host ACK forwarded
    b = rxs_count; host_token(R_PID_IN, 7'd5, 4'd2, 1'b0);
    expect_rx(b, {4'd2, R_PID_IN}, 1, 1'b0);
    fill_tx(R_PID_DATA1, 33, 4);
    b = phy.tx_count; dev_send(33, 1'b0);
    expect_tx(b, 33, 1'b1, 1'b0, 1'b0);
    b = rxs_count; host_handshake(R_PID_ACK);
    expect_rx(b, {4'h0, R_PID_ACK}, 1, 1'b0);

    // zero-length device DATA0
    fill_tx(R_PID_DATA0, 1, 0);
    b = phy.tx_count; dev_send(1, 1'b0);
    expect_tx(b, 1, 1'b1, 1'b0, 1'b0);

    // device NAK / STALL
    txb[0] = pidb(R_PID_NAK);
    b = phy.tx_count; dev_send(1, 1'b0);
    expect_tx(b, 1, 1'b0, 1'b0, 1'b0);

    // TX error on the last byte: HS -> inverted CRC, FS -> stp + FFh
    fill_tx(R_PID_DATA0, 9, 8);
    b = phy.tx_count; dev_send(9, 1'b1);
    if (fs) expect_tx(b, 9, 1'b1, 1'b0, 1'b1);
    else    expect_tx(b, 9, 1'b1, 1'b1, 1'b0);

    // upstream underrun in the middle of a DATA packet
    fill_tx(R_PID_DATA1, 20, 3);
    tx_underrun_at = 10;
    b = phy.tx_count; dev_send(20, 1'b0);
    tx_underrun_at = -1;
    `WAIT_FOR(phy.tx_count > b, 2000, "underrun packet not ended")
    if (fs) begin
      if (!phy.txpkt_ff) fail("FS underrun not aborted with stp + FFh");
    end else begin
      if (phy.txpkt_len != 12) fail("HS underrun: expected PID + 9 bytes + 2 CRC bytes");
      for (b = 0; b < 10; b = b + 1) pkt[b] = txb[b];
      {pkt[11], pkt[10]} = ~crc16(1, 9);
      if (phy.txpkt[10] !== pkt[10] || phy.txpkt[11] !== pkt[11]) fail("HS underrun: CRC not inverted");
    end
    wait_cyc(50);
    if (dut.usb_out_flush_active) fail("flush still active after the terminating byte");

    // still working after the error cases
    fill_tx(R_PID_DATA0, 5, 1);
    b = phy.tx_count; dev_send(5, 1'b0);
    expect_tx(b, 5, 1'b1, 1'b0, 1'b0);
  end
endtask

// ------------------------------------------------------------------ scenarios
reg [8*32-1:0] test;
integer b, t0, k;

initial begin
  if (!$value$plusargs("test=%s", test)) test = "hs_chirp";
  if ($test$plusargs("vcd")) begin
    $dumpfile("tb_usb2_phy_chirp.vcd");
    $dumpvars(0, tb_usb2_phy_chirp);
  end
  $display("TEST %0s", test);

  if (test == "usb2_disabled" || test == "fs_susp_reset") cfg_usb2_en = 0;
  if (test == "collide_regw") phy.abort_regw_data = 1;   // reset write data phase
  if (test == "collide_regw") begin phy.collide_txcmd = 1; phy.collide_type = 2'b10; end

  power_up_attach;
  if (test == "collide_regw") begin
    if (phy.regw_aborts == 0 || phy.tx_collisions == 0) fail("collisions not exercised");
    if (phy.tx_count != 0) fail("bogus transmit after an aborted register write");
  end

  case (test)
  "hs_chirp", "collide_regw": begin
    bus_reset_hs;
    if (test == "collide_regw") begin
      // a register write aborted in the data phase in HS (revert to FS)
      phy.abort_regw_data = 1;
    end
    hs_packet_tests(0);
    if (test == "collide_regw") begin
      line(L_SE0);
      `WAIT_FOR(dut.phyctrl_state == 11, 4 * MS, "no FS revert in HS idle")
      `WAIT_FOR(phy.func_reg == 8'h45, 200, "FS write lost after data-phase abort")
      if (phy.regw_aborts < 2) fail("data phase abort not exercised in HS");
    end
  end

  "hs_from_susp": begin
    wait_cyc(3 * MS + 100 * US);
    if (dut.phyctrl_state != 13) fail("device not suspended after 3 ms idle");
    if (phy.func_reg !== 8'h55) fail("suspend: Function Control != 55h");
    bus_reset_hs;
    hs_packet_tests(0);
  end

  "hs_reset_again": begin
    bus_reset_hs;
    hs_sof;
    // second reset from HS: SE0 = squelch for 10+ ms
    k = fs_reverts;
    bus_reset_hs;
    if (fs_reverts != k + 1) fail("no FS revert during the reset from HS");
    $display("FS revert %0d us after SE0 start", (last_fs_write - rst_start) / US);
    if (last_fs_write - rst_start < 3 * MS || last_fs_write - rst_start > 3125 * US)
      fail("revert to FS outside T_WTREV = 3.0 .. 3.125 ms");
    hs_packet_tests(0);
  end

  "hs_susp_resume": begin
    bus_reset_hs;
    hs_sof;
    t0 = cyc;
    k  = fs_reverts;
    // host stops sending: HS idle; the PHY sees squelch, after the revert
    // to FS the line shows J (pull-up)
    line(L_SE0);
    `WAIT_FOR(fs_reverts != k, 4 * MS, "no FS revert on HS idle")
    $display("FS revert %0d us after last activity", (cyc - t0) / US);
    if (cyc - t0 < 3 * MS || cyc - t0 > 3125 * US) fail("revert to FS outside T_WTREV");
    line(L_J);
    t0 = cyc;
    `WAIT_FOR(dut.phyctrl_state == 13, 1 * MS, "not suspended after FS revert")
    $display("suspend decision %0d us after FS revert", (cyc - t0) / US);
    if (cyc - t0 < 100 * US || cyc - t0 > 875 * US) fail("line sampled outside T_WTRSTHS");
    if (stat_phy_ready) fail("phy ready while suspended");
    wait_cyc(1 * MS);
    // resume: host K for 20 ms (shortened), then low-speed EOP, J -> HS idle
    line(L_K); wait_cyc(2 * MS);
    want_hs = 1; kj_last_j = cyc;     // K -> SE0: back to HS is expected
    line(L_SE0); wait_cyc(80);
    `WAIT_FOR(stat_usb_hs && phy.func_reg == 8'h40, 200, "not back in HS after resume")
    hs_packet_tests(0);
  end

  "fs_host", "bad_chirp_short", "bad_chirp_2kj", "bad_chirp_late", "bad_chirp_se0", "usb2_disabled": begin
    t0 = cyc;
    line(L_SE0);
    if (test == "bad_chirp_short") host_chirp(20 * US, 10, 90);     // 1.5 us
    if (test == "bad_chirp_2kj")   host_chirp(20 * US, 2, 50 * US);
    if (test == "bad_chirp_late")  host_chirp(1600 * US, 6, 50 * US);
    if (test == "bad_chirp_se0") begin
      `WAIT_FOR(chirp_d && !phy.dev_chirp, 8 * MS, "no device chirp")
      wait_cyc(20 * US);
      for (k = 0; k < 6; k = k + 1) begin
        line(L_K); wait_cyc(50 * US);
        line(L_SE0); wait_cyc(50 * US);
      end
      line(L_SE0);
    end
    if (test == "fs_host") begin
      `WAIT_FOR(chirp_d && !phy.dev_chirp, 8 * MS, "no device chirp")
    end
    if (test != "usb2_disabled") begin
      t0 = phy.chirp_end_cyc;
      `WAIT_FOR(fs_reverts > 0 && last_fs_write > t0, 3 * MS, "no FS revert without host chirp")
      $display("FS revert %0d us after the device chirp", (last_fs_write - t0) / US);
      if (last_fs_write - t0 < 1 * MS || last_fs_write - t0 > 2500 * US)
        fail("FS revert outside T_WTFS = 1.0 .. 2.5 ms");
    end
    line(L_SE0);
    wait_cyc(10 * MS - (cyc - se0_start));
    line(L_J);
    `WAIT_FOR(stat_phy_ready && !stat_usb_reset, 1 * MS, "FS idle not reached after reset")
    if (stat_usb_hs) fail("device in HS with an FS-only / misbehaving host");
    if (hs_entries != 0) fail("HS register write seen");
    if (test == "usb2_disabled" && phy.chirp_count != 0) fail("chirp with cfg_usb2_en = 0");
    if (phy.func_reg !== 8'h45) fail("Function Control != 45h in FS");
    phy.nxt_throttle = 1;
    hs_packet_tests(1);
  end

  "fs_susp_reset": begin
    wait_cyc(3 * MS + 100 * US);
    if (dut.phyctrl_state != 13) fail("device not suspended after 3 ms idle");
    line(L_SE0);
    wait_cyc(10 * MS);
    line(L_J);
    `WAIT_FOR(stat_phy_ready && !stat_usb_reset, 1 * MS, "FS idle not reached after reset")
    wait_cyc(100);
    if (phy.func_reg !== 8'h45) fail("Function Control != 45h after reset from suspend");
    if (phy.chirp_count != 0) fail("chirp with cfg_usb2_en = 0");
    hs_packet_tests(1);
  end

  "collide_tx": begin
    bus_reset_hs;
    cfg_usb_addr = 7'd5;
    for (k = 0; k < 4; k = k + 1) begin
      // DATA packet whose TXCMD collides with an RXCMD burst
      phy.collide_txcmd = 1; phy.collide_type = 2'b01;
      fill_tx(k[0] ? R_PID_DATA1 : R_PID_DATA0, 40 + k, k);
      b = phy.tx_count; dev_send(40 + k, 1'b0);
      expect_tx(b, 40 + k, 1'b1, 1'b0, 1'b0);
      if (phy.tx_collisions != 2 * k + 1) fail("collision not exercised");
      // handshake whose TXCMD collides
      phy.collide_txcmd = 1; phy.collide_type = 2'b01;
      txb[0] = pidb(R_PID_ACK);
      b = phy.tx_count; dev_send(1, 1'b0);
      expect_tx(b, 1, 1'b0, 1'b0, 1'b0);
    end
    hs_packet_tests(0);
  end

  "collide_rx": begin
    bus_reset_hs;
    cfg_usb_addr = 7'd5;
    // a host token arrives in the same dir burst that aborts the TXCMD of a
    // pending handshake: the token must still be received
    pkt[0] = pidb(R_PID_IN); pkt[1] = {1'b0, 7'd5};
    pkt[2] = {crc5({4'd2, 7'd5}), 3'b001};
    for (k = 0; k < 3; k = k + 1) phy.rxq[k] = pkt[k];
    phy.rxq_len = 3;
    phy.rxq_hold = 1; // armed: sent only within the collision burst
    phy.rxq_req = 1;
    phy.collide_txcmd = 1; phy.collide_type = 2'b01; phy.collide_rxpkt = 1;
    b = rxs_count;
    txb[0] = pidb(R_PID_NAK);
    fork
      dev_send(1, 1'b0);
    join
    expect_rx(b, {4'd2, R_PID_IN}, 1, 1'b0);
    wait_cyc(100);
    hs_packet_tests(0);
  end

  "tx_ready_gap": begin
    bus_reset_hs;
    // present a new packet right after the previous stp: no byte may be lost
    for (k = 0; k < 8; k = k + 1) begin
      txb[0] = pidb(R_PID_ACK);
      b = phy.tx_count;
      dev_send(1, 1'b0);
      fill_tx(R_PID_DATA0, 6 + k, k);
      dev_send(6 + k, 1'b0);       // back to back
      `WAIT_FOR(phy.tx_count >= b + 2, 2000, "back-to-back packets not sent")
      expect_tx(b + 1, 6 + k, 1'b1, 1'b0, 1'b0);
    end
  end

  default: fail("unknown test");
  endcase

  wait_cyc(100);
  errors = errors + phy.errors;
  if (errors == 0) $display("PASS %0s", test);
  else             $display("FAIL %0s (%0d errors)", test, errors);
  $finish;
end

initial begin
  #(400_000_000);    // 400 ms
  $display("FAIL %0s: global timeout", test);
  $finish;
end

endmodule
