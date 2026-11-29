// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
//
// System level formal harness for usb2_ulpi_usbeps (SymbiYosys): ULPI PHY +
// USB 2.0 high speed host on one side, AXI-S sources / sinks on the other,
// two asynchronous clocks. The whole bridge is the DUT: usb2_phy_chirp,
// usb2_tran_if (HW enumerator), the dual clock BRAM, alrdwr_to_bram,
// usb_fe_axis_rx / usb_fe_axis_tx, the updfifo / cnffifo clock crossing
// FIFOs and the reset synchronizers.
//
// Configuration as in usb2_core: AUX_BUS_RX = AUX_BUS_TX = 3, endpoint ROM of
// usb2_ulpi_usbeps. Traffic on the bulk endpoints EP1 and EP3, both
// directions: IN EP1 / EP3 <- streams 0 / 2 (sn_axis_endpoint_rx_*), OUT EP1 /
// EP3 -> streams 0 / 2 (mn_axis_endpoint_tx_*). Stream 1 (EP2 IN) is idle.
//
// Initial state (HS attach always successful): the state of the real design
// after PHY init, bus reset with the HS chirp handshake, enumeration
// (SET_ADDRESS 2Ah, SET_CONFIGURATION 1) and an SOF, taken from the
// sym/usb2_core testbench (gen_init.sh -> dut_init.il). All DATA toggles are
// DATA0, all rings empty, the device is in HS idle. The BRAM contents start
// arbitrary.
//
// Clocks (global formal step = one event): phy_clk 60 MHz, clk 125 MHz
// (RMIN/RMAX = 2/3) or 250 MHz (4/5). In each step phy_clk and / or clk has
// a rising edge (both = simultaneous); between two phy_clk edges clk has
// RMIN..RMAX edges (the last one may coincide with the phy_clk edge), any
// phase and jitter within these bounds. Every flip-flop of a domain is
// clocked by gclk & enable (formalff -declockgate), so domain crossings see
// exactly the event order. Metastability: a synchronizer samples either the
// old or the new value depending on the edge order, which the solver picks;
// this is exact for crossings where at most one bit changes per source edge,
// which property C2 checks for every gray counter.
//
// Environment
//   ULPI PHY (phy_clk), HS, ULPI 1.1:
//     - host packet: dir rise with nxt = 1 (RxActive at the turnaround),
//       bytes with nxt = 1, any number of RXCMDs (nxt = 0, RxActive = 1,
//       line state squelch or J) between them and after the last byte, then
//       an RXCMD with RxActive = 0 and / or dir fall
//     - idle: RXCMD bursts (dir with nxt = 0, one RXCMD, RxActive = 0) at any
//       time (RXCMD_IDLE), also while the link presents a TXCMD (collision,
//       the link retries)
//     - link transmit: the TXCMD is accepted after any delay, nxt free during
//       the packet (bit stuffing throttling), packet ends at stp
//   USB host (phy_clk), device address DEV_ADDR:
//     - transactions IN / OUT / PING to EP1 / EP3 and SOF, any order, gaps
//       >= GAP_HH phy_clk cycles between host packets and >= GAP_DH after a
//       device packet (TASK full: always the minimum, low: >= GAP_LOW)
//     - OUT payload 0..LMAX bytes, the same packet is resent after NAK / no
//       handshake; DATA0 / DATA1 sequencing per endpoint
//     - IN: DATA is checked (PID, CRC16, toggle, payload); the host accepts
//       and ACKs, or (ERR = 1) loses the DATA (no ACK, not accepted) or loses
//       the ACK (accepted, the device sends the packet again: the host
//       discards the duplicate and ACKs it); OUT: (ERR = 1) the host ignores
//       an ACK (resends the packet: the device has to drop the duplicate)
//     - FUZZ = 1: host DATA with a bad CRC16 (the device must not answer)
//   AXI-S sources (clk): free valid / data / last, keep 4'hf except on the
//     last beat (1 / 3 / 7 / f), stable while not ready; stall = 0
//   AXI-S sinks (clk): free busy / ready per stream
//
// Data checks use symbolic positions: stream KS (EP1 or EP3), byte position
// K, values V != W (anyconst). OUT payload byte p of EP e = (e, p) == (KE, K)
// ? V : W, so every misplaced, lost, duplicated or foreign byte shows up as a
// wrong value at some position; IN source data are free, the value of byte
// K is recorded at the source.
//
// Property groups (CHECK bit mask)
//   A (0x001) OUT data integrity (host -> sink): every byte delivered on
//     sink stream s at stream position p equals the host byte (s, p); byte K
//     ends an AXI-S frame (last, last valid lane) iff it ended its USB
//     packet; a sink never has more bytes than the host sent
//   B (0x002) IN data integrity (source -> host): an accepted DATA packet
//     carries the source bytes in order: byte K = recorded source byte, it
//     ends the USB packet iff it ended its source frame (short packets); the
//     host never accepts more bytes than the source sent
//   C (0x004) CDC
//     C1 dual clock BRAM: no collision (fv_bram.v: two accesses to the same
//        word, one a write, not separated by a full clock period)
//     C2 every gray pointer of the two clock crossing FIFOs changes by at
//        most one bit per source clock edge
//     C3 clock crossing FIFO RAM (async read): an entry is captured by the
//        reading domain only after a full read clock period since it was
//        written (symbolic slot, both FIFOs)
//     C4 cnffifo / updfifo message integrity: the k-th message out of each
//        crossing FIFO is the k-th message in (symbolic k)
//   D (0x008) USB protocol, device side
//     D1 the device transmits only as the answer to a host packet that needs
//        one, once, and the answer starts within RESP_MAX phy_clk cycles
//        after the host packet (dir fall): IN -> DATA0/1 or NAK, OUT DATA /
//        PING -> ACK or NAK (never STALL / NYET / garbage)
//     D2 device DATA packets: good CRC16, not aborted (no FFh), and the
//        toggle is the one the host expects (or the previous one when the
//        host lost the ACK)
//     D3 the device does not answer a host DATA packet with a bad CRC16
//     D4 the HS link stays up: no PHY register write, no NOPID (chirp)
//        transmit, no bus reset (usb_bus_reset), stat HS stays 1
//   E (0x010) AXI-S sink protocol: valid / data / last / keep stable until
//     ready, keep 4'hf on non-last beats and 1 / 3 / 7 / f on the last beat
//   covers (0x100)
//   REACH (0x200): asserts that the traffic never completes (IN data
//     accepted by the host on EP1 and EP3, OUT data delivered on both
//     sinks): a task with only this bit is expected to FAIL; its trace shows
//     the checks are reached (non-vacuity) and how deep
module fv_usb2_ulpi_usbeps #(
    parameter [15:0] CHECK = 16'h001f,
    parameter        CLKMODE = 0,     // 0: exact periods, symbolic phase (+ jitter)
                                      // 1: free edge order, RMIN..RMAX clk edges / phy_clk period
    parameter        PCLK = 24,       // CLKMODE 0: clk period in 1/3 ns: 125 MHz 24, 250 MHz 12
    parameter        PPHY = 50,       //            phy_clk period: 60 MHz = 16.67 ns = 50
    parameter        JIT = 1,         //            +-JIT units of jitter per edge
    parameter        RMIN = 2,        // CLKMODE 1: clk edges per phy_clk period: 125 MHz 2..3
    parameter        RMAX = 3,        //            250 MHz: 4..5
    parameter [6:0]  DEV_ADDR = 7'h2a,
    parameter        LMAX = 8,        // max OUT payload bytes per packet
    parameter        FMAX = 4,        // max source frame length (beats), 0 = any
    parameter        SRC_BYTES = 40,  // bounded run: bytes per source stream ...
    parameter        SRC_FRAMES = 6,  // ... and frames (BRAM model windows, see fv_bram.v)
    parameter        GAP_HH = 4,      // phy_clk cycles between host packets
    parameter        GAP_DH = 4,      // ... after a device packet
    parameter        RESP_MAX = 16,   // device response start (cycles after dir fall)
    parameter        HTO = 40,        // host response timeout
    parameter        ERR = 1,         // lost DATA / ACK
    parameter        FUZZ = 0,        // host DATA with bad CRC
    parameter        RXCMD_IDLE = 1,  // RXCMD bursts while idle
    parameter        TASK = 0,        // 0 mixed, 1 full utilization, 2 low
    parameter        GAP_LOW = 24,    // TASK 2: host gap
    parameter        SCRIPT = 0,      // 1: scripted traffic (see below), TASK 1 / 2 timing
    parameter        SERR = 0,        // SCRIPT: the host may lose DATA / ACK (ERR, not with TASK 1)
    parameter [31:0] SEQ = 32'h1_9_0_8_9_1_8_0,  // SCRIPT: transactions, nibble i = {ep3, 1'b0, kind}
                                      //   kind 0 IN, 1 OUT, 2 PING, 3 SOF; nibble 0 first
    parameter        NSEQ = 8,
    parameter [31:0] LENS = 32'h3_8_0_5_1_7_4_6, // SCRIPT: OUT payload bytes, k-th OUT packet of an EP
    parameter [63:0] FRM = 64'h0e_03_09_0f_06_0d_02_0b, // SCRIPT: source frames, byte i =
                                      //   {beats - 1, last keep (0: 1, 1: 3, 2: 7, 3: f)}
    parameter        SYMDATA = 0,     // 1: marker / filler bytes V, W symbolic
    parameter [7:0]  VC = 8'ha5,      // SYMDATA = 0: marker byte
    parameter [7:0]  WC = 8'h3c       //              filler byte
)(
    input wire gclk
);

localparam CK_A = CHECK[0], CK_B = CHECK[1], CK_C = CHECK[2], CK_D = CHECK[3];
localparam CK_E = CHECK[4], CK_COVER = CHECK[8], CK_REACH = CHECK[9];
localparam FULL = (TASK == 1), LOW = (TASK == 2);
localparam PW = 7;                    // stream position width

`include "usb_enums.vh"

// ------------------------------------------------------------------ clocks
(* anyseq *) wire c_phy, c_sys;
(* anyseq *) wire [1:0] c_jit;
reg  phy_en, sys_en;                  // edge of the domain in this step
// CLKMODE 0: D = time of the next phy_clk edge - time of the next clk edge
(* anyconst *) reg signed [8:0] D0;
reg  signed [8:0] D;
reg               d_init = 1'b1;
wire signed [8:0] Dc  = d_init ? D0 : D;
wire              e_p = (Dc <= 0), e_s = (Dc >= 0);
wire signed [8:0] jit = (JIT == 0 || c_jit == 2'd0) ? 9'sd0 : (c_jit == 2'd1) ? JIT : -JIT;
always @(posedge gclk) begin
  if (CLKMODE == 0) begin
    phy_en <= e_p;
    sys_en <= e_s;
    D      <= Dc + (e_p ? PPHY : 0) - (e_s ? PCLK : 0) + jit;
    d_init <= 1'b0;
  end else begin
    phy_en <= c_phy;
    sys_en <= c_sys;
  end
end
always @(*) begin
  assume(D0 > -PCLK && D0 < PPHY);
  assume(c_jit != 2'd3);
end
wire phy_clk = gclk & phy_en;
wire sys_clk = gclk & sys_en;
// edge of the domain at the next gclk edge: phy_en / sys_en are set by that
// same gclk edge, so the gated clock rises with it and formalff -declockgate
// enables the domain's FFs with these (the D inputs), not with phy_en / sys_en.
// The BRAM model (fv_tick_a / fv_tick_b) must use the same enables, else its
// ports lag the DUT by one step (reads see the next address).
(* keep *) wire phy_tick = (CLKMODE == 0) ? e_p : c_phy;
(* keep *) wire sys_tick = (CLKMODE == 0) ? e_s : c_sys;
reg  [1:0] sys_ph = 2'd0;             // clk edge counter (SCRIPT LOW duty cycles)

reg  [3:0] n_sys = 4'd0;              // clk edges since the last phy_clk edge
reg        first_phy = 1'b1;
reg        f_init = 1'b1;             // first step
always @(posedge gclk) begin
  n_sys     <= phy_en ? 4'd0 : n_sys + sys_en;
  if (phy_en) first_phy <= 1'b0;
  f_init    <= 1'b0;
end
always @(*) begin
  assume(phy_en || sys_en);
  if (CLKMODE == 1) begin
    assume(n_sys + sys_en <= RMAX);
    if (phy_en && !first_phy) assume(n_sys + sys_en >= RMIN);
  end
end

// ------------------------------------------------------------------ DUT
reg        dir, nxt;
reg  [7:0] di;
wire [7:0] phy_do;
wire       phy_doe, phy_stp;
wire       usb_bus_reset;

reg  [2:0]  src_valid;
reg  [2:0]  src_last;
reg  [95:0] src_data;
reg  [11:0] src_keep;
wire [2:0]  src_ready;
reg  [2:0]  snk_busy, snk_ready;
wire [2:0]  snk_valid;
wire        snk_last;
wire [31:0] snk_data;
wire [3:0]  snk_keep;

usb2_ulpi_usbeps dut (
    .phy_rst(1'b0),
    .phy_clk(phy_clk),
    .phy_do(phy_do),
    .phy_di(di),
    .phy_doe(phy_doe),
    .phy_dir(dir),
    .phy_nxt(nxt),
    .phy_stp(phy_stp),
    .cfg_usb2_en(1'b1),
    .usb2_stat(),
    .usb2_stat2(),
    .usb_bus_reset(usb_bus_reset),
    .clk(sys_clk),
    .rst(1'b0),
    .sn_axis_endpoint_rx_valid(src_valid),
    .sn_axis_endpoint_rx_ready(src_ready),
    .sn_axis_endpoint_rx_last(src_last),
    .sn_axis_endpoint_rx_data(src_data),
    .sn_axis_endpoint_rx_keep(src_keep),
    .sn_axis_endpoint_rx_stall(3'b000),
    .mn_axis_endpoint_tx_busy(snk_busy),
    .mn_axis_endpoint_tx_valid(snk_valid),
    .mn_axis_endpoint_tx_ready(snk_ready),
    .m_axis_endpoint_tx_last(snk_last),
    .m_axis_endpoint_tx_data(snk_data),
    .m_axis_endpoint_tx_keep(snk_keep)
);

// DUT internals (connected in the .sby after flatten)
(* keep *) wire       p_bram_coll;
(* keep *) wire       p_bram_oob;               // BRAM access outside the model windows
(* keep *) wire       p_hs;                     // usb2_phy_chirp stat_usb_hs
(* keep *) wire       p_cnf_winc, p_cnf_rinc;   // cnffifo: clk -> phy_clk
(* keep *) wire [5:0] p_cnf_waddr, p_cnf_raddr;
(* keep *) wire [5:0] p_cnf_wgray, p_cnf_rgray;
(* keep *) wire       p_upd_winc, p_upd_rinc;   // updfifo: phy_clk -> clk
(* keep *) wire [5:0] p_upd_waddr, p_upd_raddr;
(* keep *) wire [5:0] p_upd_wgray, p_upd_rgray;
// FIFO ports (axis_opt_cc_fifo in / out)
(* keep *) wire       p_cnf_iv, p_cnf_ir, p_cnf_ov, p_cnf_or;
(* keep *) wire [13:0] p_cnf_id, p_cnf_od;
(* keep *) wire       p_upd_iv, p_upd_ir, p_upd_ov, p_upd_or;
(* keep *) wire [13:0] p_upd_id, p_upd_od;

// ------------------------------------------------------------------ symbols
(* anyconst *) reg       KS;          // 0: EP1 / stream 0, 1: EP3 / stream 2
(* anyconst *) reg [PW-1:0] K;
(* anyconst *) reg [7:0] V_s, W_s;
wire [7:0] V = SYMDATA ? V_s : VC;
wire [7:0] W = SYMDATA ? W_s : WC;
always @(*) assume(V != W);
wire [3:0] KE = KS ? 4'd3 : 4'd1;

// payload byte at position p of the stream of EP1 (e3 = 0) / EP3 (e3 = 1),
// both directions
function [7:0] pat(input e3, input [PW-1:0] p);
  pat = (e3 == KS && p == K) ? V : W;
endfunction

// ------------------------------------------------------------------ helpers
function [15:0] crc16_upd(input [15:0] c, input [7:0] d);
  integer j; reg [15:0] x;
  begin
    x = c;
    for (j = 0; j < 8; j = j + 1)
      x = (x[0] ^ d[j]) ? ((x >> 1) ^ 16'ha001) : (x >> 1);
    crc16_upd = x;
  end
endfunction

function [4:0] crc5(input [10:0] d);
  integer i; reg [4:0] c; reg b;
  begin
    c = 5'h1f;
    for (i = 0; i < 11; i = i + 1) begin
      b = d[i] ^ c[4];
      c = {c[3:0], 1'b0} ^ (b ? 5'h05 : 5'h00);
    end
    c = ~c;
    crc5 = {c[0], c[1], c[2], c[3], c[4]};
  end
endfunction

function [2:0] keep_n(input [3:0] k);   // bytes of a contiguous keep
  keep_n = k[3] ? 3'd4 : k[2] ? 3'd3 : k[1] ? 3'd2 : k[0] ? 3'd1 : 3'd0;
endfunction

// ================================================================== host
// packet emitter (host -> PHY -> link)
localparam EK_TOK = 0, EK_HS = 1, EK_DATA = 2;
localparam [2:0] E_IDLE = 0, E_BYTES = 1, E_END = 2, E_DROP = 3, E_CMD = 4;

reg  [2:0]  em;                // emitter / PHY RX state
reg  [1:0]  em_kind;
reg  [3:0]  em_pid;
reg  [3:0]  em_ep;
reg  [3:0]  em_len;            // DATA payload bytes
reg         em_bad;            // DATA with a bad CRC16
reg  [PW-1:0] em_base;
reg  [4:0]  em_idx;
reg  [15:0] em_crc;
reg  [10:0] sof_no;

wire [10:0] tok_d = {em_ep, DEV_ADDR};
wire [10:0] tok_f = (em_pid == R_PID_SOF) ? sof_no : tok_d;
wire [4:0]  em_n  = (em_kind == EK_TOK) ? 5'd3 : (em_kind == EK_HS) ? 5'd1 : em_len + 5'd3;
wire [7:0]  em_payload = pat(em_ep == 4'd3, em_base + em_idx - 1'b1);
wire [15:0] em_crc_x = ~em_crc ^ (em_bad ? 16'h0001 : 16'h0000);
reg  [7:0]  em_byte;
always @(*) begin
  if (em_idx == 0)
    em_byte = {~em_pid, em_pid};
  else if (em_kind == EK_TOK)
    em_byte = (em_idx == 1) ? tok_f[7:0] : {crc5(tok_f), tok_f[10:8]};
  else if (em_idx <= em_len)
    em_byte = em_payload;
  else
    em_byte = (em_idx == em_len + 1) ? em_crc_x[7:0] : em_crc_x[15:8];
end

// PHY TX capture (link -> PHY -> host)
localparam [1:0] PT_IDLE = 0, PT_TX = 1;
reg  [1:0]  pt;
reg         cmd_acc;
reg  [3:0]  tx_pid;
reg  [4:0]  tx_n;              // bytes after the PID (saturating)
reg  [15:0] tx_crc;
reg  [7:0]  tx_kbyte;
reg         tx_khit;
reg         tx_bad;            // a byte differs from the stream pattern
reg  [4:0]  tx_bad_at;
reg         dir_d;

wire bus_valid = !dir && !dir_d;
wire link_cmd  = (pt == PT_IDLE) && (em == E_IDLE) && bus_valid && (phy_do[7:6] != 2'b00) && !phy_stp;
wire link_txcmd = link_cmd && (phy_do[7:6] == 2'b01);

// host transaction FSM
localparam [2:0] H_IDLE = 0, H_TOK = 1, H_DGAP = 2, H_DATA = 3, H_WAIT = 4, H_AGAP = 5, H_ACK = 6;
localparam [1:0] T_IN = 0, T_OUT = 1, T_PING = 2, T_SOF = 3;
reg  [2:0]  hs;
reg  [1:0]  tk;                // transaction kind
reg         te3;               // endpoint: 0 EP1, 1 EP3
reg  [7:0]  gap;               // phy_clk cycles since the bus went idle
reg  [7:0]  wt;                // H_WAIT timer
reg         resp_seen;         // device presented its answer (TXCMD on the bus)
reg         resp_acc;          // ... and the PHY accepted it
reg         need_resp;         // the host packet needs an answer
reg         bad_sent;          // last host DATA had a bad CRC

reg         exp_in  [0:1];     // expected IN toggle
reg         ack_lost [0:1];    // IN: host accepted, ACK lost
reg         tog_out [0:1];
reg         pend    [0:1];     // OUT packet pending (sent, not ACKed)
reg  [3:0]  pend_len [0:1];
reg  [PW-1:0] pos_in  [0:1];   // IN bytes accepted
reg  [PW-1:0] pos_out [0:1];   // OUT bytes ACKed

// recorded OUT byte K (host side): it ends its USB packet
reg         hk_ok = 1'b0, hk_last = 1'b0;

(* anyseq *) wire       c_go, c_rxst, c_rxend, c_rxdrop, c_acc, c_nxt, c_icmd;
(* anyseq *) wire [1:0] c_kind, c_hres;
(* anyseq *) wire       c_ep, c_bad, c_ignack, c_lsj;
(* anyseq *) wire [3:0] c_len;
(* anyseq *) wire [7:0] c_di;

wire tx_accept = (pt == PT_IDLE) && link_txcmd && (c_acc || FULL) && !em_go &&
                 !(RXCMD_IDLE && c_icmd && !FULL);
wire tx_done = (pt == PT_TX) && phy_stp;                 // device packet complete
wire dev_data_ok = tx_done && (tx_pid == R_PID_DATA0 || tx_pid == R_PID_DATA1) &&
                   phy_do != 8'hff && tx_n >= 5'd2 && tx_crc == 16'hb001;
wire [4:0] dlen = tx_n - 5'd2;                           // DATA payload bytes

// host decisions
wire [1:0] kind_now = c_kind;
wire       h_start  = (hs == H_IDLE) && (em == E_IDLE) && (pt == PT_IDLE) && c_go &&
                      (gap >= (LOW ? GAP_LOW : GAP_HH));
wire       in_new   = dev_data_ok && (tx_pid[3] == exp_in[te3]);
// c_hres: 0 accept + ACK, 1 accept + ACK lost, 2 DATA lost (no ACK)
wire [1:0] hres     = (ERR && !FULL) ? c_hres : 2'd0;
wire       in_acc   = (hs == H_WAIT) && (tk == T_IN) && in_new && (hres != 2'd2);
wire       in_ack   = (hs == H_WAIT) && (tk == T_IN) && dev_data_ok && (hres == 2'd0);
wire       out_ack  = (hs == H_WAIT) && (tk == T_OUT) && tx_done && tx_pid == R_PID_ACK &&
                      !(ERR && !FULL && c_ignack);

reg  [2:0] seq_i = 3'd0;               // SCRIPT: next transaction
wire [3:0] seq_n = SEQ[4 * seq_i +: 4];
always @(*) begin
  assume(c_hres != 2'd3);
  if (!FUZZ) assume(!c_bad);
  if (FULL) assume(c_go);
  if (SCRIPT) begin
    assume(c_go && c_kind == seq_n[1:0] && c_ep == seq_n[3]);
    assume((SERR || (c_hres == 2'd0 && !c_ignack)) && !c_bad);
    assume(!c_rxst && c_rxend && !c_rxdrop && !c_icmd && c_acc && c_nxt);
    assume(!c_lsj && c_di == 8'h00);
    if (h_start && c_kind == T_OUT && !pend[c_ep]) assume(c_len == LENS[4 * out_pkts[c_ep][2:0] +: 4]);
  end
end

// emitter start requests
reg        em_go;
reg  [1:0] go_kind;
reg  [3:0] go_pid;
reg  [3:0] go_ep;
reg  [3:0] go_len;
reg        go_bad;
reg  [PW-1:0] go_base;
always @(*) begin
  em_go = 1'b0; go_kind = EK_TOK; go_pid = R_PID_IN; go_ep = 4'd1; go_len = 4'd0;
  go_bad = 1'b0; go_base = 0;
  if (h_start) begin
    em_go  = 1'b1;
    go_pid = (kind_now == T_IN) ? R_PID_IN : (kind_now == T_OUT) ? R_PID_OUT :
             (kind_now == T_PING) ? R_PID_PING : R_PID_SOF;
    go_ep  = c_ep ? 4'd3 : 4'd1;
  end else if (hs == H_DGAP && gap >= GAP_HH && em == E_IDLE && pt == PT_IDLE) begin
    em_go   = 1'b1;
    go_kind = EK_DATA;
    go_pid  = tog_out[te3] ? R_PID_DATA1 : R_PID_DATA0;
    go_ep   = te3 ? 4'd3 : 4'd1;
    go_len  = pend_len[te3];
    go_bad  = c_bad;
    go_base = pos_out[te3];
  end else if (hs == H_AGAP && gap >= GAP_DH && em == E_IDLE && pt == PT_IDLE) begin
    em_go   = 1'b1;
    go_kind = EK_HS;
    go_pid  = R_PID_ACK;
  end
end
// OUT packets: 0..LMAX bytes; bounded run: at most SRC_BYTES bytes in at most
// SRC_FRAMES + 2 packets per endpoint
reg  [3:0] out_pkts [0:1];
always @(*) if (h_start && c_kind == T_OUT && !pend[c_ep]) begin
  assume(c_len <= LMAX);
  assume(pos_out[c_ep] + c_len <= SRC_BYTES);
  assume(out_pkts[c_ep] < SRC_FRAMES + 2);
end

// ------------------------------------------------------------------ PHY + host state
// (phy_clk domain)
wire em_done = (em == E_DROP);                     // dir falls in this cycle

integer i;
always @(posedge phy_clk) begin
  dir_d <= dir;

  // ---- emitter / PHY RX ----
  case (em)
  E_IDLE: begin
    nxt <= 1'b0;
    if (em_go) begin
      dir     <= 1'b1;
      nxt     <= 1'b1;               // RxActive at the turnaround
      di      <= c_di;
      em      <= E_BYTES;
      em_idx  <= 5'd0;
      em_crc  <= 16'hffff;
      em_kind <= go_kind; em_pid <= go_pid; em_ep <= go_ep; em_len <= go_len;
      em_bad  <= go_bad;  em_base <= go_base;
    end else if (RXCMD_IDLE && c_icmd && pt == PT_IDLE && !FULL) begin
      dir <= 1'b1;                   // RXCMD only burst
      nxt <= 1'b0;
      di  <= c_di;
      em  <= E_CMD;
    end
  end
  E_CMD: begin                       // one RXCMD (RxActive = 0), then dir fall
    nxt <= 1'b0;
    di  <= {2'b01, 2'b00, 2'b11, 2'b00};  // ID = 1, RxEvent 00, VBUS valid, squelch
    em  <= E_DROP;
  end
  E_BYTES: begin
    if (c_rxst && !FULL) begin       // RXCMD, RxActive = 1
      nxt <= 1'b0;
      di  <= {2'b01, 2'b01, 2'b11, 1'b0, c_lsj};
    end else begin
      nxt    <= 1'b1;
      di     <= em_byte;
      em_idx <= em_idx + 1'b1;
      if (em_kind == EK_DATA && em_idx != 0 && em_idx <= em_len)
        em_crc <= crc16_upd(em_crc, em_byte);
      if (em_idx + 1'b1 == em_n) em <= E_END;
    end
  end
  E_END: begin
    if (c_rxdrop) begin              // dir falls without an RxActive = 0 RXCMD
      dir <= 1'b0;
      nxt <= 1'b0;
      em  <= E_IDLE;
    end else begin
      nxt <= 1'b0;
      di  <= {2'b01, (c_rxend || FULL) ? 2'b00 : 2'b01, 2'b11, 1'b0, c_lsj};
      if (c_rxend || FULL) em <= E_DROP;
    end
  end
  E_DROP: begin
    dir <= 1'b0;
    nxt <= 1'b0;
    em  <= E_IDLE;
  end
  default: em <= E_IDLE;
  endcase

  // ---- PHY TX (link -> PHY) ----
  case (pt)
  PT_IDLE: begin
    if (tx_accept) begin
      nxt     <= 1'b1;               // consumes the TXCMD in the next cycle
      pt      <= PT_TX;
      cmd_acc <= 1'b0;
      tx_pid  <= phy_do[3:0];
      tx_n    <= 5'd0;
      tx_crc  <= 16'hffff;
      tx_khit <= 1'b0;
      tx_bad  <= 1'b0;
    end
  end
  PT_TX: begin
    if (phy_stp) begin
      nxt <= 1'b0;
      pt  <= PT_IDLE;
    end else begin
      if (nxt) begin
        if (!cmd_acc)
          cmd_acc <= 1'b1;
        else begin
          if (tx_n != 5'h1f) tx_n <= tx_n + 1'b1;
          tx_crc <= crc16_upd(tx_crc, phy_do);
          if (te3 == KS && pos_in[te3] + tx_n == K) begin
            tx_kbyte <= phy_do;
            tx_khit  <= 1'b1;
          end
          // payload byte other than the expected one (CRC bytes excluded
          // at the end of the packet: tx_bad_at = index of the first bad byte)
          if (!tx_bad && phy_do != pat(te3, pos_in[te3] + tx_n)) begin
            tx_bad    <= 1'b1;
            tx_bad_at <= tx_n;
          end
        end
      end
      nxt <= c_nxt || FULL;
    end
  end
  default: pt <= PT_IDLE;
  endcase

  // ---- bus idle time ----
  if (dir || pt != PT_IDLE || em != E_IDLE)
    gap <= 8'd0;
  else if (gap != 8'hff)
    gap <= gap + 1'b1;
  if (tx_done || em_done)
    gap <= 8'd0;

  // ---- host ----
  case (hs)
  H_IDLE: if (h_start) begin
    tk  <= kind_now;
    te3 <= c_ep;
    hs  <= H_TOK;
    if (kind_now == T_OUT && !pend[c_ep]) begin
      pend[c_ep]     <= 1'b1;
      pend_len[c_ep] <= c_len;
      out_pkts[c_ep] <= out_pkts[c_ep] + 1'b1;
    end
    if (kind_now == T_SOF) sof_no <= sof_no + 1'b1;
    seq_i <= (seq_i == NSEQ - 1) ? 3'd0 : seq_i + 1'b1;
  end
  H_TOK: if (em_done || (em == E_END && c_rxdrop)) begin
    wt        <= 8'd0;
    resp_seen <= 1'b0;
    resp_acc  <= 1'b0;
    bad_sent  <= 1'b0;
    need_resp <= (tk == T_IN || tk == T_PING);
    hs        <= (tk == T_OUT) ? H_DGAP : (tk == T_SOF) ? H_IDLE : H_WAIT;
  end
  H_DGAP: if (em_go) begin
    hs       <= H_DATA;
    bad_sent <= go_bad;
    if (te3 == KS && K >= go_base && K - go_base < go_len) begin
      hk_ok   <= 1'b1;
      hk_last <= (K - go_base == go_len - 1'b1);
    end
  end
  H_DATA: if (em_done || (em == E_END && c_rxdrop)) begin
    wt        <= 8'd0;
    resp_seen <= 1'b0;
    resp_acc  <= 1'b0;
    need_resp <= !bad_sent;
    hs        <= H_WAIT;
  end
  H_WAIT: begin
    // response time: cycles in which the link owns the bus
    if (wt != 8'hff && !dir && !dir_d) wt <= wt + 1'b1;
    if (link_txcmd) resp_seen <= 1'b1;
    if (tx_accept)  resp_acc  <= 1'b1;
    if (tx_done) begin
      hs <= H_IDLE;
      if (tk == T_IN && dev_data_ok) begin
        if (in_acc) begin
          pos_in[te3]   <= pos_in[te3] + dlen;
          exp_in[te3]   <= !exp_in[te3];
          ack_lost[te3] <= (hres == 2'd1);
        end else if (!in_new && hres == 2'd0)
          ack_lost[te3] <= 1'b0;          // duplicate ACKed
        if (hres == 2'd0) hs <= H_AGAP;
      end
      if (out_ack) begin
        pend[te3]    <= 1'b0;
        tog_out[te3] <= !tog_out[te3];
        pos_out[te3] <= pos_out[te3] + pend_len[te3];
      end
    end else if (!resp_seen && pt == PT_IDLE && wt >= HTO)
      hs <= H_IDLE;                       // timeout
  end
  H_AGAP: if (em_go) hs <= H_ACK;
  H_ACK:  if (em_done || (em == E_END && c_rxdrop)) hs <= H_IDLE;
  default: hs <= H_IDLE;
  endcase
end

// initial host / PHY state: idle bus, toggles DATA0 (after SET_CONFIGURATION)
initial begin
  dir = 1'b0; nxt = 1'b0; di = 8'h00; dir_d = 1'b0;
  em = E_IDLE; pt = PT_IDLE; hs = H_IDLE; gap = 8'd0; wt = 8'd0;
  em_idx = 0; em_crc = 16'hffff; em_kind = 0; em_pid = 0; em_ep = 0; em_len = 0;
  em_bad = 0; em_base = 0; sof_no = 11'd100;
  cmd_acc = 0; tx_pid = 0; tx_n = 0; tx_crc = 16'hffff; tx_kbyte = 0; tx_khit = 0;
  tx_bad = 0; tx_bad_at = 0;
  tk = 0; te3 = 0; resp_seen = 0; resp_acc = 0; need_resp = 0; bad_sent = 0;
  for (i = 0; i < 2; i = i + 1) begin
    exp_in[i] = 1'b0; ack_lost[i] = 1'b0; tog_out[i] = 1'b0; pend[i] = 1'b0;
    pend_len[i] = 4'd0; pos_in[i] = 0; pos_out[i] = 0; out_pkts[i] = 4'd0;
  end
end

// ================================================================== AXI-S sources (clk)
(* anyseq *) wire [1:0]  c_sv, c_sl;
(* anyseq *) wire [7:0]  c_sk;
(* anyseq *) wire [2:0]  c_busy, c_rdy;

reg  [PW-1:0] src_pos [0:1];
reg  [3:0]    src_beats [0:1];        // beats in the current frame
reg  [3:0]    src_frames [0:1];       // frames started
reg           rk_ok = 1'b0, rk_last = 1'b0;
reg  [7:0]    rk_val = 8'd0;

genvar g;
generate for (g = 0; g < 2; g = g + 1) begin : src
  localparam S = 2 * g;               // stream 0 / 2
  wire        acc  = src_valid[S] && src_ready[S];
  wire [2:0]  nb   = keep_n(src_keep[4*S +: 4]);
  wire [3:0]  ld_keep = c_sk[4*g +: 4];
  // beat index (in its frame) and stream position of a beat loaded now
  wire [3:0]  ld_idx = acc ? (src_last[S] ? 4'd0 : src_beats[g] + 1'b1) : src_beats[g];
  wire [PW-1:0] ld_pos = acc ? src_pos[g] + nb : src_pos[g];
  wire [31:0] ld_data = {pat(g, ld_pos + 2'd3), pat(g, ld_pos + 2'd2),
                         pat(g, ld_pos + 2'd1), pat(g, ld_pos)};
  // frame (index) of a beat loaded now, its FRM entry
  wire [3:0]  ld_frame = src_frames[g] + (acc && src_last[S]);
  wire [2:0]  frm_i = g ? (3'd7 - ld_frame[2:0]) : ld_frame[2:0];
  wire [7:0]  frm_g = FRM[8 * frm_i +: 8];
  // SCRIPT: bytes of that frame
  wire [PW-1:0] frm_b = {frm_g[3:2], 2'b00} + frm_g[1:0] + 1'b1;
  // bounded traffic: at most SRC_BYTES bytes in at most SRC_FRAMES frames.
  // SCRIPT stops only between frames (a frame cut by the byte bound would
  // hold the stream arbiter forever: no other stream is served)
  wire        stop = SCRIPT ? (ld_idx == 0 && (ld_pos + frm_b > SRC_BYTES || ld_frame >= SRC_FRAMES)) :
                              (ld_pos + 3'd4 > SRC_BYTES || (ld_idx == 0 && ld_frame >= SRC_FRAMES));
  always @(*) begin
    // keep 4'hf except on the last beat; frames of at most FMAX beats
    if (!c_sl[g]) assume(ld_keep == 4'hf);
    else assume(ld_keep == 4'h1 || ld_keep == 4'h3 || ld_keep == 4'h7 || ld_keep == 4'hf);
    if (FMAX != 0 && ld_idx >= FMAX - 1) assume(c_sl[g]);
    if (stop) assume(!c_sv[g]);
    // full utilization: always valid while the bounded run has data left
    // (an unconditional assume contradicts the bound: no trace past it)
    if (FULL && !stop) assume(c_sv[g]);
    if (SCRIPT) begin
      // frames from FRM (stream 2 walks the table backwards); LOW: a beat
      // every 4th clk edge
      if (!LOW || sys_ph == 2'd0) assume(c_sv[g] || stop);
      else assume(!c_sv[g]);
      assume(c_sl[g] == (ld_idx == {2'b00, frm_g[3:2]}));
      if (c_sl[g]) assume(ld_keep == (frm_g[1:0] == 2'd0 ? 4'h1 : frm_g[1:0] == 2'd1 ? 4'h3 :
                                       frm_g[1:0] == 2'd2 ? 4'h7 : 4'hf));
    end
  end
  always @(posedge sys_clk) begin
    if (!src_valid[S] || src_ready[S]) begin
      src_valid[S]          <= c_sv[g];
      src_data[32*S +: 32]  <= ld_data;
      src_keep[4*S +: 4]    <= ld_keep;
      src_last[S]           <= c_sl[g];
    end
    if (acc) begin
      src_pos[g]   <= src_pos[g] + nb;
      src_beats[g] <= src_last[S] ? 4'd0 : src_beats[g] + 1'b1;
      if (src_last[S]) src_frames[g] <= src_frames[g] + 1'b1;
    end
  end
  initial begin
    src_valid[S] = 1'b0; src_last[S] = 1'b0; src_data[32*S +: 32] = 0;
    src_keep[4*S +: 4] = 4'hf; src_pos[g] = 0; src_beats[g] = 0; src_frames[g] = 0;
  end
end endgenerate
// record source byte K of stream KS
wire          rk_acc = KS ? (src_valid[2] && src_ready[2]) : (src_valid[0] && src_ready[0]);
wire [31:0]   rk_d   = KS ? src_data[95:64] : src_data[31:0];
wire [3:0]    rk_k   = KS ? src_keep[11:8] : src_keep[3:0];
wire          rk_l   = KS ? src_last[2] : src_last[0];
wire [PW-1:0] rk_pos = src_pos[KS];
wire [PW-1:0] rk_off = K - rk_pos;
wire [2:0]    rk_nb  = keep_n(rk_k);
always @(posedge sys_clk) begin
  if (rk_acc && K >= rk_pos && rk_off < rk_nb) begin
    rk_ok   <= 1'b1;
    rk_val  <= rk_d[8*rk_off[1:0] +: 8];
    rk_last <= rk_l && (rk_off == rk_nb - 1'b1);
  end
end

initial begin
  src_valid[1] = 1'b0; src_last[1] = 1'b0; src_data[63:32] = 0; src_keep[7:4] = 4'hf;
end

// ================================================================== AXI-S sinks (clk)
reg  [PW-1:0] snk_pos [0:1];
always @(posedge sys_clk) begin
  sys_ph    <= sys_ph + 1'b1;
  snk_busy  <= (FULL || SCRIPT) ? 3'b010 : (c_busy | 3'b010);
  snk_ready <= (FULL || (SCRIPT && !LOW)) ? 3'b111 :
               (SCRIPT && LOW) ? ((sys_ph == 2'd1) ? 3'b111 : 3'b010) :
               (c_rdy | 3'b010);
end
initial begin snk_busy = 3'b111; snk_ready = 3'b000; snk_pos[0] = 0; snk_pos[1] = 0; end

wire [2:0] snk_nb = keep_n(snk_keep);
generate for (g = 0; g < 2; g = g + 1) begin : snk
  localparam S = 2 * g;
  wire acc = snk_valid[S] && snk_ready[S];
  always @(posedge sys_clk) if (acc) snk_pos[g] <= snk_pos[g] + snk_nb;
end endgenerate

// sink protocol history (E)
reg        sv_d = 1'b0, sl_d = 1'b0;
reg  [2:0] svv_d = 3'b000, srdy_d = 3'b000;
reg [31:0] sd_d = 0;
reg  [3:0] sk_d = 0;
reg        sys_seen = 1'b0;
always @(posedge sys_clk) begin
  svv_d <= snk_valid; srdy_d <= snk_ready; sl_d <= snk_last; sd_d <= snk_data; sk_d <= snk_keep;
  sys_seen <= 1'b1;
end

// ================================================================== CDC monitors (gclk)
// C2: gray pointers
reg [5:0] g_cnf_w, g_cnf_r, g_upd_w, g_upd_r;
always @(posedge gclk) begin
  g_cnf_w <= p_cnf_wgray; g_cnf_r <= p_cnf_rgray;
  g_upd_w <= p_upd_wgray; g_upd_r <= p_upd_rgray;
end

// C3: FIFO RAM write -> capture separation, symbolic slot per FIFO
(* anyconst *) reg [4:0] cnf_slot, upd_slot;
reg cnf_pend = 1'b0, upd_pend = 1'b0;
wire cnf_w = sys_en && p_cnf_winc && p_cnf_waddr[4:0] == cnf_slot;   // cnffifo written in clk
wire cnf_r = phy_en && p_cnf_rinc && p_cnf_raddr[4:0] == cnf_slot;   // captured in phy_clk
wire upd_w = phy_en && p_upd_winc && p_upd_waddr[4:0] == upd_slot;
wire upd_r = sys_en && p_upd_rinc && p_upd_raddr[4:0] == upd_slot;
always @(posedge gclk) begin
  cnf_pend <= cnf_w || (cnf_pend && !phy_en);
  upd_pend <= upd_w || (upd_pend && !sys_en);
end

// C4: message integrity, symbolic message index per FIFO
(* anyconst *) reg [5:0] cnf_k, upd_k;
reg  [5:0]  cnf_wn = 0, cnf_rn = 0, upd_wn = 0, upd_rn = 0;
reg  [13:0] cnf_kd = 0, upd_kd = 0;
reg         cnf_kv = 1'b0, upd_kv = 1'b0;
wire cnf_in  = p_cnf_iv && p_cnf_ir, cnf_out = p_cnf_ov && p_cnf_or;
wire upd_in  = p_upd_iv && p_upd_ir, upd_out = p_upd_ov && p_upd_or;
always @(posedge sys_clk) if (cnf_in) begin
  cnf_wn <= cnf_wn + 1'b1;
  if (cnf_wn == cnf_k) begin cnf_kd <= p_cnf_id; cnf_kv <= 1'b1; end
end
always @(posedge phy_clk) if (cnf_out) cnf_rn <= cnf_rn + 1'b1;
always @(posedge phy_clk) if (upd_in) begin
  upd_wn <= upd_wn + 1'b1;
  if (upd_wn == upd_k) begin upd_kd <= p_upd_id; upd_kv <= 1'b1; end
end
always @(posedge sys_clk) if (upd_out) upd_rn <= upd_rn + 1'b1;

// ================================================================== properties
wire [PW-1:0] in_base = pos_in[te3];
wire [PW-1:0] in_off  = K - in_base;
wire          in_hasK = (te3 == KS) && (K >= in_base) && (in_off < dlen);

always @(*) begin
  if (!f_init) begin
    // ---------------- model limit: BRAM storage windows (all tasks)
    assert(!p_bram_oob);

    // ---------------- A: OUT data (sink side, at clk edges)
    if (CK_A && sys_en) begin
      for (i = 0; i < 4; i = i + 1) begin
        if (snk_valid[0] && snk_ready[0] && i < snk_nb) begin
          assert(snk_data[8*i +: 8] == pat(1'b0, snk_pos[0] + i));
          if (!KS && snk_pos[0] + i == K)
            assert(hk_ok && hk_last == (snk_last && i == snk_nb - 1));
        end
        if (snk_valid[2] && snk_ready[2] && i < snk_nb) begin
          assert(snk_data[8*i +: 8] == pat(1'b1, snk_pos[1] + i));
          if (KS && snk_pos[1] + i == K)
            assert(hk_ok && hk_last == (snk_last && i == snk_nb - 1));
        end
      end
      if (snk_valid[0] && snk_ready[0])
        assert(snk_pos[0] + snk_nb <= pos_out[0] + (pend[0] ? pend_len[0] : 4'd0));
      if (snk_valid[2] && snk_ready[2])
        assert(snk_pos[1] + snk_nb <= pos_out[1] + (pend[1] ? pend_len[1] : 4'd0));
      assert(!(snk_valid[1]));
    end

    // ---------------- B: IN data (host side, at phy_clk edges)
    if (CK_B && phy_en && in_acc) begin
      assert(pos_in[te3] + dlen <= src_pos[te3]);
      // every payload byte = source byte at its stream position
      assert(!tx_bad || tx_bad_at >= dlen);
      if (in_hasK) begin
        assert(rk_ok);
        assert(tx_khit && tx_kbyte == rk_val);
        assert((in_off == dlen - 1'b1) == rk_last);
      end
    end

    // ---------------- C: CDC
    if (CK_C) begin
      assert(!p_bram_coll);                                        // C1
      assert($countones(p_cnf_wgray ^ g_cnf_w) <= 1);              // C2
      assert($countones(p_cnf_rgray ^ g_cnf_r) <= 1);
      assert($countones(p_upd_wgray ^ g_upd_w) <= 1);
      assert($countones(p_upd_rgray ^ g_upd_r) <= 1);
      if (cnf_r) assert(!cnf_pend && !cnf_w);                      // C3
      if (upd_r) assert(!upd_pend && !upd_w);
      if (phy_en && cnf_out && cnf_rn == cnf_k)                    // C4
        assert(cnf_kv && p_cnf_od == cnf_kd);
      if (sys_en && upd_out && upd_rn == upd_k)
        assert(upd_kv && p_upd_od == upd_kd);
    end

    // ---------------- D: USB protocol (phy_clk edges)
    if (CK_D && phy_en) begin
      // D1: answers only when expected, in time, once
      if (link_txcmd) assert(hs == H_WAIT && need_resp && !resp_acc);
      if (link_txcmd && !resp_seen) assert(wt < RESP_MAX);
      if (hs == H_WAIT && need_resp && !resp_seen) assert(wt < RESP_MAX);
      if (tx_done) begin
        if (tk == T_IN)
          assert(dev_data_ok || tx_pid == R_PID_NAK);
        else
          assert(tx_pid == R_PID_ACK || tx_pid == R_PID_NAK);
        assert(phy_do != 8'hff);
        // D2: toggle
        if (tk == T_IN && dev_data_ok)
          assert(tx_pid[3] == (exp_in[te3] ^ ack_lost[te3]));
      end
      if (tx_done && tk == T_IN && (tx_pid == R_PID_DATA0 || tx_pid == R_PID_DATA1))
        assert(dev_data_ok);
      // D4: link stays in HS
      if (link_cmd) assert(phy_do[7:6] == 2'b01 && phy_do[3:0] != 4'h0);
      assert(!usb_bus_reset);
      assert(p_hs);
    end

    // ---------------- E: sink AXI-S protocol (clk edges)
    if (CK_E && sys_en && sys_seen) begin
      if (svv_d[0] && !srdy_d[0]) assert(snk_valid[0]);
      if (svv_d[2] && !srdy_d[2]) assert(snk_valid[2]);
      if ((svv_d[0] && !srdy_d[0]) || (svv_d[2] && !srdy_d[2]))
        assert(snk_data == sd_d && snk_last == sl_d && snk_keep == sk_d);
      if (snk_valid != 3'b000) begin
        assert(snk_valid == 3'b001 || snk_valid == 3'b100);
        if (!snk_last) assert(snk_keep == 4'hf);
        else assert(snk_keep == 4'h1 || snk_keep == 4'h3 || snk_keep == 4'h7 || snk_keep == 4'hf);
      end
    end
  end
end

// ------------------------------------------------------------------ reach
always @(*) if (CK_REACH)
  assert(!(pos_in[0] != 0 && pos_in[1] != 0 && snk_pos[0] != 0 && snk_pos[1] != 0));

// ------------------------------------------------------------------ covers
generate if (CK_COVER) begin : cov
  always @(*) begin
    cover(in_acc && in_hasK);                         // IN data checked at K
    cover(in_acc && te3 == 1'b0);
    cover(in_acc && te3 == 1'b1);
    cover(sys_en && snk_valid[0] && snk_ready[0]);    // OUT EP1 delivered
    cover(sys_en && snk_valid[2] && snk_ready[2]);    // OUT EP3 delivered
    cover(out_ack && te3 == 1'b0);
    cover(out_ack && te3 == 1'b1);
    cover(tx_done && tk == T_IN && tx_pid == R_PID_NAK);
    cover(pos_in[0] != 0 && pos_in[1] != 0 && snk_pos[0] != 0 && snk_pos[1] != 0);
  end
end endgenerate

endmodule
