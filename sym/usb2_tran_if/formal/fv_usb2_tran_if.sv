// Formal harness for usb2_tran_if (SymbiYosys).
//
// usb2_tran_if sits after usb2_phy_chirp: it gets the RX stream the PHY
// layer produces (PID check, CRC5 / CRC16 check and the address filter are
// done there) and answers the host on axis_usb_tx_*.
//
// Environment
//   * reset in cycle 0 only. cfg_usb_highspeed: constant.
//   * Host + PHY RX (axis_usb_rx_*), in the format usb2_phy_chirp emits:
//       token      1 beat {EP, PID}, last          (OUT IN SETUP PING)
//       handshake  1 beat {0, PID}, last
//       DATA       {0, PID} then N payload beats (N <= MAXN), last on the
//                  final beat, error on it for a CRC16 / RX error
//     Beats of a packet may have gaps. A new packet starts >= G_MIN cycles
//     after the previous host packet and after the device's last TX byte,
//     never while the device transmits, and while the host waits for a
//     response (after IN, PING or a DATA packet) only once the response is
//     over or T_HOST cycles passed without one (host timeout).
//     Sequence rules of a compliant host: after OUT / SETUP comes DATA
//     (SETUP: DATA0, 8 bytes), ACK only right after a good device DATA
//     packet, SETUP only to EP0, no NAK / STALL / NYET from the host.
//     FUZZ = 1 adds single protocol errors as they appear when a packet
//     is lost or damaged on the bus: DATA without a token (lost token),
//     a token instead of the DATA after OUT / SETUP (lost DATA), SETUP DATA
//     of other length / DATA1, ACK / NAK / STALL / NYET outside of an IN
//     transaction (an ACK only where no IN is open in the device, i.e. not
//     right after a stray DATA that follows a device DATA packet).
//     SETUP_ANY = 1: SETUP to EP != 0. ISO = 1: DATA2 / MDATA.
//     RXE = 1: tokens / handshakes the PHY flagged with RxError
//     (usb2_phy_chirp RX_HOLD_LAST: the beat with error, at the end of the
//     packet), anywhere a packet may start: the device ignores them (no
//     response; an open transaction ends, an ACK is not taken).
//   * PHY TX: ready free; if it takes a byte while valid is low (underrun)
//     it flushes (ready = 1) up to the last byte, the packet is damaged.
//   * mmfifo: the BRAM port of usb2_ulpi_usbeps: writes always ready, a
//     read gives rb_valid the next cycle, one read result pending at most.
//     The harness keeps the RAM (4 KB, arbitrary initial content).
//   * updfifo_ready free, low for at most UPD_STALL cycles in a row.
//   * cnffifo: frontend messages, AXI-S, never for EP0. STALL_MSG = 1 adds
//     stall / unstall messages (10x...). For the tracked endpoint FE the
//     returned / added length keeps the FIFO within its size.
//   * endpoint config ROM as in usb2_ulpi_usbeps (EP0, 1, 3 OUT; EP0..3 IN)
//
// Tracked bulk endpoint FE (parameter: 5'h01 EP1 OUT, 5'h11 EP1 IN, ...).
// The model starts from the DUT RAM content for FE in cycle 1 (probes, the
// RAMs are not reset), then follows the bus: toggle, stall, free / filled
// length (DW, z-format) and ring pointer of FE.
//
// Property groups (CHECK bit mask)
//   A (0x01) interface protocol
//     A1 axis_usb_tx: AXI-S (valid held, data / last / error stable)
//     A2 updfifo: AXI-S
//     A3 mmfifo: AXI-S
//     A4 TX packet framing: first byte {0, PID} with a device PID
//        (DATA0/1, ACK, NAK, STALL), handshake = 1 byte, no error flag
//     A5 no TX underrun with the 1-cycle BRAM
//     A6 no BRAM write while a read result is pending (BRAM output)
//   B (0x02) transaction responses (any endpoint)
//     B1 the device transmits only as the response to IN, PING or a DATA
//        packet that follows OUT / SETUP, once per transaction, never to a
//        DATA with CRC error, a DATA without token, a handshake, a token
//        alone, DATA2 / MDATA, SETUP to EP != 0
//     B2 IN -> DATA0/1 / NAK / STALL, PING -> ACK / NAK / STALL,
//        OUT DATA -> ACK / NAK / STALL, SETUP DATA0 (8 B) to EP0 -> ACK
//     B3 response starts within T_RESP cycles after the host packet
//     B4 no TX while the host transmits
//   C (0x04) bulk endpoint FE against the model
//     C1 STALL iff halted; IN: NAK iff no data, else DATA with the toggle;
//        OUT: toggle mismatch -> ACK, data dropped (retransmission of a
//        packet whose ACK was lost); new data -> ACK only if it fits, NAK
//        only if it does not fit with one spare DW (the RTL keeps one);
//        PING -> ACK iff space
//     C2 OUT: header / payload written to the FE ring at the model
//        position (payload byte K checked), inside the free space, nothing
//        written for a dropped packet header; no write into the FE ring
//        outside an OUT transaction on FE
//     C3 IN: header read at the model position, payload read sequentially
//        (ring wrap); the packet has the header length; a packet without
//        ACK is sent again from the same place with the same toggle
//     C4 updfifo for FE: one {len, FE} message per accepted packet
//        (OUT: on the ACK, IN: on the host ACK), reset messages only while a
//        reset of FE (SET_CONFIGURATION / CLEAR_FEATURE) is in progress
//     C5 after SET_CONFIGURATION / CLEAR_FEATURE(HALT, FE) completes FE is
//        DATA0, not halted, FIFO empty, ring at 0
//   D (0x08) control endpoint / enumeration (request decoded by the model)
//     D1 unsupported request: never data / ZLP to an EP0 IN until the next
//        SETUP: STALL (NAK while the stall is being registered)
//     D2 supported request: no STALL (descriptor / vendor lookups may),
//        DATA starts with DATA1 and alternates, <= 64 bytes per packet,
//        <= wLength in total, status stage: ZLP DATA1 / OUT ZLP ACKed
//     D3 GET_STATUS: min(wLength, 2) zero bytes; GET_CONFIGURATION:
//        min(wLength, 1) byte = configuration value
//     D4 cfg_usb_addr changes only when the status stage of SET_ADDRESS is
//        ACKed by the host, to wValue
//     D5 cfg_usb_configured follows completed SET_CONFIGURATION requests
//   covers (0x80)
`default_nettype none
module fv_usb2_tran_if #(
    parameter [15:0] CHECK     = 16'h000f,
    parameter [4:0]  FE        = 5'h01,
    parameter        FUZZ      = 1,
    parameter        SETUP_ANY = 1,
    parameter        ISO       = 0,
    parameter        STALL_MSG = 0,
    parameter        STALL_EP0 = 0,     // 1: stall / unstall messages also for EP0 OUT / IN
    parameter        MAXN      = 9,     // host DATA payload <= MAXN
    parameter        MAXIN     = 9,     // FE IN packets <= MAXIN bytes
    parameter        T_RESP    = 12,
    parameter        T_HOST    = 16,
    parameter        G_MIN     = 3,
    parameter        UPD_STALL = 3,
    parameter        REQ_SET   = 0,     // 1: SETUP data is one of the requests of req_byte()
    parameter        EASY      = 0,     // 1: PHY / frontends always ready, no cnffifo, no beat gaps
    parameter        RXE       = 1      // 1: flagged (RxError) tokens / handshakes, see the header
)(
    input  wire        clk,
    // host / PHY RX choices
    input  wire        c_start,
    input  wire [3:0]  c_pid,
    input  wire [3:0]  c_ep,
    input  wire [3:0]  c_len,
    input  wire        c_err,
    input  wire        c_beat,
    input  wire [7:0]  c_byte,
    // PHY TX ready
    input  wire        c_txr,
    // frontends
    input  wire        c_updr,
    input  wire        c_cnfv,
    input  wire [13:0] c_cnfd
);

localparam CK_A = CHECK[0], CK_B = CHECK[1], CK_C = CHECK[2], CK_D = CHECK[3];
localparam CK_COVER = CHECK[7], CK_COV_ST = CHECK[8];

`include "usb_enums.vh"

(* anyconst *) reg       cfg_hs;
(* anyconst *) reg [3:0] K;            // checked payload byte position

reg init = 1'b1;
always @(posedge clk) init <= 1'b0;
wire rst = init;
reg cyc1 = 1'b0;                       // first cycle after reset
always @(posedge clk) cyc1 <= init;

// ------------------------------------------------------------------ helpers
function is_tok(input [3:0] p);
  is_tok = (p == R_PID_OUT) || (p == R_PID_IN) || (p == R_PID_SETUP) || (p == R_PID_PING);
endfunction
function is_dat01(input [3:0] p);
  is_dat01 = (p == R_PID_DATA0) || (p == R_PID_DATA1);
endfunction
function is_datx(input [3:0] p);
  is_datx = (p == R_PID_DATA2) || (p == R_PID_MDATA);
endfunction
function is_hsk(input [3:0] p);
  is_hsk = (p == R_PID_ACK) || (p == R_PID_NAK) || (p == R_PID_STALL) || (p == R_PID_NYET);
endfunction

// endpoint configuration ROM of usb2_ulpi_usbeps {ramoffset/64, fifo/64-1, maxsz/4-1}
function [19:0] epcfg(input [4:0] a);
  case (a)
  5'h00:   epcfg = {6'd0,  5'd2,  9'd15};
  5'h01:   epcfg = {6'd3,  5'd8,  9'd127};
  5'h03:   epcfg = {6'd12, 5'd19, 9'd127};
  5'h10:   epcfg = {6'd0,  5'd2,  9'd15};
  5'h11:   epcfg = {6'd32, 5'd8,  9'd127};
  5'h12:   epcfg = {6'd41, 5'd2,  9'd15};
  5'h13:   epcfg = {6'd44, 5'd19, 9'd127};
  default: epcfg = 20'h0;
  endcase
endfunction

localparam [19:0] FE_CFG  = epcfg(FE);
localparam integer FE_BASE = FE_CFG[19:14] * 64;          // bytes
localparam integer FE_SIZE = (FE_CFG[13:9] + 1) * 16;     // DW
localparam         FE_IN   = FE[4];

function [9:0] radd(input [9:0] p, input [9:0] d);       // ring add (d < FE_SIZE)
  reg [10:0] s;
  begin
    s = {1'b0, p} + {1'b0, d};
    radd = (s >= FE_SIZE) ? (s - FE_SIZE) : s[9:0];
  end
endfunction
function [11:0] dwa(input [9:0] dw);                      // byte address of a ring DW
  dwa = FE_BASE + {dw, 2'b00};
endfunction
function [9:0] ndw(input [7:0] n);                        // DWs of a packet with header
  ndw = (({2'b00, n} + 10'd3) >> 2) + 10'd1;
endfunction
function in_fe_ring(input [11:0] a);
  in_fe_ring = (a >= FE_BASE) && (a < FE_BASE + 4 * FE_SIZE);
endfunction

// ------------------------------------------------------------------ DUT
wire [7:0]  rx_data;
wire        rx_valid, rx_last, rx_error;
wire [7:0]  tx_data;
wire        tx_valid, tx_last, tx_error, tx_ready;
wire [6:0]  cfg_usb_addr;
wire        cfg_usb_configured;
wire [4:0]  cfg_ep_addr;
wire [19:0] cfg_word = epcfg(cfg_ep_addr);
wire [11:0] mmfifo_addr;
wire [7:0]  mmfifo_data;
wire        mmfifo_wr, mmfifo_valid, mmfifo_tag, mmfifo_ready;
wire        mmfifo_rb_ready;
reg         rb_valid;
reg  [7:0]  rb_data;
reg         rb_tag;
wire        updfifo_valid, updfifo_ready;
wire [13:0] updfifo_data;
reg         cnf_v;
reg  [13:0] cnf_d;
wire        cnffifo_ready;

usb2_tran_if dut (
    .clk(clk), .reset(rst),
    .cfg_usb_highspeed(cfg_hs),
    .cfg_usb_addr(cfg_usb_addr), .cfg_usb_configured(cfg_usb_configured),
    .cfg_ep_addr(cfg_ep_addr),
    .cfg_ep_ramoffset(cfg_word[19:14]), .cfg_ep_fifozsz(cfg_word[13:9]),
    .axis_usb_rx_data(rx_data), .axis_usb_rx_valid(rx_valid),
    .axis_usb_rx_last(rx_last), .axis_usb_rx_error(rx_error),
    .axis_usb_tx_data(tx_data), .axis_usb_tx_valid(tx_valid),
    .axis_usb_tx_last(tx_last), .axis_usb_tx_error(tx_error),
    .axis_usb_tx_ready(tx_ready),
    .mmfifo_addr(mmfifo_addr), .mmfifo_data(mmfifo_data), .mmfifo_wr(mmfifo_wr),
    .mmfifo_valid(mmfifo_valid), .mmfifo_tag(mmfifo_tag), .mmfifo_ready(mmfifo_ready),
    .mmfifo_rb_ready(mmfifo_rb_ready), .mmfifo_rb_valid(rb_valid),
    .mmfifo_rb_data(rb_data), .mmfifo_rb_tag(rb_tag),
    .updfifo_valid(updfifo_valid), .updfifo_data(updfifo_data), .updfifo_ready(updfifo_ready),
    .cnffifo_valid(cnf_v), .cnffifo_data(cnf_d), .cnffifo_ready(cnffifo_ready),
    .debug_state(), .debug2()
);

// DUT endpoint RAMs (connected in probes.ys after flatten), entry e:
//   ep_stat      {offptr[10:2], toggle}            p_es_all[10e +: 10]
//   ep_fifo_stat {length[11:2], nyet, stall}       p_ef_all[12e +: 12]
(* keep *) wire [319:0] p_es_all;
(* keep *) wire [383:0] p_ef_all;
wire [9:0]  p_epstat = p_es_all[FE*10 +: 10];
wire [11:0] p_epfifo = p_ef_all[FE*12 +: 12];

// ------------------------------------------------------------------ BRAM (mmfifo)
reg  [7:0] ram [0:4095];
wire mm_acc  = mmfifo_valid && mmfifo_ready;
wire mm_wacc = mm_acc && mmfifo_wr;
wire mm_racc = mm_acc && !mmfifo_wr;
assign mmfifo_ready = mmfifo_wr ? 1'b1 : (!rb_valid || mmfifo_rb_ready);
always @(posedge clk) begin
  if (mm_wacc) ram[mmfifo_addr] <= mmfifo_data;
  if (mm_racc) begin
    rb_data <= ram[mmfifo_addr];
    rb_tag  <= mmfifo_tag;
  end
  if (rst) rb_valid <= 1'b0;
  else begin
    if (rb_valid && mmfifo_rb_ready) rb_valid <= 1'b0;
    if (mm_racc)                     rb_valid <= 1'b1;
  end
end

// ------------------------------------------------------------------ updfifo sink
reg [3:0] upd_wait = 0;
always @(posedge clk) upd_wait <= (rst || !updfifo_valid || updfifo_ready) ? 4'd0 : upd_wait + 1'b1;
assign updfifo_ready = c_updr;
always @* if (upd_wait >= UPD_STALL) assume(c_updr);
wire upd_acc = updfifo_valid && updfifo_ready;

// ------------------------------------------------------------------ cnffifo source
wire cnf_acc = cnf_v && cnffifo_ready;
always @(posedge clk)
  if (rst) cnf_v <= 1'b0;
  else if (!cnf_v || cnffifo_ready) begin
    cnf_v <= c_cnfv;
    cnf_d <= c_cnfd;
  end
wire [4:0] cnf_ep      = cnf_d[4:0];
wire [8:0] cnf_lenz    = cnf_d[13:5];
wire       cnf_stmsg   = (cnf_lenz[8:7] == 2'b10);
always @* begin
  assume((c_cnfd[4:0] != 5'h00 && c_cnfd[4:0] != 5'h10) || (STALL_EP0 && c_cnfd[13:12] == 2'b10));
  assume(!c_cnfd[13] || (STALL_MSG && c_cnfd[13:12] == 2'b10));
end

// ------------------------------------------------------------------ PHY TX
reg        d_open = 1'b0;   // device packet presented / in progress
reg        d_pacc = 1'b0;   // its PID byte was taken
reg        ph_flush = 1'b0; // PHY flushes after an underrun
reg [3:0]  d_pid;
reg [7:0]  d_n;             // payload bytes taken
reg        d_bad;           // underrun or error
reg [7:0]  d_quiet;         // cycles since the last device byte
assign tx_ready = ph_flush ? 1'b1 : c_txr;
wire d_start = tx_valid && !d_open;
wire d_acc   = tx_valid && tx_ready;
wire d_end   = d_acc && tx_last;
wire d_under = d_open && d_pacc && !ph_flush && tx_ready && !tx_valid;
wire d_pay   = d_acc && d_pacc && !ph_flush;                          // payload byte taken
wire [3:0] dp = tx_data[3:0];                                         // PID at d_start

always @(posedge clk) begin
  if (rst) begin
    d_open <= 1'b0; d_pacc <= 1'b0; ph_flush <= 1'b0; d_quiet <= 8'd0;
  end else begin
    if (d_start) begin
      d_pid <= dp; d_n <= 8'd0; d_bad <= 1'b0;
      d_open <= 1'b1; d_pacc <= d_acc;
    end else if (d_open && !d_pacc && d_acc) d_pacc <= 1'b1;
    if (d_pay)   d_n <= d_n + 1'b1;
    if (d_under) begin ph_flush <= 1'b1; d_bad <= 1'b1; end
    if (d_end) begin
      d_open <= 1'b0; d_pacc <= 1'b0; ph_flush <= 1'b0;
      if (tx_error) d_bad <= 1'b1;
    end
    d_quiet <= (tx_valid || d_open) ? 8'd0 : (d_quiet == 8'hff ? d_quiet : d_quiet + 1'b1);
  end
end

// ------------------------------------------------------------------ host RX generator
reg        h_busy = 1'b0;      // payload beats outstanding
reg  [3:0] h_rem;
reg  [3:0] h_idx;              // payload index of the next beat
reg  [3:0] hp_pid, hp_ep, hp_n;
reg        pk_setupdata;       // current DATA packet is the data of a SETUP
reg        hp_err;
reg  [7:0] h_quiet = 0;        // cycles since the last host beat
reg  [5:0] resp_cnt = 0;       // cycles since the host packet that wants a response

localparam [3:0]
    X_NONE = 0, X_WDATA = 1, X_WHS = 2, X_WIN = 3, X_INTX = 4, X_INDATA = 5,
    X_WPING = 6, X_DONE = 7, X_STRAY = 8;
reg  [3:0] ctx = X_NONE;
reg  [3:0] ctx_ep;
reg        ctx_setup, ctx_in;
reg  [3:0] ctx_dpid;
reg  [3:0] ctx_n;
reg        ctx_bad;
reg        in_open = 1'b0;     // device IN DATA sent, no token since (DUT may take an ACK)

wire ctx_wait = (ctx == X_WHS) || (ctx == X_WIN) || (ctx == X_WPING) || (ctx == X_STRAY);
wire start_ok = !rst && !cyc1 && !h_busy && !d_open && !tx_valid &&
                (h_quiet >= G_MIN) && (d_quiet >= G_MIN) &&
                !(ctx_wait && resp_cnt < T_HOST);
wire h_start  = c_start && start_ok;
wire h_beat   = h_busy && c_beat;

wire c_tok = is_tok(c_pid), c_d01 = is_dat01(c_pid), c_dx = is_datx(c_pid), c_hsk = is_hsk(c_pid);
wire c_dat = c_d01 || c_dx;

assign rx_valid = h_start || h_beat;
assign rx_data  = h_start ? {c_tok ? c_ep : 4'h0, c_pid} : c_byte;
assign rx_last  = h_start ? (!c_dat || c_len == 0) : (h_rem == 4'd1);
assign rx_error = rx_last && (h_start ? c_err : hp_err);   // !c_dat: flagged token / handshake (RXE)

// current packet (start cycle or payload beats)
wire [3:0] pk_pid = h_start ? c_pid : hp_pid;
wire [3:0] pk_ep  = h_start ? c_ep  : hp_ep;
wire [3:0] pk_n   = h_start ? c_len : hp_n;
wire       pk_err = h_start ? c_err : hp_err;
wire       pk_flag = pk_err && !is_dat01(pk_pid) && !is_datx(pk_pid);   // flagged token / handshake: ignored
wire       hp_end = rx_valid && rx_last;
wire       pay    = h_beat;                          // payload beat, index h_idx

// FE related
wire tok_fe   = (c_pid == R_PID_IN) ? (FE == {1'b1, c_ep}) :
                (c_pid == R_PID_OUT || c_pid == R_PID_PING) ? (FE == {1'b0, c_ep}) : 1'b0;
reg  rp_fe = 1'b0;            // reset of FE (SET_CONFIGURATION / CLEAR_FEATURE) in progress

// REQ_SET: requests a real host sends during enumeration (+ 2 unsupported)
function [7:0] req_byte(input [2:0] r, input [2:0] i);
  reg [63:0] q;
  begin
    case (r)
    3'd0: q = 64'h80_00_0000_0000_0200;                    // GET_STATUS(device), 2
    3'd1: q = 64'h80_08_0000_0000_0100;                    // GET_CONFIGURATION, 1
    3'd2: q = 64'h80_06_0001_0000_4000;                    // GET_DESCRIPTOR(device), 64
    3'd3: q = 64'h00_05_0500_0000_0000;                    // SET_ADDRESS(5)
    3'd4: q = 64'h00_09_0100_0000_0000;                    // SET_CONFIGURATION(1)
    3'd5: q = {32'h02_01_0000, FE[4], 3'b000, FE[3:0], 24'h00_0000}; // CLEAR_FEATURE(HALT, FE)
    3'd6: q = 64'h81_0a_0000_0000_0100;                    // GET_INTERFACE: unsupported
    default: q = 64'h40_01_0000_0000_0000;                 // vendor OUT: unsupported
    endcase
    req_byte = q[63 - 8 * i -: 8];
  end
endfunction
reg [2:0] h_req;                 // request of the SETUP data packet being sent
always @(posedge clk) if (h_start) h_req <= c_ep[2:0];
always @* if (REQ_SET && h_beat && pk_setupdata) assume(c_byte == req_byte(h_req, h_idx[2:0]));

always @* if (EASY) begin
  assume(c_txr && c_updr && !c_cnfv);
  if (h_busy) assume(c_beat);
end

// host rules
always @* if (h_start) begin
  assume(c_tok || c_d01 || c_hsk || (ISO && c_dx));
  if (!c_dat) assume(c_len == 0);
  if (c_dat)  assume(c_len <= MAXN);
  if (!c_dat && !RXE) assume(!c_err);
  if (c_pid == R_PID_SETUP && !SETUP_ANY) assume(c_ep == 0);
  if (rp_fe) assume(!(c_tok && tok_fe));
end
// the sequence rules below are for packets the device sees (a flagged
// token / handshake may be anything the PHY received)
always @* if (h_start && !(RXE && c_err && !c_dat)) begin
  // ACK only after a good device DATA packet; FUZZ: also where no IN is open
  if (c_pid == R_PID_ACK) assume((ctx == X_INDATA && !d_bad) ||
                                 (FUZZ && ctx != X_INDATA && ctx != X_STRAY && !in_open));
  if (c_hsk && c_pid != R_PID_ACK)
    assume(FUZZ && ctx != X_INDATA && ctx != X_WDATA && !in_open);
  if (ctx == X_WDATA) begin
    if (!FUZZ) assume(c_d01);
    else       assume(c_dat || c_tok);
    if (!FUZZ && ctx_setup) assume(c_pid == R_PID_DATA0 && c_len == 8);
  end else if (ctx == X_INDATA) begin
    assume(c_tok || c_pid == R_PID_ACK);
  end else begin
    if (!FUZZ) assume(c_tok);
  end
end

always @(posedge clk) begin
  if (rst) begin
    h_busy <= 1'b0; h_quiet <= 8'd0;
  end else begin
    h_quiet <= rx_valid ? 8'd0 : (h_quiet == 8'hff ? h_quiet : h_quiet + 1'b1);
    if (h_start) begin
      hp_pid <= c_pid; hp_ep <= c_ep; hp_n <= c_len; hp_err <= c_err;
      h_idx  <= 4'd0;
      h_rem  <= c_len;
      h_busy <= c_dat && c_len != 0;
    end else if (h_beat) begin
      h_idx  <= h_idx + 1'b1;
      h_rem  <= h_rem - 1'b1;
      if (h_rem == 4'd1) h_busy <= 1'b0;
    end
  end
end

// ------------------------------------------------------------------ model
// FE state
reg               m_known = 1'b0;
reg               m_tog, m_stall;
reg signed [11:0] m_len;       // z-format DW: OUT free space, IN data (-1 = none)
reg        [9:0]  m_ptr;       // ring position (DW)
reg               upd_exp = 1'b0;   // data message for FE expected
reg        [13:0] upd_exp_d;
reg               rst_msg;     // reset message for FE seen during rp_fe
reg        [1:0]  fe_settle = 2'd2;   // cycles until the DUT RAM shows the last FE update

wire [11:0] H2 = dwa(m_ptr) + 12'd2;
wire [11:0] H3 = dwa(m_ptr) + 12'd3;
wire        tog_pid_is = m_tog;     // expected DATA toggle (1 = DATA1)

// control request
reg         r_val = 1'b0;      // request of the last ACKed SETUP known
reg         r_mal;             // ... it was not 8 bytes (request error)
reg  [63:0] r_buf, r_req;
reg  [7:0]  r_sent;            // EP0 IN payload bytes ACKed
reg         r_done;            // status stage done
reg         m0_itog, m0_otog;
reg  [6:0]  m_addr = 7'd0;
reg         m_conf = 1'b0, m_conf_x = 1'b0;
reg  [7:0]  m_kbyte;

wire [7:0]  bm = r_req[63:56];
wire [7:0]  br = r_req[55:48];
wire [15:0] wv = {r_req[39:32], r_req[47:40]};
wire [15:0] wi = {r_req[23:16], r_req[31:24]};
wire [15:0] wl = {r_req[7:0],   r_req[15:8]};

wire rq_getstatus = !r_mal && bm[7] && (bm[6:0] == 7'h00 || (bm[6:0] == 7'h02 && wv == 0)) && br == GET_STATUS;
wire rq_getconf   = !r_mal && bm[7] && bm[6:0] == 7'h00 && br == GET_CONFIGURATION;
wire rq_rom       = !r_mal && bm[7] && ((bm[6:0] == 7'h00 && br == GET_DESCRIPTOR) ||
                              (bm[6:0] == 7'h40 && (br == 8'd254 || br == 8'd252)));
wire rq_sup_in    = rq_getstatus || rq_getconf || rq_rom;
wire rq_setaddr   = !r_mal && !bm[7] && bm[6:0] == 7'h00 && br == SET_ADDRESS;
wire rq_setconf   = !r_mal && !bm[7] && bm[6:0] == 7'h00 && br == SET_CONFIGURATION && wv[15:1] == 0;
wire rq_clrhalt   = !r_mal && !bm[7] && bm[6:0] == 7'h02 && br == CLEAR_FEATURE && wv == 0;
wire rq_sup_out   = rq_setaddr || rq_setconf || rq_clrhalt ||
                    (!r_mal && !bm[7] && bm[6:0] == 7'h00 && (br == CLEAR_FEATURE || br == SET_FEATURE));
wire rq_sup       = rq_sup_in || rq_sup_out;
wire rq_rst_fe    = rq_setconf || (rq_clrhalt && {wi[7], wi[3:0]} == FE);
wire [7:0] rq_glen = rq_getstatus ? ((wl > 2) ? 8'd2 : wl[7:0]) : ((wl > 1) ? 8'd1 : wl[7:0]);

// the 8 bytes being received as SETUP data (r_buf shifted in on payload beats)
wire [63:0] r_buf_nx = pay && pk_setupdata ? {r_buf[55:0], rx_data} : r_buf;
wire [7:0]  nbm = r_buf[63:56], nbr = r_buf[55:48];
wire [15:0] nwv = {r_buf[39:32], r_buf[47:40]};
wire [15:0] nwi = {r_buf[23:16], r_buf[31:24]};
wire n_rst_fe   = (!nbm[7] && nbm[6:0] == 7'h00 && nbr == SET_CONFIGURATION && nwv[15:1] == 0) ||
                  (!nbm[7] && nbm[6:0] == 7'h02 && nbr == CLEAR_FEATURE && nwv == 0 && {nwi[7], nwi[3:0]} == FE);
wire n_setconf  = !nbm[7] && nbm[6:0] == 7'h00 && nbr == SET_CONFIGURATION && nwv[15:1] == 0;

// context classification
wire ctx_fe_out = !ctx_in && !ctx_setup && (FE == {1'b0, ctx_ep});
wire ctx_fe_in  =  ctx_in && (FE == {1'b1, ctx_ep});
// a SETUP the device must ACK (a request; not 8 bytes -> request error)
wire ctx_setup0 = ctx_setup && ctx_ep == 0 && is_dat01(ctx_dpid) && !ctx_bad;
wire may_hs     = !ctx_bad && is_dat01(ctx_dpid) && !(ctx_setup && ctx_ep != 0);
wire must_resp  = (ctx == X_WIN) || (ctx == X_WPING) ||
                  (ctx == X_WHS && may_hs && (!ctx_setup || ctx_setup0));
wire fe_ok      = m_known && !rp_fe;

// OUT on FE: accept conditions
wire [9:0]  o_need  = ndw({4'h0, ctx_n});
wire        o_new   = (ctx_dpid == (m_tog ? R_PID_DATA1 : R_PID_DATA0));
reg signed [11:0] o_len0;   // free space when the DATA packet started (the RTL decides on it)
reg               o_stall0;
reg               e0o_st = 1'b0, e0i_st = 1'b0, e0d_st = 1'b0; // EP0 halt bits (see EP0 / bulk halt)
reg               t_dec;     // cycle after a token: the RTL decides IN / PING on this state
reg signed [11:0] t_len0;
reg               t_stall0;
reg        upd_seen;         // updfifo held a message since the last token / DATA start (RTL may NAK)
wire        o_fits  = $signed({2'b00, o_need}) <= o_len0 + 1;
wire        o_fits1 = $signed({2'b00, o_need}) + 1 <= o_len0 + 1;

// OUT write window (FE): from the DATA start through the device response
reg        o_act = 1'b0;
reg  [7:0] o_wi;              // payload writes seen
// IN read window (FE)
reg        i_act = 1'b0;
reg  [7:0] i_ri;              // reads issued
reg  [7:0] i_hhi;
reg  [7:0] i_n;               // header length
wire [7:0]  i_lo   = ram[mmfifo_addr];
wire [11:0] i_nhdr = (i_hhi[2:0] == 3'd7) ? 12'd0 : {1'b0, i_hhi[2:0], i_lo} + 12'd1;

wire [11:0] o_daddr = dwa(radd(m_ptr, 10'd1 + {4'h0, o_wi[7:2]})) + {10'h0, o_wi[1:0]};
wire [7:0]  i_j     = i_ri - 8'd2;
wire [11:0] i_daddr = dwa(radd(m_ptr, 10'd1 + {4'h0, i_j[7:2]})) + {10'h0, i_j[1:0]};

// updfifo messages for FE
wire        upd_fe     = upd_acc && updfifo_data[4:0] == FE;
wire        upd_fe_rst = upd_fe && updfifo_data[13:12] == 2'b10;
function [10:0] bcnt(input [7:0] n);     // packet byte count, z-format (n - 1)
  bcnt = {3'b000, n} - 11'd1;
endfunction
function [13:0] updmsg(input [7:0] n);   // {(n-1)[10:2], FE}
  reg [10:0] b;
  begin b = bcnt(n); updmsg = {b[10:2], FE}; end
endfunction
wire [10:0] o_bcnt = bcnt({4'h0, ctx_n});

// events
wire ev_setup_ack = d_start && ctx == X_WHS && ctx_setup0 && dp == R_PID_ACK;
wire ev_out_new   = d_start && ctx == X_WHS && ctx_fe_out && may_hs && dp == R_PID_ACK && o_new && !o_stall0 && fe_ok;
wire ev_in_ack    = hp_end && pk_pid == R_PID_ACK && ctx == X_INDATA && !pk_flag;
wire ev_in_fe     = ev_in_ack && ctx_fe_in && fe_ok;
wire ev_ep0_ack   = ev_in_ack && ctx_ep == 0 && r_val;
wire ev_status    = ev_ep0_ack && !bm[7] && d_n == 0;              // control-write status stage
wire ev_setup_tok = hp_end && pk_pid == R_PID_SETUP && pk_ep == 0 && !pk_flag;
wire cnf_fe       = cnf_acc && cnf_ep == FE;
wire signed [11:0] m_dlen_cnf = (cnf_fe && fe_ok && !cnf_stmsg) ? $signed({{3{cnf_lenz[8]}}, cnf_lenz}) + 12'sd1 : 12'sd0;
wire signed [11:0] m_dlen_out = ev_out_new ? $signed({2'b00, o_need})  : 12'sd0;
wire signed [11:0] m_dlen_in  = ev_in_fe   ? $signed({2'b00, ndw(d_n)}) : 12'sd0;
// payload bytes of the device packet including this cycle
wire [7:0] d_cnt = (d_start ? 8'd0 : d_n) + {7'd0, d_pay};
// end of the device DATA packet answering an IN (a ZLP starts and ends in one cycle)
wire in_dend      = d_end && (ctx == X_INTX || (ctx == X_WIN && d_start && is_dat01(dp)));

always @(posedge clk) begin
  if (rst) begin
    ctx <= X_NONE; resp_cnt <= 0; in_open <= 1'b0;
    o_act <= 1'b0; i_act <= 1'b0;
    upd_exp <= 1'b0; rp_fe <= 1'b0; m_known <= 1'b0;
    r_val <= 1'b0; m_addr <= 7'd0; m_conf <= 1'b0; m_conf_x <= 1'b0;
    pk_setupdata <= 1'b0;
  end else begin
    if (cyc1) m_known <= 1'b1;
    resp_cnt <= (resp_cnt == 6'h3f) ? resp_cnt : resp_cnt + 1'b1;
    if (updfifo_valid) upd_seen <= 1'b1;
    t_dec <= hp_end && is_tok(pk_pid) && !pk_flag;
    if (t_dec) begin t_len0 <= m_len; t_stall0 <= m_stall; e0o_st <= p_ef_all[0]; e0i_st <= p_ef_all[16*12]; end
    r_buf    <= r_buf_nx;

    // ---------------- host packet start / end
    if (h_start) begin
      if (ctx_wait) ctx <= X_NONE;   // host timed out
      pk_setupdata <= c_dat && ctx == X_WDATA && ctx_setup;
      o_act <= c_dat && ctx == X_WDATA && !ctx_setup && (FE == {1'b0, ctx_ep}) && !FE_IN && fe_ok;
      o_wi  <= 8'd0;
      o_len0 <= m_len;
      o_stall0 <= m_stall;
      e0d_st   <= p_ef_all[0];
      upd_seen <= updfifo_valid;
      i_act <= 1'b0;
      if (c_tok) in_open <= 1'b0;
    end
    if (pay && h_idx == K) m_kbyte <= rx_data;
    if (hp_end) begin
      resp_cnt <= 0;
      if (pk_flag) begin
        // flagged token / handshake: ignored, the open transaction ends
        ctx     <= X_NONE;
        in_open <= 1'b0;
      end else if (is_tok(pk_pid)) begin
        ctx       <= (pk_pid == R_PID_IN) ? X_WIN : (pk_pid == R_PID_PING) ? X_WPING : X_WDATA;
        ctx_ep    <= pk_ep;
        ctx_in    <= (pk_pid == R_PID_IN);
        ctx_setup <= (pk_pid == R_PID_SETUP);
        i_act     <= (pk_pid == R_PID_IN) && FE_IN && (FE == {1'b1, pk_ep}) && fe_ok;
        i_ri      <= 8'd0;
      end else if (is_dat01(pk_pid) || is_datx(pk_pid)) begin
        if (ctx == X_WDATA) begin
          ctx <= X_WHS; ctx_dpid <= pk_pid; ctx_n <= pk_n; ctx_bad <= pk_err;
        end else
          ctx <= X_STRAY;
      end else
        ctx <= X_NONE;
    end

    // ---------------- device response
    if (d_start) begin
      resp_cnt <= 0;
      ctx <= (ctx == X_WIN && is_dat01(dp)) ? (d_end ? X_INDATA : X_INTX) : X_DONE;
      if (ctx == X_WIN && is_dat01(dp) && d_end) in_open <= 1'b1;   // ZLP: one beat
    end
    if (d_end && ctx == X_INTX) begin
      ctx <= X_INDATA;
      in_open <= 1'b1;
    end
    if (d_start) o_act <= 1'b0;
    if (d_end)   i_act <= 1'b0;
    if (o_act && mm_wacc && mmfifo_addr != H2 && mmfifo_addr != H3) o_wi <= o_wi + 1'b1;
    if (i_act && mm_racc) begin
      i_ri <= i_ri + 1'b1;
      if (i_ri == 0) i_hhi <= ram[mmfifo_addr];
      if (i_ri == 1) i_n   <= i_nhdr[7:0];
    end

    // ---------------- FE model
    // length: frontend message and commit may fall into the same cycle
    m_len <= m_len + m_dlen_cnf - m_dlen_out - m_dlen_in;
    if (cnf_fe && fe_ok && cnf_stmsg) m_stall <= cnf_lenz[6];
    if (upd_fe && !upd_fe_rst) upd_exp <= 1'b0;
    if (ev_out_new) begin
      m_tog   <= !m_tog;
      m_ptr   <= radd(m_ptr, o_need);
      upd_exp <= !upd_fe;          // the DUT may hand it over in the same cycle
      upd_exp_d <= updmsg({4'h0, ctx_n});
    end
    if (ev_in_fe) begin
      m_tog   <= !m_tog;
      m_ptr   <= radd(m_ptr, ndw(d_n));
      upd_exp <= 1'b1;
      upd_exp_d <= updmsg(d_n);
    end
    if (upd_fe_rst) rst_msg <= 1'b1;

    // ---------------- control
    if (ev_setup_tok) begin
      r_val <= 1'b0;
      if (rp_fe) begin rp_fe <= 1'b0; m_known <= 1'b0; end   // aborted reset
    end
    if (ev_setup_ack) begin
      r_val   <= 1'b1;
      r_mal   <= (ctx_n != 8);
      r_req   <= r_buf;
      r_sent  <= 8'd0;
      r_done  <= 1'b0;
      m0_itog <= 1'b1;
      m0_otog <= 1'b1;
      if (n_rst_fe && ctx_n == 8) begin rp_fe <= 1'b1; rst_msg <= 1'b0; end
      if (n_setconf && ctx_n == 8) m_conf_x <= 1'b1;
    end
    if (d_start && ctx == X_WHS && !ctx_setup && ctx_ep == 0 && may_hs && dp == R_PID_ACK &&
        ctx_dpid == (m0_otog ? R_PID_DATA1 : R_PID_DATA0))
      m0_otog <= !m0_otog;
    if (ev_ep0_ack) begin
      m0_itog <= !m0_itog;
      r_sent  <= r_sent + d_n;
    end
    if (ev_status && !r_done) begin
      r_done <= 1'b1;
      if (rq_setaddr) m_addr <= wv[6:0];
      if (rq_setconf) begin m_conf <= wv[0]; m_conf_x <= 1'b0; end
      if (rp_fe) begin
        rp_fe   <= 1'b0;
        m_known <= 1'b1;
        m_tog   <= 1'b0;
        m_stall <= 1'b0;
        m_ptr   <= 10'd0;
        m_len   <= FE_IN ? -12'sd1 : FE_SIZE - 1;
        upd_exp <= 1'b0;
      end
    end
  end
end

// FE model initial state = DUT RAM content (cycle 1)
always @* if (cyc1) begin
  assume(m_tog   == p_epstat[0]);
  assume(m_ptr   == {1'b0, p_epstat[9:1]});
  assume(m_stall == p_epfifo[0]);
  assume(m_len   == $signed({{2{p_epfifo[11]}}, p_epfifo[11:2]}));
  assume(m_ptr < FE_SIZE);
  assume(m_len >= -1 && m_len <= FE_SIZE - 1);
  assume(!STALL_MSG ? !m_stall : 1'b1);
end

// every endpoint entry starts inside its ring (state after a bus reset in
// operation: the RAMs are not reset); bulk endpoints not halted unless the
// frontends can halt them
genvar ge;
generate for (ge = 0; ge < 32; ge = ge + 1) begin : g_sane
  localparam [19:0]  GC = epcfg(ge);
  localparam integer GS = (GC[13:9] + 1) * 16;
  wire [9:0]  es = p_es_all[ge*10 +: 10];
  wire [11:0] ef = p_ef_all[ge*12 +: 12];
  wire signed [11:0] gl = $signed({{2{ef[11]}}, ef[11:2]});
  always @* if (cyc1) begin
    assume({1'b0, es[9:1]} < GS);
    assume(gl >= -1 && gl <= GS - 1);
    if (!STALL_MSG && (ge & 15) != 0) assume(!ef[0]);
  end
end endgenerate

// frontend messages for FE keep the FIFO within its size
always @* if (cnf_fe) assume(!rp_fe);
always @* if (cnf_fe && !cnf_stmsg) begin
  assume(m_len + $signed({{3{cnf_lenz[8]}}, cnf_lenz}) + 1 <= FE_SIZE - 1);
end

// IN FE: header content of the RAM (frontend-written packet) is sane
always @* if (i_act && mm_racc && i_ri == 1) begin
  assume(i_hhi[2:0] == 3'd0 || i_hhi[2:0] == 3'd7);
  if (i_hhi[2:0] == 3'd7) assume(i_lo == 8'hff);
  assume(i_nhdr <= MAXIN);
  assume($signed({2'b00, ndw(i_nhdr[7:0])}) <= m_len + 1);
end

// ------------------------------------------------------------------ A: interface protocol
always @(posedge clk) if (!rst && CK_A) begin
  // A1 TX AXI-S
  if (!cyc1 && $past(tx_valid && !tx_ready && !rst))
    assert(tx_valid && tx_data == $past(tx_data) && tx_last == $past(tx_last) && tx_error == $past(tx_error));
  // A2 updfifo AXI-S
  if (!cyc1 && $past(updfifo_valid && !updfifo_ready && !rst))
    assert(updfifo_valid && updfifo_data == $past(updfifo_data));
  // A3 mmfifo AXI-S
  if (!cyc1 && $past(mmfifo_valid && !mmfifo_ready && !rst))
    assert(mmfifo_valid && mmfifo_addr == $past(mmfifo_addr) && mmfifo_wr == $past(mmfifo_wr) &&
           mmfifo_tag == $past(mmfifo_tag));
  // A4 framing
  if (d_start) begin
    assert(tx_data[7:4] == 4'h0);
    assert(dp == R_PID_DATA0 || dp == R_PID_DATA1 || dp == R_PID_ACK || dp == R_PID_NAK || dp == R_PID_STALL);
    if (!is_dat01(dp)) assert(tx_last && !tx_error);
  end
  // A5 no underrun
  assert(!d_under);
  // A6 no write while a read result waits
  assert(!(mm_wacc && rb_valid && !mmfifo_rb_ready));
end

// ------------------------------------------------------------------ B: responses
always @(posedge clk) if (!rst && !cyc1 && CK_B) begin
  if (d_start) begin
    assert(!h_busy && !rx_valid);                                          // B4
    case (ctx)
    X_WIN:   assert(is_dat01(dp) || dp == R_PID_NAK || dp == R_PID_STALL);   // B2
    X_WPING: assert(dp == R_PID_ACK || dp == R_PID_NAK || dp == R_PID_STALL);
    X_WHS: begin
      assert(may_hs);                                                      // B1
      assert(dp == R_PID_ACK || dp == R_PID_NAK || dp == R_PID_STALL);
      if (ctx_setup0) assert(dp == R_PID_ACK);                             // B2
    end
    default: assert(1'b0);                                                 // B1
    endcase
  end
  if (ctx_wait && must_resp) assert(resp_cnt < T_RESP);                    // B3
end

// ------------------------------------------------------------------ C: bulk endpoint FE
always @(posedge clk) if (!rst && !cyc1 && CK_C) begin
  // C1 handshakes / toggles
  if (d_start && fe_ok) begin
    if (ctx == X_WIN && ctx_fe_in) begin
      if (t_stall0)        assert(dp == R_PID_STALL);
      else if (t_len0 < 0) assert(dp == R_PID_NAK);
      else                assert(dp == (m_tog ? R_PID_DATA1 : R_PID_DATA0) || (dp == R_PID_NAK && upd_seen));
    end
    if (ctx == X_WPING && !FE_IN && FE == {1'b0, ctx_ep}) begin
      if (t_stall0)        assert(dp == R_PID_STALL);
      else if (t_len0 < 0) assert(dp == R_PID_NAK);
      else                assert(dp == R_PID_ACK);
    end
    if (ctx == X_WHS && ctx_fe_out && may_hs) begin
      if (o_stall0)       assert(dp == R_PID_STALL);
      else if (!o_new)    assert(dp == R_PID_ACK);
      else begin
        if (dp == R_PID_ACK) assert(o_fits);
        if (dp == R_PID_NAK) assert(!o_fits1 || upd_seen);
        assert(dp != R_PID_STALL);
      end
    end
  end
  // C3 IN packet length = header length
  if (in_dend && ctx_fe_in && fe_ok && !d_bad && !tx_error)
    assert(d_cnt == i_n);
  // C2 OUT writes
  if (mm_wacc) begin
    if (o_act) begin
      if (mmfifo_addr == H2) begin
        assert(ctx == X_WHS && may_hs && o_new && !o_stall0 && o_fits);
        assert(mmfifo_data == {5'h00, o_bcnt[10:8]});
      end else if (mmfifo_addr == H3) begin
        assert(ctx == X_WHS && may_hs && o_new && !o_stall0 && o_fits);
        assert(mmfifo_data == o_bcnt[7:0]);
      end else begin
        assert(mmfifo_addr == o_daddr);
        assert($signed({2'b00, 10'd1 + {4'h0, o_wi[7:2]}}) <= m_len);
        if (o_wi == {4'h0, K}) assert(mmfifo_data == m_kbyte);
      end
    end else if (fe_ok)
      assert(!in_fe_ring(mmfifo_addr));
  end
  // C3 IN reads
  if (i_act && mm_racc) begin
    if (i_ri == 0)      assert(mmfifo_addr == H2);
    else if (i_ri == 1) assert(mmfifo_addr == H3);
    else begin
      assert(mmfifo_addr == i_daddr);
      assert(i_j < i_n);
    end
  end
  // C4 updfifo messages for FE
  if (upd_fe && !upd_fe_rst && fe_ok)
    assert((upd_exp && updfifo_data == upd_exp_d) || (ev_out_new && updfifo_data == updmsg({4'h0, ctx_n})));
  if (upd_fe_rst && m_known) assert(rp_fe);
  if ((ev_out_new || ev_in_fe) && fe_ok) assert(!upd_exp || upd_fe);
  // C5 reset done before the status stage completes
  if (ev_status && !r_done && rp_fe) assert(rst_msg);
  // C6 DUT RAM state of FE = model (outside the 2 cycles after an update)
  if (fe_ok && fe_settle == 0) begin
    assert(p_epstat[0] == m_tog);
    assert({1'b0, p_epstat[9:1]} == m_ptr);
    assert(p_epfifo[0] == m_stall);
    assert($signed({{2{p_epfifo[11]}}, p_epfifo[11:2]}) == m_len);
  end
end

// C6 settle time: the DUT writes its RAM 1..2 cycles after the bus event
always @(posedge clk)
  if (rst || cyc1)                         fe_settle <= 2'd0;
  else if (ev_in_fe || ev_out_new || ev_status) fe_settle <= 2'd2;
  else if (fe_settle != 0)                 fe_settle <= fe_settle - 1'b1;

// ------------------------------------------------------------------ D: control endpoint
reg [7:0] c0_n;   // payload bytes of the current EP0 IN DATA packet
always @(posedge clk) if (d_start) c0_n <= 8'd0; else if (d_pay) c0_n <= c0_n + 1'b1;

always @(posedge clk) if (!rst && !cyc1 && CK_D) begin
  // D1 / D2 EP0 IN responses
  if (d_start && ctx == X_WIN && ctx_ep == 0 && r_val) begin
    if (!rq_sup)          assert(dp == R_PID_STALL || dp == R_PID_NAK);   // NAK: stall not registered yet
    else begin
      if (!rq_rom)        assert(dp != R_PID_STALL);
      if (is_dat01(dp))   assert(dp == (m0_itog ? R_PID_DATA1 : R_PID_DATA0));
      if (rq_sup_out && is_dat01(dp)) assert(tx_last);         // status ZLP
    end
  end
  if (ctx == X_INTX && ctx_ep == 0 && r_val && rq_sup && d_pay) begin
    assert(c0_n < 64);                                      // D2
    assert({8'h00, r_sent} + c0_n < wl);
    if (rq_getstatus)                assert(tx_data == 8'h00);                // D3
    if (rq_getconf && !m_conf_x)     assert(tx_data == {7'h0, m_conf});
  end
  if (in_dend && ctx_ep == 0 && r_val && (rq_getstatus || rq_getconf) && r_sent == 0 && !d_bad && !tx_error)
    assert(d_cnt == rq_glen);                         // D3
  // D2 status OUT of a supported IN request
  if (d_start && ctx == X_WHS && !ctx_setup && ctx_ep == 0 && r_val && rq_sup_in && may_hs && ctx_n == 0)
    assert(dp == R_PID_ACK);
  // D4 / D5
  assert(cfg_usb_addr == m_addr);
  if (!m_conf_x) assert(cfg_usb_configured == m_conf);
end

// ------------------------------------------------------------------ EP0 / bulk halt
// EP0 halt bits as read by the RTL: OUT / IN entry at token + 1 (PING / IN
// decision, before a SETUP clears them), OUT entry at the DATA PID
always @(posedge clk) if (!rst && !cyc1 && CK_C && d_start) begin
  if (ctx == X_WIN   && ctx_ep == 0 && e0i_st) assert(dp == R_PID_STALL);
  if (ctx == X_WPING && ctx_ep == 0 && e0o_st) assert(dp == R_PID_STALL);
  if (ctx == X_WHS   && ctx_ep == 0 && !ctx_setup && may_hs && e0d_st) assert(dp == R_PID_STALL);
  if (ctx == X_WPING && ctx_ep == 0 && !e0o_st) assert(dp != R_PID_STALL);
end

generate if (CK_COV_ST) begin : g_cov_st
always @(posedge clk) if (!rst && !cyc1) begin
  if (!FE_IN) begin
    cover(d_start && ctx == X_WHS && ctx_fe_out && may_hs && dp == R_PID_STALL);    // bulk OUT STALL
    cover(d_start && ctx == X_WPING && ctx_ep == FE[3:0] && dp == R_PID_STALL);     // bulk PING STALL
  end else
    cover(d_start && ctx == X_WIN && ctx_fe_in && dp == R_PID_STALL);               // bulk IN STALL
  if (STALL_EP0) begin
    cover(d_start && ctx == X_WIN && ctx_ep == 0 && e0i_st && dp == R_PID_STALL);   // EP0 IN halted
    cover(d_start && ctx == X_WHS && ctx_ep == 0 && !ctx_setup && e0d_st && dp == R_PID_STALL); // EP0 OUT
    cover(d_start && ctx == X_WPING && ctx_ep == 0 && dp == R_PID_STALL);           // EP0 PING
    cover(ev_setup_ack && (e0o_st || e0i_st));                                      // SETUP to halted EP0
  end
end
end endgenerate

// ------------------------------------------------------------------ covers
// retransmission scenarios on FE
reg cv_out_bad = 1'b0;   // FE OUT data with CRC error seen, not yet accepted
reg cv_in_sent = 1'b0;   // FE IN DATA sent and not ACKed
reg cv_in_retx = 1'b0;   // ... and sent again
always @(posedge clk) if (rst) begin
  cv_out_bad <= 1'b0; cv_in_sent <= 1'b0; cv_in_retx <= 1'b0;
end else begin
  if (hp_end && ctx == X_WDATA && !ctx_setup && FE == {1'b0, ctx_ep} && pk_err) cv_out_bad <= 1'b1;
  if (in_dend && ctx_fe_in && !d_bad) begin
    cv_in_sent <= 1'b1;
    if (cv_in_sent) cv_in_retx <= 1'b1;
  end
  if (ev_in_fe) cv_in_sent <= 1'b0;
end

// generate: covers of disabled groups do not exist (no 'unreached' noise)
generate if (CK_COVER) begin : g_cov
always @(posedge clk) if (!rst && !cyc1) begin
  // control endpoint
  cover(ev_setup_ack);                                            // SETUP ACKed
  cover(ev_ep0_ack && rq_getstatus && d_n == 2);                  // GET_STATUS data
  cover(ev_ep0_ack && rq_getconf && d_n == 1);                    // GET_CONFIGURATION data
  cover(ev_ep0_ack && rq_rom && d_n == 18);                       // device descriptor
  cover(d_start && ctx == X_WIN && ctx_ep == 0 && r_val && !rq_sup && dp == R_PID_STALL); // unsupported
  cover(ev_status && rq_setaddr);                                 // address set
  cover(ev_status && rq_setconf && wv[0]);                        // configured, FE reset
  cover(ev_status && rq_clrhalt);                                 // CLEAR_FEATURE(HALT, FE)
  // bulk endpoint FE
  if (!FE_IN) begin
    cover(ev_out_new);                                            // OUT accepted
    cover(d_start && ctx == X_WHS && ctx_fe_out && !o_new && dp == R_PID_ACK); // duplicate (ACK lost)
    cover(d_start && ctx == X_WHS && ctx_fe_out && dp == R_PID_NAK);           // no space
    cover(ev_out_new && cv_out_bad);                              // retry after CRC error
    cover(d_start && ctx == X_WPING && ctx_ep == FE[3:0] && dp == R_PID_ACK);   // PING
  end else begin
    cover(ev_in_fe);                                              // IN ACKed
    cover(d_start && ctx == X_WIN && ctx_fe_in && dp == R_PID_NAK);            // no data
    cover(ev_in_fe && cv_in_retx);                                // resent, then ACKed
  end
end
end endgenerate

endmodule
