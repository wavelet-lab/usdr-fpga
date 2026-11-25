// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_pcie_to_al_us (SymbiYosys).
//
// Modes (task parameters):
//   7-Series  ULTRA_SCALE=0 BUS_WIDTH=64, PG054 TLP stream (header DW byte 0
//             in bits 31:24), EN64BIT=0 -> 3DW MemRd/MemWr only,
//             EN64BIT=1 -> 4DW MemRd/MemWr too
//   US+       ULTRA_SCALE=1 BUS_WIDTH=128/256, PG213 CQ/CC, DWORD-aligned:
//             CQ: 4DW descriptor, payload follows at DW4
//             CC: 3DW descriptor, payload follows at DW3
//   SYNC_READ_WRITE, RELAX_TIMING, DWISBE as the DUT
//   LIVE=1    adds fairness on the environment and bounded-liveness checks
//
// Environment (RX request stream, s_axis_rx_*):
//   * rst_n low in the first cycle only.
//   * AXI-S: tvalid and tkeep/tlast/tuser[7:0] held until tready; tdata held
//     on DW lanes 0..3 (all header DWs) and on the tracked payload lane; the
//     other lanes are free while stalled (a wider environment than AXI-S,
//     keeps the 256-bit model small; every lane is the tracked one in some
//     run, so no payload DW escapes the data checks).
//   * Well-formed TLPs of any request type: tkeep contiguous from DW0, full on
//     every beat but the last, tlast exactly on the last beat; TLP size =
//     header (US+ 4DW, 7S 3DW/4DW by Fmt[0]) + payload (US+: Dword count for
//     request types with data, 7S: Length if Fmt[1]).
//   * MemRd / MemWr: 1 <= Length <= LEN_MAX (DUT keeps 8 bits, see below),
//     Last DW BE = 0 for Length 1 else 4'hF (the DUT does not use Last DW BE),
//     First DW BE and (7S) EP free: FBE != 4'hF or EP=1 requests are dropped.
//     US+: address type 00 (no ATS). 7S: no TLP prefix (DW0 bit 31 = 0) and
//     no TLP digest DW (core trims ECRC).
//   * Other request types: payload length <= LEN_MAX, otherwise free.
//   * cfg_completer_id constant (arbitrary).
// Environment (AL slave):
//   * m_al_wready, m_al_arready, m_axis_tx_tready free.
//   * Read data: in-order, up to RAM_QD reads outstanding, arbitrary latency,
//     with RAM_BYPASS also zero latency (response in the AR cycle). rvalid /
//     rdata held until rready. rdata arbitrary.
//
// Bookkeeping: payload DWs of valid MemWr TLPs are numbered in stream order
// (the number of the DWs in fully accepted beats is f_wdw); AL write
// handshakes are numbered (f_wr_cnt). Valid MemRd requests are pushed into a
// queue when their last header beat is accepted; AR bursts, R bursts and
// CplD TLPs are numbered in order and index that queue. One payload DW (picked
// non-deterministically when its beat appears) is tracked to the AL write
// channel, and one AL read response is tracked to the CplD stream; since the
// pick is free, every DW is covered.
//
// Properties:
//   A  AXI-S rules on every channel the DUT drives (m_axis_tx, m_al_w*,
//      m_al_ar*): valid and payload stable until ready (m_axis_tx_tdata per
//      DW lane, the lane being free); valid low after reset.
//      The two channels the DUT receives (s_axis_rx, m_al_r*) are assumed to
//      follow the same rules.
//   B  Writes: AL write n is payload DW n of the valid MemWr stream: address =
//      TLP address[ADDR_WIDTH-1:2] + DW offset (mod AL space), data = payload
//      DW (byte swapped as the DWISBE / ULTRA_SCALE convention); a write only
//      for a DW that has been presented; no write for dropped or non-MemWr
//      TLPs; every payload DW is written (all of them are issued by the time
//      the beat carrying them is accepted).
//   C  Reads: request n produces exactly Length AR beats, araddr = TLP
//      address[ADDR_WIDTH-1:2] + i (mod AL space), only while the request is
//      pending; no AR / no completion for dropped or non-MemRd TLPs.
//   D  Completion header: 7S CplD 3DW header (Fmt/Type, TC, Attr, Length,
//      Completer ID, status SC, BCM, Byte Count, Requester ID, Tag, Lower
//      Address, reserved bits 0); US+ CC descriptor (Lower Address, AT, Byte
//      Count, Dword Count, status, Requester ID, Tag, Target Function, TC,
//      Attr, Completer ID Enable, reserved bits 0). tuser 0.
//   E  Completion framing / data: tlast exactly on the last beat, tkeep
//      contiguous with the TLP's DW count; payload DW i is AL response i of the
//      request (byte swapped per convention), sent only after it was taken.
//   F  SYNC_READ_WRITE=1 (PCIe ordering): the AR of a read is issued only after
//      all AL writes of earlier MemWr TLPs are accepted, and an AL write of a
//      later MemWr TLP only after all AL read data of the read was taken.
//   G  Bounded outstanding requests (also guards sequence counter wrap).
//   L  LIVE=1, with the AL slave and TX sink stalling at most STALL_MAX
//      cycles: the RX stream is never stalled LIVE_MAX cycles (no deadlock)
//      and every valid MemRd is completed within LIVE_MAX cycles.
//
// Not checked (known DUT limits, see the report in the task logs):
//   * MemRd Length > 255 DW (pcie_len_dw is 8 bits).
//   * Last DW BE != 4'hF on multi-DW requests (DUT writes / reads whole DWs).
//   * Dropped non-posted requests get no completion (UR) from the DUT.
`default_nettype none

module fv_p2al_unpack #(
    parameter integer LA = 7,
    parameter integer LB = 6,
    parameter integer DC = 6
) (
    input  wire [(LA-2)+LB+16+8+8+3+3+DC-1:0] e,
    output wire [LA-1:2]  addr,
    output wire [LB-1:0]  len,
    output wire [15:0]    reqid,
    output wire [7:0]     tag,
    output wire [7:0]     func,
    output wire [2:0]     tc,
    output wire [2:0]     attr,
    output wire [DC-1:0]  wdw
);
assign { wdw, attr, tc, func, tag, reqid, len, addr } = e;
endmodule


module fv_axis_pcie_to_al_us #(
    parameter integer ULTRA_SCALE     = 1,
    parameter integer BUS_WIDTH       = 128,
    parameter integer EN64BIT         = 0,
    parameter integer SYNC_READ_WRITE = 1,
    parameter integer RELAX_TIMING    = 0,
    parameter integer DWISBE          = 1,
    parameter integer ADDR_WIDTH      = 6,
    parameter integer LEN_MAX         = 6,    // max MemRd / MemWr Length (DW)
    parameter integer RAM_QD          = 2,    // AL slave: max outstanding reads
    parameter integer RAM_BYPASS      = 1,    // AL slave: allow zero latency
    parameter integer LIVE            = 0,
    parameter integer STALL_MAX       = 1,
    parameter integer LIVE_MAX        = 40
) (
    input  wire                         clk,
    input  wire                         rst_n,

    input  wire [BUS_WIDTH-1:0]         s_axis_rx_tdata,
    input  wire [BUS_WIDTH/32-1:0]      s_axis_rx_tkeep,
    input  wire                         s_axis_rx_tlast,
    input  wire                         s_axis_rx_tvalid,
    input  wire [87:0]                  s_axis_rx_tuser,

    input  wire                         m_axis_tx_tready,

    input  wire                         m_al_wready,
    input  wire                         m_al_arready,
    input  wire [31:0]                  m_al_rdata,
    input  wire                         m_al_rvalid
);

localparam integer W   = BUS_WIDTH / 32;                 // DW per beat
localparam integer LW  = (W == 2) ? 1 : (W == 4) ? 2 : 3;
localparam integer AWD = ADDR_WIDTH - 2;                 // AL address bits
localparam integer LA  = (ADDR_WIDTH < 7) ? 7 : ADDR_WIDTH;
localparam integer LB  = 6;                              // kept Length bits
localparam integer DC  = 6;                              // write DW counters
localparam integer RC  = 4;                              // read seq counters
localparam integer BC  = 5;                              // beat counters
localparam integer EW  = (LA-2) + LB + 16 + 8 + 8 + 3 + 3 + DC;
localparam integer QD  = 4;                              // read queue depth

////////////////////////////////////////////////////////////////////////////
// DUT
wire                    s_axis_rx_tready;
wire [BUS_WIDTH-1:0]    m_axis_tx_tdata;
wire [W-1:0]            m_axis_tx_tkeep;
wire                    m_axis_tx_tlast;
wire                    m_axis_tx_tvalid;
wire [32:0]             m_axis_tx_tuser;
wire [ADDR_WIDTH-1:2]   m_al_waddr;
wire [31:0]             m_al_wdata;
wire                    m_al_wvalid;
wire [ADDR_WIDTH-1:2]   m_al_araddr;
wire                    m_al_arvalid;
wire                    m_al_rready;

(* anyconst *) reg [15:0] cfg_completer_id;

axis_pcie_to_al_us #(
    .ADDR_WIDTH(ADDR_WIDTH),
    .BUS_WIDTH(BUS_WIDTH),
    .ULTRA_SCALE(ULTRA_SCALE),
    .SYNC_READ_WRITE(SYNC_READ_WRITE),
    .RELAX_TIMING(RELAX_TIMING),
    .EN64BIT(EN64BIT),
    .DWISBE(DWISBE[0])
) dut (
    .clk(clk), .rst_n(rst_n),
    .cfg_completer_id(cfg_completer_id),
    .s_axis_rx_tdata(s_axis_rx_tdata), .s_axis_rx_tkeep(s_axis_rx_tkeep),
    .s_axis_rx_tlast(s_axis_rx_tlast), .s_axis_rx_tvalid(s_axis_rx_tvalid),
    .s_axis_rx_tuser(s_axis_rx_tuser), .s_axis_rx_tready(s_axis_rx_tready),
    .m_axis_tx_tready(m_axis_tx_tready), .m_axis_tx_tdata(m_axis_tx_tdata),
    .m_axis_tx_tkeep(m_axis_tx_tkeep), .m_axis_tx_tlast(m_axis_tx_tlast),
    .m_axis_tx_tvalid(m_axis_tx_tvalid), .m_axis_tx_tuser(m_axis_tx_tuser),
    .m_al_waddr(m_al_waddr), .m_al_wdata(m_al_wdata),
    .m_al_wvalid(m_al_wvalid), .m_al_wready(m_al_wready),
    .m_al_araddr(m_al_araddr), .m_al_arvalid(m_al_arvalid), .m_al_arready(m_al_arready),
    .m_al_rdata(m_al_rdata), .m_al_rvalid(m_al_rvalid), .m_al_rready(m_al_rready)
);

`ifdef FORMAL
function sgt;   // a > b on a wrapping sequence counter
    input [7:0] a, b;
    input integer bits;
    reg   [7:0] d;
    begin
        d   = (a - b) & ((1 << bits) - 1);
        sgt = d != 0 && !d[bits-1];
    end
endfunction
`define SGT_D(a, b) sgt({{(8-DC){1'b0}}, a}, {{(8-DC){1'b0}}, b}, DC)
`define SGT_R(a, b) sgt({{(8-RC){1'b0}}, a}, {{(8-RC){1'b0}}, b}, RC)

function [31:0] bswap;
    input [31:0] x;
    bswap = { x[7:0], x[15:8], x[23:16], x[31:24] };
endfunction

// PCIe payload DW <-> AL DW byte order (DWISBE convention of the DUT)
function [31:0] al_order;
    input [31:0] x;
    al_order = (DWISBE != 0) == (ULTRA_SCALE != 0) ? bswap(x) : x;
endfunction

function [W-1:0] dw_mask;     // n DWs from lane 0
    input [15:0] n;
    integer i;
    begin
        for (i = 0; i < W; i = i + 1)
            dw_mask[i] = i < n;
    end
endfunction

function [15:0] min16;
    input [15:0] a, b;
    min16 = a < b ? a : b;
endfunction

function [15:0] max16;
    input [15:0] a, b;
    max16 = a > b ? a : b;
endfunction

reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) assume(rst_n == !f_init);
wire rst = !rst_n;

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;
reg f_chk = 1'b0;                           // a clocked check may look back
always @(posedge clk) f_chk <= !rst;

wire rx_hs = s_axis_rx_tvalid && s_axis_rx_tready;
wire tx_hs = m_axis_tx_tvalid && m_axis_tx_tready;
wire w_hs  = m_al_wvalid  && m_al_wready;
wire ar_hs = m_al_arvalid && m_al_arready;
wire r_hs  = m_al_rvalid  && m_al_rready;

////////////////////////////////////////////////////////////////////////////
// RX stream parser
reg  [BC-1:0] f_rx_beat;            // beat inside the current TLP
wire          rx_sop = f_rx_beat == 0;
reg           f_rx_held;            // beat on the bus was there last cycle
always @(posedge clk)
    f_rx_held <= !rst && s_axis_rx_tvalid && !s_axis_rx_tready;
wire          rx_new = s_axis_rx_tvalid && !f_rx_held;

// header fields as on the bus (US+: beat 0; 7S: beat 0, address beat 1)
wire [BUS_WIDTH-1:0] d = s_axis_rx_tdata;
wire [3:0]  b_type;
wire [6:0]  b_ft;
wire        b_r31;
wire [10:0] b_len;
wire [63:2] b_addr;
wire [1:0]  b_at;
wire [15:0] b_reqid;
wire [7:0]  b_tag;
wire [7:0]  b_func;
wire [2:0]  b_tc;
wire [2:0]  b_attr;
wire        b_ep;
wire [3:0]  b_fbe;
wire [3:0]  b_lbe;

// captured header fields
reg  [3:0]  c_type;
reg  [6:0]  c_ft;
reg  [10:0] c_len;
reg  [63:2] c_addr;
reg  [15:0] c_reqid;
reg  [7:0]  c_tag;
reg  [7:0]  c_func;
reg  [2:0]  c_tc;
reg  [2:0]  c_attr;
reg         c_ep;
reg  [3:0]  c_fbe;

generate
if (ULTRA_SCALE) begin : g_us
    // PG213 completer request descriptor
    assign b_at    = d[1:0];
    assign b_addr  = d[63:2];
    assign b_len   = d[74:64];
    assign b_type  = d[78:75];
    assign b_reqid = d[95:80];
    assign b_tag   = d[103:96];
    assign b_func  = d[111:104];
    assign b_tc    = d[123:121];
    assign b_attr  = d[126:124];
    assign b_ep    = 1'b0;
    assign b_fbe   = s_axis_rx_tuser[3:0];
    assign b_lbe   = s_axis_rx_tuser[7:4];
    assign b_ft    = 7'h0;
    assign b_r31   = 1'b0;
end else begin : g_s7
    // PG054: DW0 in [31:0], DW1 in [63:32]; header DW byte 0 in [31:24]
    assign b_len   = { 1'b0, d[9:0] };
    assign b_at    = d[11:10];
    assign b_attr  = { d[18], d[13:12] };
    assign b_ep    = d[14];
    assign b_tc    = d[22:20];
    assign b_ft    = d[30:24];
    assign b_r31   = d[31];
    assign b_fbe   = d[35:32];
    assign b_lbe   = d[39:36];
    assign b_tag   = d[47:40];
    assign b_reqid = d[63:48];
    // beat 1: DW2 (addr[31:2] or addr[63:32]), DW3 (addr[31:2] if 4DW)
    assign b_addr  = c_ft[5] ? { d[31:0], d[63:34] } : { 32'h0, d[31:2] };
    assign b_type  = 4'h0;
    assign b_func  = 8'h0;
end
endgenerate

wire [3:0]  cur_type  = rx_sop ? b_type  : c_type;
wire [6:0]  cur_ft    = rx_sop ? b_ft    : c_ft;
wire [10:0] cur_len   = rx_sop ? b_len   : c_len;
wire [15:0] cur_reqid = rx_sop ? b_reqid : c_reqid;
wire [7:0]  cur_tag   = rx_sop ? b_tag   : c_tag;
wire [7:0]  cur_func  = rx_sop ? b_func  : c_func;
wire [2:0]  cur_tc    = rx_sop ? b_tc    : c_tc;
wire [2:0]  cur_attr  = rx_sop ? b_attr  : c_attr;
wire        cur_ep    = rx_sop ? b_ep    : c_ep;
wire [3:0]  cur_fbe   = rx_sop ? b_fbe   : c_fbe;
wire [63:2] cur_addr  = ULTRA_SCALE ? (rx_sop ? b_addr : c_addr) :
                                      (f_rx_beat == 1 ? b_addr : c_addr);

// classification of the current TLP
wire        cur_is_rd = ULTRA_SCALE ? cur_type == 4'b0000 :
                        cur_ft == 7'b00_00000 || (EN64BIT && cur_ft == 7'b01_00000);
wire        cur_is_wr = ULTRA_SCALE ? cur_type == 4'b0001 :
                        cur_ft == 7'b10_00000 || (EN64BIT && cur_ft == 7'b11_00000);
wire        cur_ok    = cur_fbe == 4'hf && !cur_ep;
wire        cur_v_rd  = cur_is_rd && cur_ok;
wire        cur_v_wr  = cur_is_wr && cur_ok;
// US+ request types without payload: MemRd, IORd, MemRdLk, CfgRd0/1
wire        us_nodata = cur_type == 4'b0000 || cur_type == 4'b0010 || cur_type == 4'b0111 ||
                        cur_type == 4'b1000 || cur_type == 4'b1001;
wire [15:0] cur_hdr   = ULTRA_SCALE ? 16'd4 : (cur_ft[5] ? 16'd4 : 16'd3);
wire [15:0] cur_pl    = ULTRA_SCALE ? (us_nodata ? 16'd0 : {5'd0, cur_len}) :
                                      (cur_ft[6] ? {5'd0, cur_len} : 16'd0);
wire [15:0] cur_tot   = cur_hdr + cur_pl;
wire [15:0] rx_lastk  = (cur_tot - 1'b1) >> LW;
wire [15:0] rx_bstart = f_rx_beat * W;
wire [15:0] rx_bend   = min16(cur_tot, rx_bstart + W);
// payload DWs (of a valid MemWr) up to the end of / inside this beat
wire [15:0] rx_pl_end = (cur_v_wr && rx_bend > cur_hdr) ? rx_bend - cur_hdr : 16'd0;
wire [15:0] rx_pl_in  = (cur_v_wr && rx_bend > max16(cur_hdr, rx_bstart)) ?
                        rx_bend - max16(cur_hdr, rx_bstart) : 16'd0;

always @(posedge clk)
    if (rst) begin
        f_rx_beat <= 0;
    end else if (rx_hs) begin
        f_rx_beat <= s_axis_rx_tlast ? 0 : f_rx_beat + 1'b1;
        if (rx_sop) begin
            c_type  <= b_type;
            c_ft    <= b_ft;
            c_len   <= b_len;
            c_reqid <= b_reqid;
            c_tag   <= b_tag;
            c_func  <= b_func;
            c_tc    <= b_tc;
            c_attr  <= b_attr;
            c_ep    <= b_ep;
            c_fbe   <= b_fbe;
        end
        if (ULTRA_SCALE ? rx_sop : f_rx_beat == 1)
            c_addr  <= b_addr;
    end

////////////////////////////////////////////////////////////////////////////
// RX environment (AXI-S source of well-formed request TLPs)
(* anyconst *) reg  [LW-1:0] f_wl;     // tracked payload lane (see below)
(* anyconst *) reg  [LW-1:0] f_sl;     // TX lane checked for stability

// RX tdata held while stalled: header lanes 0..3 and the tracked lane f_wl
// (lanes the harness checks); the other lanes are left free, which only
// widens the environment (the DUT must not depend on them being held for
// any property checked here) and keeps the model small for 256 bits.
// Only tuser[7:0] (First / Last DW BE) is used by the DUT and the harness.
wire [W-1:0] rx_stab_lane;
genvar gl;
generate for (gl = 0; gl < W; gl = gl + 1) begin : g_stab
    assign rx_stab_lane[gl] = gl < 4 || gl == f_wl;
    always @(posedge clk)
        if (f_chk && $past(s_axis_rx_tvalid && !s_axis_rx_tready) && rx_stab_lane[gl])
            assume(s_axis_rx_tdata[gl*32 +: 32] == $past(s_axis_rx_tdata[gl*32 +: 32]));
end endgenerate
always @(*) begin
    if (rst)
        assume(!s_axis_rx_tvalid);
    if (s_axis_rx_tvalid) begin
        assume(f_rx_beat <= rx_lastk);
        assume(s_axis_rx_tlast == (f_rx_beat == rx_lastk));
        assume(s_axis_rx_tkeep == dw_mask(rx_bend - rx_bstart));
        if (ULTRA_SCALE)
            assume(cur_len <= LEN_MAX);
        else if (cur_ft[6])
            assume(cur_len >= 1 && cur_len <= LEN_MAX);
        if (cur_is_rd || cur_is_wr)
            assume(cur_len >= 1 && cur_len <= LEN_MAX);
        if (rx_sop) begin
            if (ULTRA_SCALE && (cur_is_rd || cur_is_wr))
                assume(b_at == 2'b00);
            if (!ULTRA_SCALE)
                assume(!b_r31);
            if (cur_is_rd || cur_is_wr)
                assume(b_lbe == (cur_len == 1 ? 4'h0 : 4'hf));
        end
    end
end

always @(posedge clk)
    if (f_chk && $past(s_axis_rx_tvalid && !s_axis_rx_tready)) begin
        assume(s_axis_rx_tvalid);
        assume(s_axis_rx_tkeep == $past(s_axis_rx_tkeep));
        assume(s_axis_rx_tlast == $past(s_axis_rx_tlast));
        assume(s_axis_rx_tuser[7:0] == $past(s_axis_rx_tuser[7:0]));
    end

////////////////////////////////////////////////////////////////////////////
// Write bookkeeping
reg  [DC-1:0] f_wdw;        // payload DWs of valid MemWr in accepted beats
reg  [DC-1:0] f_wbase;      // f_wdw at the start of the current TLP
reg  [DC-1:0] f_wr_cnt;     // AL write handshakes
wire [DC-1:0] cur_wbase = rx_sop ? f_wdw : f_wbase;
wire [DC-1:0] w_avail   = s_axis_rx_tvalid ? cur_wbase + rx_pl_end[DC-1:0] : f_wdw;
wire [DC-1:0] w_issued  = f_wr_cnt + m_al_wvalid;

always @(posedge clk)
    if (rst) begin
        f_wdw    <= 0;
        f_wbase  <= 0;
        f_wr_cnt <= 0;
    end else begin
        if (rx_hs) begin
            f_wdw <= f_wdw + rx_pl_in[DC-1:0];
            if (rx_sop)
                f_wbase <= f_wdw;
        end
        if (w_hs)
            f_wr_cnt <= f_wr_cnt + 1'b1;
    end

// tracked payload DW (lane f_wl of a beat, picked when the beat appears)
(* anyseq *)   wire          f_pick_w;
reg           f_tw;
reg [DC-1:0]  f_tw_idx;
reg [AWD-1:0] f_tw_addr;
reg [31:0]    f_tw_data;

wire [15:0]   tw_o  = rx_bstart + f_wl;
wire          tw_pl = cur_v_wr && tw_o >= cur_hdr && tw_o < cur_tot;
wire [15:0]   tw_p  = tw_o - cur_hdr;
wire          tw_hit = f_tw && m_al_wvalid && f_wr_cnt == f_tw_idx;

always @(posedge clk)
    if (rst)
        f_tw <= 1'b0;
    else if (tw_hit && m_al_wready)
        f_tw <= 1'b0;
    else if (!f_tw && rx_new && tw_pl && f_pick_w) begin
        f_tw      <= 1'b1;
        f_tw_idx  <= cur_wbase + tw_p[DC-1:0];
        f_tw_addr <= cur_addr[ADDR_WIDTH-1:2] + tw_p[AWD-1:0];
        f_tw_data <= d[f_wl*32 +: 32];
    end

////////////////////////////////////////////////////////////////////////////
// Read request queue (valid MemRd, pushed when the last header beat is taken)
reg  [QD*EW-1:0] q;
reg  [RC-1:0]    f_rq;      // pushed requests
reg  [RC-1:0]    f_arb;     // completed AR bursts
reg  [BC-1:0]    f_arbeat;  // AR beat in current burst
reg  [RC-1:0]    f_rcb;     // completed R bursts
reg  [BC-1:0]    f_rcbeat;  // R beat in current burst
reg  [RC-1:0]    f_cpl;     // completed CplD TLPs
reg  [BC-1:0]    f_txbeat;  // beat in current CplD

wire rd_push = rx_hs && cur_v_rd && (ULTRA_SCALE ? rx_sop : f_rx_beat == 1);
wire [LA-1:2] push_addr = cur_addr[LA-1:2];
wire [LB-1:0] push_len  = cur_len[LB-1:0];
wire [EW-1:0] push_ent  = { f_wdw, cur_attr, cur_tc, cur_func, cur_tag, cur_reqid, push_len, push_addr };

`define FV_ENTRY(name, index) \
wire [LA-1:2]  name``_addr; \
wire [LB-1:0]  name``_len; \
wire [15:0]    name``_reqid; \
wire [7:0]     name``_tag, name``_func; \
wire [2:0]     name``_tc, name``_attr; \
wire [DC-1:0]  name``_wdw; \
fv_p2al_unpack #(.LA(LA), .LB(LB), .DC(DC)) name``_unpack ( \
    .e(q[(index)*EW +: EW]), .addr(name``_addr), .len(name``_len), \
    .reqid(name``_reqid), .tag(name``_tag), .func(name``_func), \
    .tc(name``_tc), .attr(name``_attr), .wdw(name``_wdw));

`FV_ENTRY(ear, f_arb[1:0])
`FV_ENTRY(erc, f_rcb[1:0])
`FV_ENTRY(ecp, f_cpl[1:0])

wire rd_pend_ar  = `SGT_R(f_rq, f_arb);
wire rd_pend_rc  = `SGT_R(f_rq, f_rcb);
wire rd_pend_cpl = `SGT_R(f_rq, f_cpl);

////////////////////////////////////////////////////////////////////////////
// AL read slave model: in-order, RAM_QD outstanding, optional bypass
reg  [2:0] f_nout;
wire       r_byp = RAM_BYPASS && f_nout == 0 && ar_hs;

always @(*) begin
    if (rst)
        assume(!m_al_rvalid);
    if (m_al_rvalid)
        assume(f_nout != 0 || r_byp);
    if (m_al_arready)
        assume(f_nout < RAM_QD);
end

always @(posedge clk)
    if (f_chk && $past(m_al_rvalid && !m_al_rready)) begin
        assume(m_al_rvalid);
        assume(m_al_rdata == $past(m_al_rdata));
    end

always @(posedge clk)
    if (rst)
        f_nout <= 0;
    else
        f_nout <= f_nout + ar_hs - r_hs;

////////////////////////////////////////////////////////////////////////////
// Read counters
always @(posedge clk)
    if (rst) begin
        f_rq     <= 0;
        f_arb    <= 0;
        f_arbeat <= 0;
        f_rcb    <= 0;
        f_rcbeat <= 0;
        f_cpl    <= 0;
        f_txbeat <= 0;
    end else begin
        if (rd_push) begin
            q[f_rq[1:0]*EW +: EW] <= push_ent;
            f_rq <= f_rq + 1'b1;
        end
        if (ar_hs) begin
            if (f_arbeat + 1'b1 == ear_len) begin
                f_arbeat <= 0;
                f_arb    <= f_arb + 1'b1;
            end else
                f_arbeat <= f_arbeat + 1'b1;
        end
        if (r_hs) begin
            if (f_rcbeat + 1'b1 == erc_len) begin
                f_rcbeat <= 0;
                f_rcb    <= f_rcb + 1'b1;
            end else
                f_rcbeat <= f_rcbeat + 1'b1;
        end
        if (tx_hs) begin
            f_txbeat <= m_axis_tx_tlast ? 0 : f_txbeat + 1'b1;
            if (m_axis_tx_tlast)
                f_cpl <= f_cpl + 1'b1;
        end
    end

// tracked AL read response
(* anyseq *) wire f_pick_r;
reg           f_tr;
reg [RC-1:0]  f_tr_bn;
reg [BC-1:0]  f_tr_beat;
reg [31:0]    f_tr_data;
reg           f_tr_chk;     // its CplD DW has been seen

wire [15:0]   tr_o    = 16'd3 + f_tr_beat;          // DW offset in the CplD
wire [15:0]   tr_k    = tr_o >> LW;
wire [LW-1:0] tr_l    = tr_o[LW-1:0];
wire          tr_beat = f_tr && tx_hs && f_cpl == f_tr_bn && f_txbeat == tr_k;

always @(posedge clk)
    if (rst)
        f_tr <= 1'b0;
    else if (f_tr && tx_hs && m_axis_tx_tlast && f_cpl == f_tr_bn)
        f_tr <= 1'b0;
    else if (!f_tr && r_hs && f_pick_r) begin
        f_tr      <= 1'b1;
        f_tr_bn   <= f_rcb;
        f_tr_beat <= f_rcbeat;
        f_tr_data <= m_al_rdata;
    end

always @(posedge clk)
    if (rst || !f_tr || (tx_hs && m_axis_tx_tlast && f_cpl == f_tr_bn))
        f_tr_chk <= 1'b0;
    else if (tr_beat)
        f_tr_chk <= 1'b1;

////////////////////////////////////////////////////////////////////////////
// Expected completion of request f_cpl
wire [15:0] cp_len   = { {(16-LB){1'b0}}, ecp_len };
wire [15:0] cp_tot   = 16'd3 + cp_len;
wire [15:0] cp_lastk = (cp_tot - 1'b1) >> LW;
wire [15:0] cp_bst   = f_txbeat * W;
wire [15:0] cp_bend  = min16(cp_tot, cp_bst + W);
wire        cp_haspl = cp_bend > 3;
wire [15:0] cp_pmax  = cp_bend - 16'd4;              // last payload DW in beat
wire        cp_pmax_taken = `SGT_R(f_rcb, f_cpl) ||
                            f_rcb == f_cpl && {{(16-BC){1'b0}}, f_rcbeat} > cp_pmax;
wire [6:0]  cp_lowa  = { ecp_addr[6:2], 2'b00 };
wire [12:0] cp_bcnt  = { cp_len[10:0], 2'b00 };

// 7-Series CplD header (PCIe DW byte 0 in bits 31:24)
wire [31:0] s7_dw0 = { 1'b0, 2'b10, 5'b01010,               // Fmt=3DW+data, Type=Cpl
                       1'b0, ecp_tc, 1'b0,                  // T9, TC, T8
                       1'b0, 1'b0, 1'b0,                    // Attr[2] (IDO), LN, TH
                       1'b0, 1'b0, ecp_attr[1:0], 2'b00,    // TD, EP, Attr[1:0], AT
                       cp_len[9:0] };
wire [31:0] s7_dw1 = { cfg_completer_id, 3'b000, 1'b0,     // Completer ID, SC, BCM
                       cp_bcnt[11:0] };                     // Byte Count
wire [31:0] s7_dw2 = { ecp_reqid, ecp_tag, 1'b0, cp_lowa };

// US+ CC descriptor (PG213 completer completion descriptor), the completer
// bus number [87:80] is don't care with Completer ID Enable = 0. Attr[2]
// (IDO) of a completion is set by the completer independently of the request
// (PCIe base spec: only RO / NS are copied): either 0 or copied is accepted.
wire [95:0] us_cc_mask = ~(96'hff << 80) & ~(96'h1 << 94);
wire [95:0] us_cc = { 1'b0,                 // 95    force ECRC
                      ecp_attr,             // 94:92 attr
                      ecp_tc,               // 91:89 TC
                      1'b0,                 // 88    completer ID enable
                      8'h00,                // 87:80 completer bus (masked)
                      ecp_func,             // 79:72 target function
                      ecp_tag,              // 71:64 tag
                      ecp_reqid,            // 63:48 requester ID
                      1'b0,                 // 47    reserved
                      1'b0,                 // 46    poisoned
                      3'b000,               // 45:43 status SC
                      cp_len[10:0],         // 42:32 dword count
                      2'b00,                // 31:30 reserved
                      1'b0,                 // 29    locked read completion
                      cp_bcnt,              // 28:16 byte count
                      6'h00,                // 15:10 reserved
                      2'b00,                // 9:8   address type
                      1'b0,                 // 7     reserved
                      cp_lowa };            // 6:0   lower address

////////////////////////////////////////////////////////////////////////////
// Properties
always @(*) if (!rst) begin
    // G: bounded outstanding
    assert(!`SGT_R(f_arb, f_rq));
    assert(!`SGT_R(f_rcb, f_arb));
    assert(!`SGT_R(f_cpl, f_rcb));
    assert(!`SGT_R(f_rq, f_cpl + 2'd3));
    assert(!`SGT_D(f_wr_cnt, f_wdw + W));
    assert(!`SGT_D(f_wdw, f_wr_cnt + 2'd2));
    if (f_tw)
        assert(!`SGT_D(f_wr_cnt, f_tw_idx) && !`SGT_D(f_tw_idx, f_wr_cnt + W + 1));
    if (f_tr)
        assert(!`SGT_R(f_cpl, f_tr_bn) && !`SGT_R(f_tr_bn, f_rcb) &&
               (f_tr_bn != f_rcb || f_tr_beat < f_rcbeat));

    // B: AL writes
    if (m_al_wvalid)
        assert(`SGT_D(w_avail, f_wr_cnt));          // its DW has been presented
    assert(!`SGT_D(f_wdw, w_issued));                // accepted beats: all DWs issued
    if (tw_hit) begin
        assert(m_al_waddr == f_tw_addr);
        assert(m_al_wdata == al_order(f_tw_data));
    end

    // C: AL reads
    if (m_al_arvalid) begin
        assert(rd_pend_ar);
        assert(m_al_araddr == ear_addr[ADDR_WIDTH-1:2] + f_arbeat[AWD-1:0]);
        // F: read does not pass earlier writes
        if (SYNC_READ_WRITE && f_arbeat == 0)
            assert(!`SGT_D(ear_wdw, f_wr_cnt));
    end
    // F: later writes do not pass the read
    if (SYNC_READ_WRITE && rd_pend_rc && m_al_wvalid)
        assert(`SGT_D(erc_wdw, f_wr_cnt));

    // D, E: completions
    if (m_axis_tx_tvalid) begin
        assert(rd_pend_cpl);
        assert(m_axis_tx_tuser == 0);
        assert(m_axis_tx_tlast == (f_txbeat == cp_lastk));
        assert(m_axis_tx_tkeep == dw_mask(cp_bend - cp_bst));
        if (f_txbeat == 0) begin
            if (ULTRA_SCALE) begin
                assert((m_axis_tx_tdata[95:0] & us_cc_mask) == (us_cc & us_cc_mask));
                assert(!m_axis_tx_tdata[94] || ecp_attr[2]);
            end else begin
                assert({ m_axis_tx_tdata[63:19], m_axis_tx_tdata[17:0] } ==
                       { s7_dw1, s7_dw0[31:19], s7_dw0[17:0] });
                assert(!m_axis_tx_tdata[18] || ecp_attr[2]);
            end
        end
        if (!ULTRA_SCALE && f_txbeat == 1)
            assert(m_axis_tx_tdata[31:0] == s7_dw2);
        if (cp_haspl)
            assert(cp_pmax_taken);
        if (f_tr && f_cpl == f_tr_bn && f_txbeat == tr_k)
            assert(m_axis_tx_tdata[tr_l*32 +: 32] == al_order(f_tr_data));
    end
    if (f_tr && f_cpl == f_tr_bn && f_txbeat > tr_k)
        assert(f_tr_chk);
end

// A: AXI-S rules on the DUT driven channels
always @(posedge clk)
    if (f_past_valid && $past(rst) && !rst) begin
        assert(!m_axis_tx_tvalid);
        assert(!m_al_wvalid);
        assert(!m_al_arvalid);
    end

always @(posedge clk)
    if (f_chk && !rst) begin
        if ($past(m_axis_tx_tvalid && !m_axis_tx_tready)) begin
            assert(m_axis_tx_tvalid);
            // every lane: f_sl is free (header lanes are also compared with
            // the expected descriptor on every valid cycle)
            assert(m_axis_tx_tdata[f_sl*32 +: 32] == $past(m_axis_tx_tdata[f_sl*32 +: 32]));
            assert(m_axis_tx_tkeep == $past(m_axis_tx_tkeep));
            assert(m_axis_tx_tlast == $past(m_axis_tx_tlast));
            assert(m_axis_tx_tuser == $past(m_axis_tx_tuser));
        end
        if ($past(m_al_wvalid && !m_al_wready)) begin
            assert(m_al_wvalid);
            assert(m_al_waddr == $past(m_al_waddr));
            assert(m_al_wdata == $past(m_al_wdata));
        end
        if ($past(m_al_arvalid && !m_al_arready)) begin
            assert(m_al_arvalid);
            assert(m_al_araddr == $past(m_al_araddr));
        end
        // B: once the last beat of a TLP is taken all its writes are issued
        if ($past(rx_hs && s_axis_rx_tlast))
            assert(w_issued == f_wdw);
    end

////////////////////////////////////////////////////////////////////////////
// L: bounded liveness under a fair environment
generate if (LIVE) begin : g_live
    reg [3:0] c_tx, c_w, c_ar, c_r;
    reg [7:0] c_rx, c_rd;
    always @(posedge clk)
        if (rst) begin
            c_tx <= 0; c_w <= 0; c_ar <= 0; c_r <= 0; c_rx <= 0; c_rd <= 0;
        end else begin
            c_tx <= (m_axis_tx_tvalid && !m_axis_tx_tready) ? c_tx + 1'b1 : 0;
            c_w  <= (m_al_wvalid  && !m_al_wready)  ? c_w  + 1'b1 : 0;
            c_ar <= (m_al_arvalid && !m_al_arready) ? c_ar + 1'b1 : 0;
            c_r  <= (f_nout != 0  && !m_al_rvalid)  ? c_r  + 1'b1 : 0;
            c_rx <= (s_axis_rx_tvalid && !s_axis_rx_tready && c_rx != 8'hff) ? c_rx + 1'b1 : 0;
            c_rd <= (rd_pend_cpl && !(tx_hs && m_axis_tx_tlast) && c_rd != 8'hff) ? c_rd + 1'b1 : 0;
        end
    always @(*) if (!rst) begin
        if (c_tx >= STALL_MAX) assume(m_axis_tx_tready);
        if (c_w  >= STALL_MAX) assume(m_al_wready);
        if (c_ar >= STALL_MAX) assume(m_al_arready);
        if (c_r  >= STALL_MAX) assume(m_al_rvalid);
        assert(c_rx < LIVE_MAX);
        assert(c_rd < LIVE_MAX);
    end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// Covers
reg [2:0] f_wr_tlps, f_rd_tlps;
reg       f_wr_max, f_rd_max, f_w_seen, f_r_seen, f_drop, f_64;
always @(posedge clk)
    if (rst) begin
        f_wr_tlps <= 0;
        f_rd_tlps <= 0;
        f_wr_max  <= 0;
        f_rd_max  <= 0;
        f_w_seen  <= 0;
        f_r_seen  <= 0;
        f_drop    <= 0;
        f_64      <= 0;
    end else begin
        if (rx_hs && s_axis_rx_tlast && cur_v_wr && f_wr_tlps != 3'h7)
            f_wr_tlps <= f_wr_tlps + 1'b1;
        if (rx_hs && s_axis_rx_tlast && cur_v_wr && cur_len == LEN_MAX)
            f_wr_max <= 1'b1;
        if (tx_hs && m_axis_tx_tlast && f_rd_tlps != 3'h7)
            f_rd_tlps <= f_rd_tlps + 1'b1;
        if (tx_hs && m_axis_tx_tlast && ecp_len == LEN_MAX)
            f_rd_max <= 1'b1;
        if (tw_hit && m_al_wready)
            f_w_seen <= 1'b1;
        if (tr_beat)
            f_r_seen <= 1'b1;
        if (rx_hs && s_axis_rx_tlast && (cur_is_rd || cur_is_wr) && !cur_ok)
            f_drop <= 1'b1;
        if (rx_hs && !ULTRA_SCALE && cur_ft[5] && (cur_v_rd || cur_v_wr))
            f_64 <= 1'b1;
    end

always @(posedge clk) if (!rst) begin
    cover(f_wr_max && f_w_seen && w_issued == f_wdw && f_wr_cnt == f_wdw);
    cover(f_rd_max && f_r_seen);
    cover(f_wr_tlps >= 2 && f_rd_tlps >= 2);
    cover(f_drop && f_wr_tlps >= 1 && f_rd_tlps >= 1);
    if (!ULTRA_SCALE && EN64BIT)
        cover(f_64 && f_wr_tlps >= 1 && f_rd_tlps >= 1);
end
`endif

endmodule
