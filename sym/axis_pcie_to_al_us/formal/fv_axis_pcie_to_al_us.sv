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
//   US+       ULTRA_SCALE=1 BUS_WIDTH=128/256/512, PG213 CQ/CC, DWORD-aligned:
//             CQ: 4DW descriptor, payload follows at DW4
//             CC: 3DW descriptor, payload follows at DW3
//             512: CQ straddle (two TLPs per beat), framing by tuser
//             is_sop / is_eop only, CC tuser is_sop / is_eop / is_eop0_ptr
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
// Environment (512-bit, replaces the tkeep / tlast framing above):
//   * TLPs start at DW0 or DW8 only. A beat holds part A (the rest of a TLP
//     from the previous beat, or a TLP starting at DW0) and / or part B (a TLP
//     starting at DW8, only if A is absent or ends in DW0..7). A beat is never
//     empty. Any request types / lengths in any combination, so two MemRd,
//     MemWr + MemRd, MemRd + MemWr, ... in one beat.
//   * tuser is_sop / is_sop0_ptr / is_sop1_ptr / is_eop / is_eop0_ptr /
//     is_eop1_ptr / first_be / last_be consistent with that (PG213),
//     discontinue 0, tuser[96:0] held while stalled; tdata held on the
//     descriptor lanes 0..3, 8..11 and the tracked lane. tkeep and tlast are
//     free (not used by the DUT in this mode).
// Environment (AL slave):
//   * m_al_wready, m_al_arready, m_axis_tx_tready free.
//   * Read data: in-order, up to RAM_QD reads outstanding, arbitrary latency,
//     with RAM_BYPASS also zero latency (response in the AR cycle). rvalid /
//     rdata held until rready. rdata arbitrary.
//
// Bookkeeping: payload DWs of valid MemWr TLPs are numbered in stream order
// (the number of the DWs in fully accepted beats is f_wdw); AL write
// handshakes are numbered (f_wr_cnt). Valid MemRd requests are pushed into a
// queue when their last header beat is accepted (512: when the beat with
// their descriptor first appears, up to two per beat); AR bursts, R bursts and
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
//   H  512-bit CC tuser: is_sop[0] on the first beat only, is_eop[0] and
//      is_eop0_ptr (last DW) on the last beat only, all other bits 0.
//   H5 512 only, white-box helper invariants (DUT internals attached by the
//      .sby script, see f_p_*): request walker state / pending AL write
//      address and count vs the beat on the bus, MemRd descriptors on the bus
//      vs their queue entries, held request (pcie_req_*) vs its entry, the
//      rx_state / AR / R / CplD assembly state vs the read counters, the
//      tracked DWs vs the bus / CplD beat. They make all properties
//      3-inductive, so the 512 proof is k-induction (rIC3 does not converge
//      without them); they are proven together with the properties.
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
    parameter integer LIVE_MAX        = 40,
    parameter integer CQ_TUW          = (BUS_WIDTH == 512) ? 183 : 88,
    parameter integer CC_TUW          = (BUS_WIDTH == 512) ? 81 : 33
) (
    input  wire                         clk,
    input  wire                         rst_n,

    input  wire [BUS_WIDTH-1:0]         s_axis_rx_tdata,
    input  wire [BUS_WIDTH/32-1:0]      s_axis_rx_tkeep,
    input  wire                         s_axis_rx_tlast,
    input  wire                         s_axis_rx_tvalid,
    input  wire [CQ_TUW-1:0]            s_axis_rx_tuser,

    input  wire                         m_axis_tx_tready,

    input  wire                         m_al_wready,
    input  wire                         m_al_arready,
    input  wire [31:0]                  m_al_rdata,
    input  wire                         m_al_rvalid
);

localparam integer W   = BUS_WIDTH / 32;                 // DW per beat
localparam integer LW  = (W == 2) ? 1 : (W == 4) ? 2 : (W == 8) ? 3 : 4;
localparam integer US512 = ULTRA_SCALE != 0 && BUS_WIDTH == 512;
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
wire [CC_TUW-1:0]       m_axis_tx_tuser;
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
    assign rx_stab_lane[gl] = gl < 4 || (US512 && gl >= 8 && gl < 12) || gl == f_wl;
    always @(posedge clk)
        if (f_chk && $past(s_axis_rx_tvalid && !s_axis_rx_tready) && rx_stab_lane[gl])
            assume(s_axis_rx_tdata[gl*32 +: 32] == $past(s_axis_rx_tdata[gl*32 +: 32]));
end endgenerate
always @(*) begin
    if (rst)
        assume(!s_axis_rx_tvalid);
    if (s_axis_rx_tvalid && !US512) begin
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
        if (US512) begin
            assume(s_axis_rx_tuser[96:0] == $past(s_axis_rx_tuser[96:0]));
        end else begin
            assume(s_axis_rx_tkeep == $past(s_axis_rx_tkeep));
            assume(s_axis_rx_tlast == $past(s_axis_rx_tlast));
            assume(s_axis_rx_tuser[7:0] == $past(s_axis_rx_tuser[7:0]));
        end
    end

////////////////////////////////////////////////////////////////////////////
// Write bookkeeping
reg  [DC-1:0] f_wdw;        // payload DWs of valid MemWr in accepted beats
reg  [DC-1:0] f_wbase;      // f_wdw at the start of the current TLP
reg  [DC-1:0] f_wr_cnt;     // AL write handshakes

////////////////////////////////////////////////////////////////////////////
// 512-bit straddled CQ stream model (US512), replaces the per-TLP beat
// parser above. Part A of a beat: the rest of the TLP from the previous beat
// (c5_cont) or a TLP starting at DW0; part B: a TLP starting at DW8.
wire [15:0]    f5_pln;          // valid MemWr payload DWs in the beat on the bus
wire           f5_tw_pl;        // lane f_wl carries one of them
wire [DC-1:0]  f5_tw_idx;       //   its number in the write stream
wire [AWD-1:0] f5_tw_addr;      //   its AL address
wire           f5_push_a;       // valid MemRd descriptor at DW0
wire           f5_push_b;       // valid MemRd descriptor at DW8
wire [EW-1:0]  f5_ent_a, f5_ent_b;
wire           f5_ev_wr;        // accepted beat: a valid MemWr TLP ended
wire           f5_ev_wr_max;    //   .. with Length LEN_MAX
wire           f5_ev_drop;      //   a MemRd / MemWr with FBE != 4'hF
wire [3:0]     f5_ev_pair;      //   {cont + B, Rd + Rd, Rd + Wr, Wr + Rd}
wire           f5_pa, f5_pb;    // MemRd at DW0 / DW8 pushed, not yet taken by the DUT

// 512 helper invariants (H5) relate DUT internals to this model, so that the
// unbounded proof converges. Attached by the .sby script with
// 'connect -nounset -set' after flatten (usp_512* only, unused otherwise).
wire [1:0]     f_p_st;          // dut.g_rq_512.p5_st
wire           f_p_slot;        // dut.g_rq_512.p5_slot
wire           f_p_eopn;        // dut.g_rq_512.p5_eop_n
wire [3:0]     f_p_pos;         // dut.g_rq_512.p5_pos
wire           f_p_inc;         // dut.tx_inc_addr
wire           f_p_rqv;         // dut.pcie_req_valid
wire           f_p_rqp;         // dut.pcie_req_processed
wire [4:0]     f_p_rxst;        // dut.rx_state
wire [LA-1:2]  f_p_raddr;       // dut.pcie_req_addr
wire [7:0]     f_p_rlen;        // dut.pcie_len_dw
wire [15:0]    f_p_rid;         // dut.pcie_req_id
wire [7:0]     f_p_rtag;        // dut.pcie_tag
wire [7:0]     f_p_rfunc;       // dut.pcie_trg_func
wire [2:0]     f_p_rtc;         // dut.pcie_tc
wire [1:0]     f_p_rattr;       // dut.pcie_attr
wire [7:0]     f_p_rb;          // dut.pcie_len_dw_rb (R beats left)
wire [7:0]     f_p_rd;          // dut.pcie_len_dw_rd (AR beats left)

function us_nd;                 // US+ request types without payload
    input [3:0] t;
    us_nd = t == 4'b0000 || t == 4'b0010 || t == 4'b0111 || t == 4'b1000 || t == 4'b1001;
endfunction

generate if (US512) begin : g_s5
    reg            c5_cont;     // a TLP continues into the beat on the bus
    reg  [5:0]     c5_rem;      //   its DWs left
    reg            c5_wr;       //   it is a valid MemWr
    reg            c5_max;      //   its Length is LEN_MAX
    reg  [AWD-1:0] c5_addr;     //   AL address of its DW in lane 0

    wire [127:0] ha = d[127:0];
    wire [127:0] hb = d[383:256];
    wire [1:0]   t_sop = s_axis_rx_tuser[81:80];
    wire [1:0]   t_sp0 = s_axis_rx_tuser[83:82];
    wire [1:0]   t_sp1 = s_axis_rx_tuser[85:84];
    wire [1:0]   t_eop = s_axis_rx_tuser[87:86];
    wire [3:0]   t_ep0 = s_axis_rx_tuser[91:88];
    wire [3:0]   t_ep1 = s_axis_rx_tuser[95:92];

    wire a_new = t_sop[0] && t_sp0 == 2'd0;
    wire b_ex  = t_sop[1] || t_sop[0] && t_sp0 == 2'd2;
    wire a_ex  = c5_cont || a_new;

    wire [3:0]  a_type = ha[78:75];
    wire [3:0]  b_type = hb[78:75];
    wire [10:0] a_len  = ha[74:64];
    wire [10:0] b_len  = hb[74:64];
    // first_be / last_be [3:0] belong to the first TLP starting in the beat
    wire [3:0]  a_fbe  = s_axis_rx_tuser[3:0];
    wire [3:0]  a_lbe  = s_axis_rx_tuser[11:8];
    wire [3:0]  b_fbe  = a_new ? s_axis_rx_tuser[7:4]   : s_axis_rx_tuser[3:0];
    wire [3:0]  b_lbe  = a_new ? s_axis_rx_tuser[15:12] : s_axis_rx_tuser[11:8];
    wire a_rd  = a_type == 4'b0000;
    wire a_wr  = a_type == 4'b0001;
    wire b_rd  = b_type == 4'b0000;
    wire b_wr  = b_type == 4'b0001;
    wire a_vrd = a_rd && a_fbe == 4'hf;
    wire a_vwr = a_wr && a_fbe == 4'hf;
    wire b_vrd = b_rd && b_fbe == 4'hf;
    wire b_vwr = b_wr && b_fbe == 4'hf;

    // DWs of A from DW0 (or left), of B from DW8
    wire [15:0] a_tot  = c5_cont ? { 10'd0, c5_rem } :
                         16'd4 + (us_nd(a_type) ? 16'd0 : { 5'd0, a_len });
    wire [15:0] b_tot  = 16'd4 + (us_nd(b_type) ? 16'd0 : { 5'd0, b_len });
    wire        a_end  = a_tot <= 16;           // A ends in this beat
    wire        b_end  = b_tot <= 8;            // B ends in this beat
    wire [3:0]  a_last = a_tot[3:0] - 1'b1;
    wire [3:0]  b_last = b_tot[3:0] + 4'd7;

    // valid MemWr payload lanes: A [a_lo, a_hi), B [12, b_hi)
    wire        a_w    = a_ex && (c5_cont ? c5_wr : a_vwr);
    wire        b_w    = b_ex && b_vwr;
    wire [4:0]  a_lo   = c5_cont ? 5'd0 : 5'd4;
    wire [4:0]  a_hi   = a_end ? a_tot[4:0] : 5'd16;
    wire [4:0]  b_hi   = b_end ? b_tot[4:0] + 5'd8 : 5'd16;
    wire [4:0]  a_n    = a_w ? a_hi - a_lo : 5'd0;
    wire [4:0]  b_n    = b_w ? b_hi - 5'd12 : 5'd0;
    wire [AWD-1:0] a_base = c5_cont ? c5_addr : ha[ADDR_WIDTH-1:2];  // AL address of lane a_lo
    wire [AWD-1:0] b_base = hb[ADDR_WIDTH-1:2];                      // AL address of lane 12

    always @(*) if (s_axis_rx_tvalid) begin
        if (t_sop[0])
            assume(t_sp0 == 2'd0 || t_sp0 == 2'd2);
        if (t_sop[1])
            assume(t_sop[0] && t_sp0 == 2'd0 && t_sp1 == 2'd2);
        assume(!(c5_cont && a_new));
        assume(a_ex || b_ex);
        if (a_ex && b_ex)
            assume(a_tot <= 8);
        if (a_ex && a_end && b_ex && b_end)
            assume(t_eop == 2'b11 && t_ep0 == a_last && t_ep1 == b_last);
        else if (a_ex && a_end)
            assume(t_eop == 2'b01 && t_ep0 == a_last);
        else if (b_ex && b_end)
            assume(t_eop == 2'b01 && t_ep0 == b_last);
        else
            assume(t_eop == 2'b00);
        assume(!s_axis_rx_tuser[96]);           // discontinue
        if (a_new) begin
            assume(a_len <= LEN_MAX);
            if (a_rd || a_wr)
                assume(a_len >= 1 && ha[1:0] == 2'b00 && a_lbe == (a_len == 1 ? 4'h0 : 4'hf));
        end
        if (b_ex) begin
            assume(b_len <= LEN_MAX);
            if (b_rd || b_wr)
                assume(b_len >= 1 && hb[1:0] == 2'b00 && b_lbe == (b_len == 1 ? 4'h0 : 4'hf));
        end
    end

    always @(posedge clk)
        if (rst)
            c5_cont <= 1'b0;
        else if (rx_hs) begin
            if (b_ex && !b_end) begin
                c5_cont <= 1'b1;
                c5_rem  <= b_tot - 16'd8;
                c5_wr   <= b_w;
                c5_max  <= b_len == LEN_MAX;
                c5_addr <= b_base + 3'd4;
            end else if (a_ex && !a_end) begin
                c5_cont <= 1'b1;
                c5_rem  <= a_tot - 16'd16;
                c5_wr   <= a_w;
                c5_max  <= c5_cont ? c5_max : a_len == LEN_MAX;
                c5_addr <= a_base + (5'd16 - a_lo);
            end else
                c5_cont <= 1'b0;
        end

    wire [4:0] wl   = { 1'b0, f_wl };
    wire       tw_a = a_w && wl >= a_lo && wl < a_hi;
    wire       tw_b = b_w && wl >= 5'd12 && wl < b_hi;

    assign f5_pln     = { 11'd0, a_n } + { 11'd0, b_n };
    assign f5_tw_pl   = tw_a || tw_b;
    assign f5_tw_idx  = f_wdw + (tw_a ? wl - a_lo : a_n + wl - 5'd12);
    assign f5_tw_addr = tw_a ? a_base + (wl - a_lo) : b_base + (wl - 5'd12);
    assign f5_push_a  = a_new && a_vrd;
    assign f5_push_b  = b_ex && b_vrd;
    // { wdw, attr, tc, func, tag, reqid, len, addr }, B after A's payload
    assign f5_ent_a   = { f_wdw, ha[126:124], ha[123:121], ha[111:104], ha[103:96], ha[95:80],
                          a_len[LB-1:0], ha[LA-1:2] };
    assign f5_ent_b   = { f_wdw + { {(DC-5){1'b0}}, a_n }, hb[126:124], hb[123:121], hb[111:104],
                          hb[103:96], hb[95:80], b_len[LB-1:0], hb[LA-1:2] };
    assign f5_ev_wr     = rx_hs && (a_w && a_end || b_w && b_end);
    assign f5_ev_wr_max = rx_hs && (a_w && a_end && (c5_cont ? c5_max : a_len == LEN_MAX) ||
                                    b_w && b_end && b_len == LEN_MAX);
    assign f5_ev_drop   = rx_hs && (a_new && (a_rd || a_wr) && a_fbe != 4'hf ||
                                    b_ex && (b_rd || b_wr) && b_fbe != 4'hf);
    assign f5_ev_pair   = !rx_hs ? 4'd0 : { c5_cont && b_ex, a_new && a_vrd && b_ex && b_vrd,
                                            a_new && a_vrd && b_w, a_new && a_vwr && b_ex && b_vrd };

    // H5: walker state vs the beat on the bus. The parts of a beat are
    // handled in order: nothing yet (P_HDR, slot 0) / A payload (P_WR) /
    // A done, B header next (P_HDR, slot 1) / B payload (P_WR); A of a
    // dropped continued TLP is P_SKIP. Between beats the walker is at the
    // start of the next one (c5_*).
    wire          p_hdr  = f_p_st == 2'd0;
    wire          p_wr   = f_p_st == 2'd1;
    wire          p_skip = f_p_st == 2'd2;
    wire [4:0]    p_pos  = { 1'b0, f_p_pos };
    wire [DC-1:0] p_wi   = f_wr_cnt + m_al_wvalid;          // = w_issued
    wire [AWD-1:0] p_na  = m_al_waddr + f_p_inc;            // next AL write address
    wire [AWD-1:0] p_xa  = a_base + (p_pos - a_lo);         //   expected, part A
    wire [AWD-1:0] p_xb  = b_base + (p_pos - 5'd12);        //   expected, part B

    wire s_hdr0 = p_hdr && !f_p_slot && !f_p_eopn && !c5_cont && p_wi == f_wdw;
    wire s_skip = p_skip && !f_p_slot && !f_p_eopn && c5_cont && !c5_wr && p_wi == f_wdw;
    wire s_aw   = p_wr && !f_p_eopn && a_w && p_pos >= a_lo && p_pos < a_hi &&
                  p_wi == f_wdw + (p_pos - a_lo) && p_na == p_xa &&
                  f_p_inc == (c5_cont || p_pos != a_lo);
    wire s_hdr1 = p_hdr && f_p_slot && f_p_eopn && a_ex && a_end && b_ex && p_wi == f_wdw + a_n;
    wire s_bw   = p_wr && f_p_eopn == a_ex && b_w && p_pos >= 5'd12 && p_pos < b_hi &&
                  p_wi == f_wdw + a_n + (p_pos - 5'd12) && p_na == p_xb &&
                  f_p_inc == (p_pos != 5'd12);
    // start of a beat, the bus may be idle
    wire s_beg  = c5_cont ? (c5_wr ? p_wr && f_p_pos == 4'd0 && !f_p_eopn && f_p_inc &&
                                     p_na == c5_addr && p_wi == f_wdw
                                   : s_skip)
                          : s_hdr0;

    always @(*) if (!rst) begin
        if (s_axis_rx_tvalid)
            assert(s_beg || s_aw || s_hdr1 || s_bw);
        else
            assert(s_beg);
    end

    // a MemRd descriptor is taken in P_HDR: A while nothing of the beat is
    // done, B together with the beat
    assign f5_pa = s_axis_rx_tvalid && a_new && a_vrd && p_hdr && !f_p_slot;
    assign f5_pb = s_axis_rx_tvalid && b_ex && b_vrd;
end else begin : g_s5_off
    assign f5_pa        = 1'b0;
    assign f5_pb        = 1'b0;
    assign f5_pln       = 16'd0;
    assign f5_tw_pl     = 1'b0;
    assign f5_tw_idx    = 0;
    assign f5_tw_addr   = 0;
    assign f5_push_a    = 1'b0;
    assign f5_push_b    = 1'b0;
    assign f5_ent_a     = 0;
    assign f5_ent_b     = 0;
    assign f5_ev_wr     = 1'b0;
    assign f5_ev_wr_max = 1'b0;
    assign f5_ev_drop   = 1'b0;
    assign f5_ev_pair   = 4'd0;
end endgenerate

wire [DC-1:0] cur_wbase = rx_sop ? f_wdw : f_wbase;
wire [DC-1:0] w_avail   = !s_axis_rx_tvalid ? f_wdw :
                          US512 ? f_wdw + f5_pln[DC-1:0] : cur_wbase + rx_pl_end[DC-1:0];
wire [DC-1:0] w_issued  = f_wr_cnt + m_al_wvalid;

always @(posedge clk)
    if (rst) begin
        f_wdw    <= 0;
        f_wbase  <= 0;
        f_wr_cnt <= 0;
    end else begin
        if (rx_hs) begin
            f_wdw <= f_wdw + (US512 ? f5_pln[DC-1:0] : rx_pl_in[DC-1:0]);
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
    else if (!f_tw && rx_new && (US512 ? f5_tw_pl : tw_pl) && f_pick_w) begin
        f_tw      <= 1'b1;
        f_tw_idx  <= US512 ? f5_tw_idx  : cur_wbase + tw_p[DC-1:0];
        f_tw_addr <= US512 ? f5_tw_addr : cur_addr[ADDR_WIDTH-1:2] + tw_p[AWD-1:0];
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

wire rd_push = !US512 && rx_hs && cur_v_rd && (ULTRA_SCALE ? rx_sop : f_rx_beat == 1);
// 512: pushed when the beat appears (the DUT may start a MemRd at DW0 before
// it takes the beat), A before B
wire rd_push_a = US512 && rx_new && f5_push_a;
wire rd_push_b = US512 && rx_new && f5_push_b;
wire [1:0] rd_npush = rd_push + rd_push_a + rd_push_b;
wire [1:0] q_i1 = f_rq[1:0] + 2'd1;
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

// H5 (512): MemRd requests taken by the DUT (pushed ones minus those still
// on the bus), the queue entries of the ones on the bus, the request held in
// pcie_req_* before it is started, and the tracked write DW before it is issued
// (pushed at rx_new: counted in f_rq from the next cycle on)
wire          h5_pa = f5_pa && f_rx_held;
wire          h5_pb = f5_pb && f_rx_held;
wire [RC-1:0] k5    = f_rq - h5_pa - h5_pb;
wire [1:0]    k5_a  = f_rq[1:0] - 2'd1 - h5_pb;
wire [1:0]    k5_b  = f_rq[1:0] - 2'd1;
wire [1:0]    k5_r  = k5[1:0] - 2'd1;
`FV_ENTRY(epr, k5_r)
wire          p5_ns = f_p_rqv && !f_p_rqp && (!SYNC_READ_WRITE || f_p_rxst == 5'd0);

generate if (US512) begin : g_h5
    always @(*) if (!rst) begin
        assert(!`SGT_R(k5, f_cpl + 3'd2));
        assert(!`SGT_R(f_arb, k5));
        if (h5_pa)
            assert(q[k5_a*EW +: EW] == f5_ent_a);
        if (h5_pb)
            assert(q[k5_b*EW +: EW] == f5_ent_b);
        if (p5_ns) begin
            assert(`SGT_R(k5, f_cpl));
            assert(f_p_raddr == epr_addr && f_p_rlen == { {(8-LB){1'b0}}, epr_len } &&
                   f_p_rid == epr_reqid && f_p_rtag == epr_tag && f_p_rfunc == epr_func &&
                   f_p_rtc == epr_tc && f_p_rattr == epr_attr[1:0]);
            if (f_p_rxst == 5'd0)
                assert(f_arb == k5 - 1'b1 && f_arbeat == 0 && f_rcb == k5 - 1'b1 && f_rcbeat == 0);
        end
        if (f_tw && !`SGT_D(w_issued, f_tw_idx))
            assert(s_axis_rx_tvalid && f5_tw_pl && f_tw_idx == f5_tw_idx &&
                   f_tw_addr == f5_tw_addr && f_tw_data == d[f_wl*32 +: 32]);
    end
end endgenerate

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
        if (rd_npush != 0)
            q[f_rq[1:0]*EW +: EW] <= rd_push_a ? f5_ent_a : rd_push_b ? f5_ent_b : push_ent;
        if (rd_npush == 2)
            q[q_i1*EW +: EW] <= f5_ent_b;
        f_rq <= f_rq + rd_npush;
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
// H5 (512): completion path. Request f_rcb is in the rx_state FSM (DW
// states), its next R DW goes to CplD offset 3 + f_rcbeat; in RX_RESET the
// last CplD beat of f_cpl may still be on the bus.
wire [15:0] h5_o    = 16'd3 + f_rcbeat;                 // CplD DW offset of next R
wire [3:0]  h5_ol   = h5_o[3:0];
wire [15:0] h5_ok   = h5_o >> 4;
wire        h5_busy = f_p_rxst != 5'd0;
wire [15:0] h5_nout = (f_arb == f_rcb) ? f_arbeat - f_rcbeat : erc_len - f_rcbeat;
wire [RC-1:0] h5_rq_cpl = f_rq - f_cpl;

generate if (US512) begin : g_h5c
    integer j;
    always @(*) if (!rst) begin
        assert(f_p_rxst <= 5'd16);
        assert(h5_rq_cpl <= 4);
        assert(k5 == f_rcb + h5_busy + p5_ns);
        for (j = 0; j < QD; j = j + 1)
            if (((j - f_cpl) & 3) < h5_rq_cpl)
                assert(q[j*EW + (LA-2) +: LB] >= 1 && q[j*EW + (LA-2) +: LB] <= LEN_MAX);
        assert(!f_p_rqp || f_p_rqv);
        if (SYNC_READ_WRITE && h5_busy)
            assert(f_p_rqv && !f_p_rqp);
        if (SYNC_READ_WRITE && p5_ns)
            assert(!m_al_wvalid && f_wr_cnt == epr_wdw);
        if (SYNC_READ_WRITE && h5_busy)
            assert(!m_al_wvalid && f_wr_cnt == erc_wdw);
        // SYNC: no MemWr payload is walked while a MemRd is outstanding (a
        // later MemWr header waits for it, an earlier one is done before it)
        if (SYNC_READ_WRITE && (p5_ns || h5_busy))
            assert(f_p_st != 2'd1);

        // AR
        if (m_al_arvalid)
            assert(h5_busy && f_arb == f_rcb && f_arbeat < ear_len && f_p_rd == ear_len - f_arbeat);
        else if (h5_busy)
            assert(f_arb == f_rcb + 1'b1 && f_arbeat == 0);
        else
            assert(f_arb == f_rcb && f_arbeat == 0 && f_rcbeat == 0);
        assert(f_nout == h5_nout[2:0] && h5_nout <= RAM_QD);

        // R / CplD assembly
        if (h5_busy) begin
            assert(f_rcb == f_cpl && f_p_rb == ecp_len - f_rcbeat && f_rcbeat < ecp_len);
            assert(f_p_rxst - 1'b1 == h5_ol && !m_axis_tx_tlast);
            if (m_axis_tx_tvalid)
                assert(h5_ol == 0 && f_txbeat + 1'b1 == h5_ok);
            else begin
                assert(f_txbeat == h5_ok);
                if (h5_ol > (f_txbeat == 0 ? 4'd3 : 4'd0))
                    assert(m_axis_tx_tkeep == dw_mask(h5_ol) && m_axis_tx_tuser[11:8] == h5_ol - 1'b1);
            end
        end else if (m_axis_tx_tvalid)
            assert(m_axis_tx_tlast && f_rcb == f_cpl + 1'b1 && f_txbeat == cp_lastk);
        else
            assert(f_rcb == f_cpl && f_txbeat == 0);
        if (h5_busy || m_axis_tx_tvalid) begin
            assert(m_axis_tx_tuser[0] == (f_txbeat == 0));
            if (f_txbeat == 0) begin
                assert((m_axis_tx_tdata[95:0] & us_cc_mask) == (us_cc & us_cc_mask));
                assert(!m_axis_tx_tdata[94] || ecp_attr[2]);
            end
        end
        assert(m_axis_tx_tuser[CC_TUW-1:12] == 0 && m_axis_tx_tuser[7:1] == { 1'b0, m_axis_tx_tlast, 5'd0 });

        // tracked R DW: in the CplD beat under assembly / on the bus
        if (f_tr) begin
            assert(f_tr_bn == f_cpl && (h5_busy || m_axis_tx_tvalid));
            assert(f_tr_chk == (f_txbeat > tr_k));
            if (f_txbeat == tr_k)
                assert(m_axis_tx_tdata[tr_l*32 +: 32] == al_order(f_tr_data));
        end

        // stream model
        if (g_s5.c5_cont)
            assert(g_s5.c5_rem >= 1 && g_s5.c5_rem <= LEN_MAX - 4);
    end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// Properties
always @(*) if (!rst) begin
    // G: bounded outstanding
    assert(!`SGT_R(f_arb, f_rq));
    assert(!`SGT_R(f_rcb, f_arb));
    assert(!`SGT_R(f_cpl, f_rcb));
    assert(!`SGT_R(f_rq, f_cpl + (US512 ? 3'd4 : 3'd3)));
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
        if (US512) begin
            // H: 512-bit CC framing in tuser
            assert(m_axis_tx_tuser[7:0] == { 1'b0, m_axis_tx_tlast, 4'b0000, 1'b0, f_txbeat == 0 });
            if (m_axis_tx_tlast)
                assert(m_axis_tx_tuser[11:8] == cp_bend - cp_bst - 1'b1);
            assert(m_axis_tx_tuser[CC_TUW-1:12] == 0);
        end else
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
        // (512: the beat is taken only once all its TLP parts are done)
        if ($past(rx_hs && (US512 || s_axis_rx_tlast)))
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
wire ev_wr     = US512 ? f5_ev_wr     : rx_hs && s_axis_rx_tlast && cur_v_wr;
wire ev_wr_max = US512 ? f5_ev_wr_max : rx_hs && s_axis_rx_tlast && cur_v_wr && cur_len == LEN_MAX;
wire ev_drop   = US512 ? f5_ev_drop   : rx_hs && s_axis_rx_tlast && (cur_is_rd || cur_is_wr) && !cur_ok;
reg [2:0] f_wr_tlps, f_rd_tlps;
reg       f_wr_max, f_rd_max, f_w_seen, f_r_seen, f_drop, f_64;
reg [3:0] f_pair;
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
        f_pair    <= 0;
    end else begin
        if (ev_wr && f_wr_tlps != 3'h7)
            f_wr_tlps <= f_wr_tlps + 1'b1;
        if (ev_wr_max)
            f_wr_max <= 1'b1;
        f_pair <= f_pair | f5_ev_pair;
        if (tx_hs && m_axis_tx_tlast && f_rd_tlps != 3'h7)
            f_rd_tlps <= f_rd_tlps + 1'b1;
        if (tx_hs && m_axis_tx_tlast && ecp_len == LEN_MAX)
            f_rd_max <= 1'b1;
        if (tw_hit && m_al_wready)
            f_w_seen <= 1'b1;
        if (tr_beat)
            f_r_seen <= 1'b1;
        if (ev_drop)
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
    if (US512) begin
        // two TLPs in one beat, all their AL accesses / completions done
        cover(f_pair[0] && f_rd_tlps >= 1 && f_wr_cnt == f_wdw && w_issued == f_wdw);  // Wr + Rd
        cover(f_pair[1] && f_rd_tlps >= 1 && f_wr_cnt == f_wdw && w_issued == f_wdw);  // Rd + Wr
        cover(f_pair[2] && f_rd_tlps >= 2);                                            // Rd + Rd
        cover(f_pair[3] && f_wr_tlps >= 2 && f_wr_cnt == f_wdw && w_issued == f_wdw);  // cont + B
    end
end
`endif

endmodule
