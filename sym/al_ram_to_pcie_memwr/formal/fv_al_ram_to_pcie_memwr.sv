// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for al_ram_to_pcie_memwr (SymbiYosys).
//
// Modes (task parameters):
//   7-Series  ULTRA_SCALE=0 DATA_BITS=3 (64-bit TX AXI-S, DW byte order
//             swapped), EN64BIT=0 -> 3DW MemWr only (32-bit remote address)
//             EN64BIT=1 -> 4DW MemWr when remote address >= 4 GiB, else 3DW
//   US+       ULTRA_SCALE=1 DATA_BITS=4/5 (128/256-bit RQ), address-aligned
//             mode: descriptor beat, then payload starting at lane 0
//   EARLY_CNF 0/1
//
// Environment:
//   * rst in the first cycle only.
//   * s_tcq (request) source is AXI-S: valid + payload held until ready.
//   * cfg_pcie_reqid / cfg_pcie_attr constant (arbitrary).
//   * m_axis_tx_tready, s_tcq_cready, pcie7s_tx_buf_av, pcieus_tx_busy free
//     (TX_BUF_CTRL=1 so the gating inputs are live).
//   * RAM: in-order read slave, up to RAM_QD reads outstanding, arbitrary
//     arready / response latency; with RAM_BYPASS also zero latency (response
//     in the request cycle, as alrdwr_to_bram BRAM_STAGES=0). rvalid / rdata
//     held until rready, rid echoes arid. rdata is arbitrary.
//
// Bookkeeping: requests are numbered by s_tcq handshake (h). AR bursts, RAM
// responses, TLPs and confirmations are numbered in order of appearance. The
// request presented on s_tcq but not yet accepted is request h ("live"); one
// accepted request (picked non-deterministically) is remembered ("tracked").
// Checks that need the request fields are done when the referenced request
// is live or tracked; since the pick is free, every request is covered.
// Likewise one RAM response (and one DW lane of it) is tracked to the TX
// stream.
//
// Properties:
//   A  AXI-S rules on every stream the DUT drives (tx, ar, cnf): valid and
//      payload stable until ready; valid low after reset.
//   B  RAM reads: burst n reads exactly laddr_n .. laddr_n+len_n, arid only on
//      the last beat; only for a request that is presented (no read for a
//      request that is not on s_tcq yet).
//   C  TLP n (header): 7-Series 3DW/4DW MemWr header and address, US+ RQ
//      descriptor + tuser; length field = (len_n+1)*DW_per_beat.
//   D  TLP n (framing): tlast exactly on the last beat, tkeep correct
//      (7-Series 3DW: odd total -> last beat tkeep 01), so no extra data is
//      written and no data is missing.
//   E  Data: payload DW p of TLP n is DW p of RAM response sequence of burst
//      n (7-Series: byte-swapped per DW); payload is only sent once its RAM
//      response has been consumed (no data lost, duplicated or invented).
//   F  Confirmation: one per request, in order, after acceptance, ctag ==
//      request tag; EARLY_CNF=0: after all RAM data of the request consumed,
//      EARLY_CNF=1: after all RAM reads of the request issued; at most one
//      TLP ahead of confirmations (a confirmation is never dropped).
//   G  Gating: a RAM read burst (new request) only starts if the cycle the
//      decision was made the gate was open (US: !pcieus_tx_busy, 7S:
//      pcie7s_tx_buf_av > S7_TX_BUF_AV).
//   H  Bounded outstanding (guards sequence counter wrap).
`default_nettype none

module fv_memwr_req_lookup #(
    parameter integer CW  = 4,
    parameter integer AW  = 4,
    parameter integer LB  = 2,
    parameter integer TW  = 2
) (
    input  wire [CW-1:0] idx,
    input  wire [CW-1:0] h,
    input  wire          live_valid,
    input  wire [AW-1:0] live_laddr,
    input  wire [63:0]   live_raddr,
    input  wire [LB-1:0] live_len,
    input  wire [TW-1:0] live_tag,
    input  wire          trk,
    input  wire [CW-1:0] trk_seq,
    input  wire [AW-1:0] trk_laddr,
    input  wire [63:0]   trk_raddr,
    input  wire [LB-1:0] trk_len,
    input  wire [TW-1:0] trk_tag,
    output wire          is_live,
    output wire          known,
    output wire [AW-1:0] laddr,
    output wire [63:0]   raddr,
    output wire [LB-1:0] len,
    output wire [TW-1:0] tag
);
assign is_live = live_valid && idx == h;
wire   is_trk  = trk && idx == trk_seq;
assign known   = is_live || is_trk;
assign laddr   = is_live ? live_laddr : trk_laddr;
assign raddr   = is_live ? live_raddr : trk_raddr;
assign len     = is_live ? live_len   : trk_len;
assign tag     = is_live ? live_tag   : trk_tag;
endmodule


module fv_al_ram_to_pcie_memwr #(
    parameter integer ULTRA_SCALE       = 0,
    parameter integer DATA_BITS         = 3,
    parameter integer EN64BIT           = 0,
    parameter integer REMOTE_ADDR_WIDTH = 32,
    parameter integer EARLY_CNF         = 0,
    parameter integer LADDR_BITS        = 4,   // local address width in beats
    parameter integer REQUEST_LEN_BITS  = 2,
    parameter integer MEM_TAG           = 2,
    parameter integer S7_TX_BUF_AV      = 4,
    parameter integer RAM_QD            = 2,   // RAM: max outstanding reads
    parameter integer RAM_BYPASS        = 1    // RAM: allow zero latency
) (
    input  wire                                     clk,
    input  wire                                     rst,

    input  wire                                     s_tcq_valid,
    input  wire [LADDR_BITS-1:0]                    s_tcq_laddr,
    input  wire [REMOTE_ADDR_WIDTH-1:DATA_BITS]     s_tcq_raddr,
    input  wire [REQUEST_LEN_BITS-1:0]              s_tcq_length,
    input  wire [MEM_TAG-1:0]                       s_tcq_tag,
    input  wire                                     s_tcq_cready,

    input  wire [5:0]                               pcie7s_tx_buf_av,
    input  wire                                     pcieus_tx_busy,
    input  wire                                     m_axis_tx_tready,

    input  wire                                     m_al_arready,
    input  wire [(8<<DATA_BITS)-1:0]                m_al_rdata,
    input  wire                                     m_al_rvalid
);

localparam integer DWID = 8 << DATA_BITS;          // TX / RAM data width
localparam integer LW   = DATA_BITS - 2;           // log2(DW per beat)
localparam integer W    = 1 << LW;                 // DW per beat
localparam integer UW   = ULTRA_SCALE ? 62 : 1;
localparam integer AW   = LADDR_BITS;
localparam integer LB   = REQUEST_LEN_BITS;
localparam integer TW   = MEM_TAG;
localparam integer CW   = 4;                       // sequence counters
localparam integer BW   = LB + 1;                  // beat-in-burst counter
localparam integer TBW  = LB + 3;                  // beat-in-TLP counter
localparam integer EW   = CW + BW + 1;             // RAM queue entry

////////////////////////////////////////////////////////////////////////////
// DUT
wire                  s_tcq_ready;
wire                  s_tcq_cvalid;
wire [TW-1:0]         s_tcq_ctag;
wire [DWID-1:0]       m_axis_tx_tdata;
wire [W-1:0]          m_axis_tx_tkeep;
wire                  m_axis_tx_tlast;
wire                  m_axis_tx_tvalid;
wire [UW-1:0]         m_axis_tx_tuser;
wire [AW-1:0]         m_al_araddr;
wire                  m_al_arvalid;
wire                  m_al_arid;
wire                  m_al_rready;
wire                  m_al_rid;

(* anyconst *) reg [15:0] cfg_pcie_reqid;
(* anyconst *) reg [1:0]  cfg_pcie_attr;

al_ram_to_pcie_memwr #(
    .LOCAL_ADDR_WIDTH(LADDR_BITS + DATA_BITS),
    .REMOTE_ADDR_WIDTH(REMOTE_ADDR_WIDTH),
    .MEM_TAG(MEM_TAG),
    .REQUEST_LEN_BITS(REQUEST_LEN_BITS),
    .DATA_BITS(DATA_BITS),
    .ULTRA_SCALE(ULTRA_SCALE),
    .EARLY_CNF(EARLY_CNF[0]),
    .S7_TX_BUF_AV(S7_TX_BUF_AV),
    .TX_BUF_CTRL(1),
    .EN64BIT(EN64BIT)
) dut (
    .clk(clk), .rst(rst),
    .s_tcq_valid(s_tcq_valid), .s_tcq_ready(s_tcq_ready),
    .s_tcq_laddr(s_tcq_laddr), .s_tcq_raddr(s_tcq_raddr),
    .s_tcq_length(s_tcq_length), .s_tcq_tag(s_tcq_tag),
    .s_tcq_cvalid(s_tcq_cvalid), .s_tcq_cready(s_tcq_cready), .s_tcq_ctag(s_tcq_ctag),
    .cfg_pcie_reqid(cfg_pcie_reqid), .cfg_pcie_attr(cfg_pcie_attr),
    .pcie7s_tx_buf_av(pcie7s_tx_buf_av), .pcieus_tx_busy(pcieus_tx_busy),
    .m_axis_tx_tready(m_axis_tx_tready), .m_axis_tx_tdata(m_axis_tx_tdata),
    .m_axis_tx_tkeep(m_axis_tx_tkeep), .m_axis_tx_tlast(m_axis_tx_tlast),
    .m_axis_tx_tvalid(m_axis_tx_tvalid), .m_axis_tx_tuser(m_axis_tx_tuser),
    .m_al_araddr(m_al_araddr), .m_al_arvalid(m_al_arvalid), .m_al_arid(m_al_arid),
    .m_al_arready(m_al_arready),
    .m_al_rdata(m_al_rdata), .m_al_rvalid(m_al_rvalid), .m_al_rready(m_al_rready),
    .m_al_rid(m_al_rid)
);

`ifdef FORMAL
function sgt;   // a > b on a wrapping sequence counter
    input [CW-1:0] a, b;
    reg   [CW-1:0] d;
    begin d = a - b; sgt = !d[CW-1] && d != 0; end
endfunction

function [31:0] bswap;
    input [31:0] x;
    bswap = { x[7:0], x[15:8], x[23:16], x[31:24] };
endfunction

reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) assume(rst == f_init);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;
reg f_chk = 1'b0;                           // a clocked check may look back
always @(posedge clk) f_chk <= !rst;

wire tcq_hs = s_tcq_valid  && s_tcq_ready;
wire cnf_hs = s_tcq_cvalid && s_tcq_cready;
wire tx_hs  = m_axis_tx_tvalid && m_axis_tx_tready;
wire ar_hs  = m_al_arvalid && m_al_arready;
wire r_hs   = m_al_rvalid  && m_al_rready;

wire [63:0] live_raddr = { s_tcq_raddr, {DATA_BITS{1'b0}} };

////////////////////////////////////////////////////////////////////////////
// Request source (AXI-S)
always @(*) if (rst) assume(!s_tcq_valid);

always @(posedge clk)
    if (f_chk && $past(s_tcq_valid && !s_tcq_ready)) begin
        assume(s_tcq_valid);
        assume(s_tcq_laddr  == $past(s_tcq_laddr));
        assume(s_tcq_raddr  == $past(s_tcq_raddr));
        assume(s_tcq_length == $past(s_tcq_length));
        assume(s_tcq_tag    == $past(s_tcq_tag));
    end

////////////////////////////////////////////////////////////////////////////
// Sequence counters
reg [CW-1:0]  f_req;          // accepted requests (h)
reg [CW-1:0]  f_ar_bn;        // completed RAM read bursts
reg [BW-1:0]  f_ar_beat;      // beat inside current read burst
reg [CW-1:0]  f_rc_bn;        // next RAM response expected: burst
reg [BW-1:0]  f_rc_beat;      //                             beat
reg [CW-1:0]  f_tx_pkt;       // completed TLPs
reg [TBW-1:0] f_tx_beat;      // beat inside current TLP
reg [CW-1:0]  f_cnf;          // delivered confirmations

////////////////////////////////////////////////////////////////////////////
// RAM model: in-order queue of outstanding reads {burst, beat, arid}
reg  [RAM_QD*EW-1:0] q;
reg  [3:0]           q_cnt;
wire                 q_empty = q_cnt == 0;
wire [EW-1:0]        ar_ent  = { f_ar_bn, f_ar_beat, m_al_arid };
wire                 byp     = RAM_BYPASS && q_empty && ar_hs;
wire [EW-1:0]        head    = q_empty ? ar_ent : q[EW-1:0];
wire [CW-1:0]        head_bn   = head[EW-1 -: CW];
wire [BW-1:0]        head_beat = head[BW:1];
wire                 head_id   = head[0];

assign m_al_rid = head_id;

always @(*) begin
    if (rst)
        assume(!m_al_rvalid);
    if (m_al_rvalid)
        assume(!q_empty || byp);
    if (m_al_arready)
        assume(q_cnt < RAM_QD);
end

always @(posedge clk)
    if (f_chk && $past(m_al_rvalid && !m_al_rready)) begin
        assume(m_al_rvalid);
        assume(m_al_rdata == $past(m_al_rdata));
    end

reg [RAM_QD*EW-1:0] q_pop;
reg [3:0]           q_cnt_pop;
always @(*) begin
    q_pop     = q;
    q_cnt_pop = q_cnt;
    if (r_hs && !q_empty) begin
        q_pop     = q >> EW;
        q_cnt_pop = q_cnt - 1'b1;
    end
end

always @(posedge clk)
    if (rst) begin
        q_cnt <= 0;
    end else begin
        q     <= q_pop;
        q_cnt <= q_cnt_pop;
        if (ar_hs && !(r_hs && q_empty)) begin
            q[q_cnt_pop*EW +: EW] <= ar_ent;
            q_cnt                 <= q_cnt_pop + 1'b1;
        end
    end

////////////////////////////////////////////////////////////////////////////
// Tracked request
(* anyseq *) wire f_pick_req;
reg           f_trk;
reg [CW-1:0]  f_trk_seq;
reg [AW-1:0]  f_trk_laddr;
reg [63:0]    f_trk_raddr;
reg [LB-1:0]  f_trk_len;
reg [TW-1:0]  f_trk_tag;

wire f_trk_rel = f_trk && sgt(f_ar_bn, f_trk_seq) && sgt(f_rc_bn, f_trk_seq) &&
                 sgt(f_tx_pkt, f_trk_seq) && sgt(f_cnf, f_trk_seq);

always @(posedge clk)
    if (rst)
        f_trk <= 1'b0;
    else if (f_trk_rel)
        f_trk <= 1'b0;
    else if (!f_trk && tcq_hs && f_pick_req) begin
        f_trk       <= 1'b1;
        f_trk_seq   <= f_req;
        f_trk_laddr <= s_tcq_laddr;
        f_trk_raddr <= live_raddr;
        f_trk_len   <= s_tcq_length;
        f_trk_tag   <= s_tcq_tag;
    end

`define FV_LOOKUP(name, index) \
wire          name``_live, name``_known; \
wire [AW-1:0] name``_laddr; \
wire [63:0]   name``_raddr; \
wire [LB-1:0] name``_len; \
wire [TW-1:0] name``_tag; \
fv_memwr_req_lookup #(.CW(CW), .AW(AW), .LB(LB), .TW(TW)) name``_lookup ( \
    .idx(index), .h(f_req), .live_valid(s_tcq_valid), \
    .live_laddr(s_tcq_laddr), .live_raddr(live_raddr), .live_len(s_tcq_length), .live_tag(s_tcq_tag), \
    .trk(f_trk), .trk_seq(f_trk_seq), .trk_laddr(f_trk_laddr), .trk_raddr(f_trk_raddr), \
    .trk_len(f_trk_len), .trk_tag(f_trk_tag), \
    .is_live(name``_live), .known(name``_known), .laddr(name``_laddr), .raddr(name``_raddr), \
    .len(name``_len), .tag(name``_tag));

`FV_LOOKUP(lar, f_ar_bn)
`FV_LOOKUP(ltx, f_tx_pkt)
`FV_LOOKUP(lcn, f_cnf)
`FV_LOOKUP(lrs, head_bn)

// TLP layout of a request: header DWs before the payload, total DWs
function is64;
    input [63:0] raddr;
    is64 = !ULTRA_SCALE && EN64BIT && raddr[63:32] != 32'h0;
endfunction

function [3:0] hdr_dw;
    input r64;
    hdr_dw = ULTRA_SCALE ? W : (r64 ? 4 : 3);
endfunction

////////////////////////////////////////////////////////////////////////////
// Tracked RAM response (one DW lane f_dw of it)
(* anyconst *) reg [LW-1:0] f_dw;
(* anyseq *)   wire         f_pick_rsp;
reg           f_tr;
reg [CW-1:0]  f_tr_bn;
reg [BW-1:0]  f_tr_beat;
reg [31:0]    f_tr_data;
reg           f_tr_64;
reg           f_tr_checked;   // its payload DW has been seen on TX

wire [31:0]   rd_lane  = m_al_rdata[f_dw*32 +: 32];
wire          f_tr_rel = f_tr && (sgt(f_tx_pkt, f_tr_bn) ||
                                  tx_hs && m_axis_tx_tlast && f_tx_pkt == f_tr_bn);

always @(posedge clk)
    if (rst)
        f_tr <= 1'b0;
    else if (f_tr_rel)
        f_tr <= 1'b0;
    else if (!f_tr && r_hs && f_pick_rsp && lrs_known) begin
        f_tr         <= 1'b1;
        f_tr_bn      <= head_bn;
        f_tr_beat    <= head_beat;
        f_tr_data    <= rd_lane;
        f_tr_64      <= is64(lrs_raddr);
    end

// overall DW index of the tracked DW in its TLP -> TX beat / lane
wire [15:0] f_tr_o    = hdr_dw(f_tr_64) + f_tr_beat * W + f_dw;
wire [15:0] f_tr_k    = f_tr_o >> LW;
wire [LW-1:0] f_tr_l  = f_tr_o[LW-1:0];
wire [31:0] f_tx_lane = m_axis_tx_tdata[f_tr_l*32 +: 32];
wire [31:0] f_tr_exp  = ULTRA_SCALE ? f_tr_data : bswap(f_tr_data);
wire        f_tr_hit  = f_tr && tx_hs && f_tx_pkt == f_tr_bn && f_tx_beat == f_tr_k;

always @(posedge clk)
    if (rst || !f_tr || f_tr_rel)
        f_tr_checked <= 1'b0;
    else if (f_tr_hit)
        f_tr_checked <= 1'b1;

////////////////////////////////////////////////////////////////////////////
// Counter updates
always @(posedge clk)
    if (rst) begin
        f_req     <= 0;
        f_ar_bn   <= 0;
        f_ar_beat <= 0;
        f_rc_bn   <= 0;
        f_rc_beat <= 0;
        f_tx_pkt  <= 0;
        f_tx_beat <= 0;
        f_cnf     <= 0;
    end else begin
        if (tcq_hs)
            f_req <= f_req + 1'b1;
        if (ar_hs) begin
            f_ar_beat <= m_al_arid ? 0 : f_ar_beat + 1'b1;
            if (m_al_arid)
                f_ar_bn <= f_ar_bn + 1'b1;
        end
        if (r_hs) begin
            f_rc_bn   <= head_id ? head_bn + 1'b1 : head_bn;
            f_rc_beat <= head_id ? 0 : head_beat + 1'b1;
        end
        if (tx_hs) begin
            f_tx_beat <= m_axis_tx_tlast ? 0 : f_tx_beat + 1'b1;
            if (m_axis_tx_tlast)
                f_tx_pkt <= f_tx_pkt + 1'b1;
        end
        if (cnf_hs)
            f_cnf <= f_cnf + 1'b1;
    end

////////////////////////////////////////////////////////////////////////////
// Expected TLP of TLP index f_tx_pkt
wire        tx_64     = is64(ltx_raddr);
wire [3:0]  tx_hdr    = hdr_dw(tx_64);
wire [15:0] tx_pl_dw  = (ltx_len + 1) * W;                 // payload DWs
wire [15:0] tx_tot    = tx_hdr + tx_pl_dw;                  // TLP DWs
wire [15:0] tx_last_k = (tx_tot - 1) >> LW;                 // last beat
wire [15:0] tx_omax0  = f_tx_beat * W + (W - 1);
wire [15:0] tx_omax   = tx_omax0 < tx_tot ? tx_omax0 : tx_tot - 1;
wire [15:0] tx_pmax   = tx_omax - tx_hdr;                   // last payload DW in beat
wire [15:0] tx_bmax   = tx_pmax >> LW;                      // its RAM beat
wire        tx_has_pl = tx_omax >= tx_hdr;
wire        tx_bmax_consumed = sgt(f_rc_bn, f_tx_pkt) ||
                               f_rc_bn == f_tx_pkt && {{(16-BW){1'b0}}, f_rc_beat} > tx_bmax;

wire [63:0] tx_raddr  = ltx_raddr;
wire [10:0] tx_dwcnt  = tx_pl_dw[10:0];

// 7-Series header DW0 / DW1 (each DW: byte 0 in bits 31:24)
wire [31:0] s7_dw0 = { 1'b0, tx_64 ? 2'b11 : 2'b10, 5'b00000,   // Fmt, Type=MemWr
                       1'b0, 3'b000, 1'b0, 1'b0, 1'b0, 1'b0,    // TC, Attr2, LN, TH
                       1'b0, 1'b0, cfg_pcie_attr, 2'b00,        // TD, EP, Attr, AT
                       tx_dwcnt[9:0] };
wire [31:0] s7_dw1 = { cfg_pcie_reqid, 8'h00, 4'hf, 4'hf };    // ReqID, Tag, BEs

// US+ RQ descriptor (address-aligned mode)
wire [127:0] us_desc = { 1'b0,                    // force ECRC
                         1'b0, cfg_pcie_attr,     // attr
                         3'b000,                  // TC
                         1'b0,                    // requester ID enable
                         16'h0000,                // completer ID
                         8'h00,                   // tag
                         cfg_pcie_reqid,          // requester ID
                         1'b0,                    // poisoned
                         4'b0001,                 // MemWr
                         tx_dwcnt,                // DW count
                         tx_raddr };              // address, AT=00
wire [UW-1:0] us_tuser = { {(UW-8){1'b0}}, 8'hff }; // BEs, addr_offset 0

////////////////////////////////////////////////////////////////////////////
// Properties
always @(*) if (!rst) begin
    // H: bounded outstanding (also guards sequence counter wrap)
    assert(!sgt(f_tx_pkt, f_req) && !sgt(f_req, f_tx_pkt + 3'd3));
    assert(!sgt(f_cnf,    f_req) && !sgt(f_req, f_cnf    + 3'd3));
    assert(!sgt(f_ar_bn,  f_req + 1'b1) && !sgt(f_req, f_ar_bn + 3'd3));
    assert(!sgt(f_rc_bn,  f_ar_bn + 1'b1) && !sgt(f_req, f_rc_bn + 3'd3));
    assert(!sgt(f_tx_pkt, f_rc_bn));
    if (f_trk)
        assert(sgt(f_req, f_trk_seq) && !sgt(f_req, f_trk_seq + 3'd4));

    // B: RAM reads
    if (ar_hs) begin
        assert(!sgt(f_ar_bn, f_req));                // not ahead of s_tcq
        if (f_ar_bn == f_req)
            assert(s_tcq_valid);                     // request is presented
        if (lar_known) begin
            assert(m_al_araddr == lar_laddr + f_ar_beat);
            assert(m_al_arid   == (f_ar_beat == lar_len));
        end
    end

    // C, D, E: TLP
    if (tx_hs) begin
        assert(!sgt(f_tx_pkt, f_req));
        if (f_tx_pkt == f_req)
            assert(s_tcq_valid);
        if (ltx_known) begin
            assert(m_axis_tx_tlast == (f_tx_beat == tx_last_k));
            if (ULTRA_SCALE)
                assert(&m_axis_tx_tkeep);
            else
                assert(m_axis_tx_tkeep == ((f_tx_beat == tx_last_k && tx_tot[0]) ? 2'b01 : 2'b11));

            if (f_tx_beat == 0) begin
                if (ULTRA_SCALE) begin
                    assert(m_axis_tx_tdata[127:0] == us_desc);
                    assert((m_axis_tx_tdata >> 128) == 0);  // 256-bit: upper half unused, kept 0
                    assert(m_axis_tx_tuser == us_tuser);
                end else begin
                    assert(m_axis_tx_tdata[31:0]  == s7_dw0);
                    assert(m_axis_tx_tdata[63:32] == s7_dw1);
                end
            end
            if (!ULTRA_SCALE && f_tx_beat == 1) begin
                if (tx_64) begin
                    assert(m_axis_tx_tdata[31:0]  == tx_raddr[63:32]);
                    assert(m_axis_tx_tdata[63:32] == tx_raddr[31:0]);
                end else begin
                    assert(m_axis_tx_tdata[31:0]  == tx_raddr[31:0]);
                end
            end
            // E: payload in this beat only after its RAM response was consumed
            if (tx_has_pl)
                assert(tx_bmax_consumed);
        end
        // E: payload data
        if (f_tr_hit)
            assert(f_tx_lane == f_tr_exp);
    end
    // E: tracked DW is not skipped: its TLP beat is not passed unchecked and
    // its TLP is not over before it was consumed
    if (f_tr && f_tx_pkt == f_tr_bn && !f_tr_checked)
        assert(f_tx_beat <= f_tr_k);
    if (f_tr && sgt(f_tx_pkt, f_tr_bn))
        assert(f_tr_checked);

    // F: confirmation
    if (s_tcq_cvalid) begin
        // only for accepted requests (or the one accepted in this cycle)
        assert(sgt(f_req, f_cnf) || f_cnf == f_req && tcq_hs);
        if (EARLY_CNF)
            assert(sgt(f_ar_bn, f_cnf));             // all RAM reads issued
        else
            assert(sgt(f_rc_bn, f_cnf));             // all RAM data consumed
        if (lcn_known)
            assert(s_tcq_ctag == lcn_tag);
    end
    assert(!sgt(f_tx_pkt, f_cnf + 1'b1));            // no dropped confirmation
end

// A: AXI-S rules
always @(posedge clk)
    if (f_past_valid && $past(rst) && !rst) begin
        assert(!m_axis_tx_tvalid);
        assert(!m_al_arvalid);
        assert(!s_tcq_cvalid);
    end

always @(posedge clk)
    if (f_chk && !rst) begin
        if ($past(m_axis_tx_tvalid && !m_axis_tx_tready)) begin
            assert(m_axis_tx_tvalid);
            assert(m_axis_tx_tdata == $past(m_axis_tx_tdata));
            assert(m_axis_tx_tkeep == $past(m_axis_tx_tkeep));
            assert(m_axis_tx_tlast == $past(m_axis_tx_tlast));
            if (ULTRA_SCALE)    // tuser is not driven in 7-Series mode
                assert(m_axis_tx_tuser == $past(m_axis_tx_tuser));
        end
        if ($past(m_al_arvalid && !m_al_arready)) begin
            assert(m_al_arvalid);
            assert(m_al_araddr == $past(m_al_araddr));
            assert(m_al_arid   == $past(m_al_arid));
        end
        if ($past(s_tcq_cvalid && !s_tcq_cready)) begin
            assert(s_tcq_cvalid);
            assert(s_tcq_ctag == $past(s_tcq_ctag));
        end
    end

// G: gating, a new read burst is only started with the gate open
wire f_gate = ULTRA_SCALE ? !pcieus_tx_busy : (pcie7s_tx_buf_av > S7_TX_BUF_AV);
always @(posedge clk)
    if (f_chk && !rst && m_al_arvalid && f_ar_beat == 0 &&
        (!$past(m_al_arvalid) || $past(ar_hs)))
        assert($past(f_gate));

////////////////////////////////////////////////////////////////////////////
// Covers
reg [2:0] f_tlp_done;
reg       f_tlp_max, f_tlp_min, f_tlp_64, f_tlp_32, f_data_seen;
always @(posedge clk)
    if (rst) begin
        f_tlp_done  <= 0;
        f_tlp_max   <= 0;
        f_tlp_min   <= 0;
        f_tlp_64    <= 0;
        f_tlp_32    <= 0;
        f_data_seen <= 0;
    end else begin
        if (tx_hs && m_axis_tx_tlast && f_tlp_done != 3'h7)
            f_tlp_done <= f_tlp_done + 1'b1;
        if (tx_hs && m_axis_tx_tlast && ltx_known) begin
            if (&ltx_len)     f_tlp_max <= 1'b1;
            if (ltx_len == 0) f_tlp_min <= 1'b1;
            if (tx_64)        f_tlp_64  <= 1'b1;
            else              f_tlp_32  <= 1'b1;
        end
        if (f_tr_hit)
            f_data_seen <= 1'b1;
    end

always @(posedge clk) if (!rst) begin
    cover(f_tlp_max && f_data_seen);
    cover(f_tlp_min);
    cover(f_tlp_done == 3 && f_cnf == 3);
    cover(f_data_seen && cnf_hs && f_tlp_done >= 2);
    if (!ULTRA_SCALE && EN64BIT)
        cover(f_tlp_64 && f_tlp_32);
end
`endif

endmodule
