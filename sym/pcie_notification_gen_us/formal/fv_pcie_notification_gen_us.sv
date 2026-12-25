// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for pcie_notification_gen_us (SymbiYosys).
//
// Modes (task parameters):
//   s7_64    ULTRA_SCALE=0 DATA_BITS=3: 7-Series 64-bit TX AXI-S, 3DW MemWr,
//            DWs byte-swapped. A record is 1 beat (2 DW) when the header
//            eventsz is 0, else 2 beats (4 DW).
//   usp_128  ULTRA_SCALE=1 DATA_BITS=4: US+ 128-bit RQ, address-aligned.
//            Descriptor beat, then one 4-DW payload beat.
//   usp_256lo ULTRA_SCALE=1 DATA_BITS=4 DUT_256_LOW=1: DUT at DATA_BITS=5,
//            RQ256_ALIGN=0. The low half of the 256-bit port is checked as
//            usp_128; the upper half and tkeep[7:4] must be 0.
//   usp_256  ULTRA_SCALE=1 DATA_BITS=5 (DUT RQ256_ALIGN=1): US+ 256-bit RQ, address-aligned.
//            Descriptor beat, then one payload beat with the 4 record DWs at
//            lanes 4*addr[4] .. 4*addr[4]+3 (tuser addr_offset = 4*addr[4]).
//   All modes: BUCKET_BITS=2 (4 rings), INT_NUM_BITS=3.
//   LONG_EVENTS (DUT parameter, same name, DUT default 0): 1 events of any
//            length, 0 (tasks *_short) every event fits its record, N <= CAP.
//
// Host interface model (what the properties mean):
//   s_cfg_data   [BB-1:0] bucket, [31:12] 4 KiB ring page. Resets the ring
//                write pointer of the bucket to 0.
//   s_ack_data   [16+BB-1:16] bucket, [9:1] ack pointer AP (9 bits, mod 512):
//                the host has consumed every record with index < AP.
//   s_evd        event: header word, then data words, s_evd_last on the last.
//                header: [31:16] seqno, [15:12] eventsz, [6 +: BB] bucket,
//                [6+BB +: IB] interrupt number (all ones = no interrupt).
//   Record k (k = 0, 1, ... since the bucket was configured) goes to slot
//   k mod 256, at page + 16 * (k mod 256). Its DW0 is the header with bit 31
//   replaced by the phase bit k[8]. The record holds the first min(N, CAP)
//   words of an N-word event, the rest of its CAP DWs are 0, words after CAP
//   are dropped. CAP = 4, or 2 for 7-Series with eventsz == 0.
//
// Environment:
//   * rst in the first cycle only.
//   * s_evd, s_cfg sources are AXI-S: valid + payload held until ready.
//     Event length N >= 1 and eventsz are arbitrary and independent
//     (LONG_EVENTS = 0: N <= CAP of the header's eventsz).
//   * Events only target buckets that were configured and acked since.
//   * A bucket is not reconfigured while one of its records is in flight.
//   * Host acks: the first ack after configuration may claim up to 256
//     unread records (so a full ring is reachable at once); later acks only
//     advance AP, never past records the host has received (TLP completed).
//   * m_axis_tx_tready, m_int_ready, pcie7s_tx_buf_av, pcieus_tx_busy free.
//
// Bookkeeping: events are numbered by header handshake. TLPs and interrupts
// are numbered in order of appearance. A small queue keeps the bucket, ring
// index, capacity and interrupt number of in-flight events. One event
// (picked non-deterministically) is tracked word by word.
//
// Properties:
//   A  AXI-S rules on m_axis_tx and m_int: valid and payload stable until
//      ready; valid low after reset.
//   B  Flow control: record k of bucket b is only accepted when slot k mod 256
//      is free (k - AP_b < 256), i.e. an unread record is never overwritten.
//   C  TLP n header: MemWr to page_b + 16 * (k mod 256), DW count = CAP,
//      requester ID / attr, BE 0xF; 7-Series 3DW header, US+ descriptor,
//      256: tuser addr_offset = 4*addr[4], upper half of the beat 0.
//      Multi-bucket: the page is the one of the event's bucket.
//   D  TLP n framing: tlast exactly on the last beat, tkeep correct.
//   E  Record data (tracked event): DW0 = {k[8], header[30:0]}, DW j < N is
//      word j, DW j >= N is 0; a DW is never sent before its word arrived.
//   F  Interrupts: one per event with intno != all ones, in order, with the
//      event's intno, only after the event's TLP header beat was sent and
//      its whole record was taken by memwr (memwr EARLY_CNF=0: on US+ the
//      last beat is then in the TX register, on 7-Series 3DW the 1-DW tail
//      beat follows one beat later); none for other events.
//   G  No deadlock: with tready, int_ready, TX buffer gate open and room in
//      the bucket of a waiting header, the DUT makes progress (accepts an
//      event word, sends a TLP beat or an interrupt) within WD_LIMIT cycles
//      whenever it has work (an event word waiting, a complete record or
//      TLP not sent, a due interrupt). Covers events of any length.
//   H  Bounded in-flight events (guards counter wrap and queue depth), TLP
//      beat counter within the TLP, legal record capacities in flight.
//
// Proof strategy (CHECK parameter, .sby tasks prove_<mode>_<group>): each
// group is proved on its own, which is far faster than all at once.
//   a, f, h, live   rIC3, no helpers, no assumptions on other groups.
//   cd  rIC3, assumes H.
//   b   k-induction, assumes H (proved by prove_*_h on its own), with helper
//       invariants on DUT internals (FV_PROBES: ring RAMs, sop, slot state).
//   e   rIC3, assumes H and B (B only assumes H: no circularity), with
//       helpers saying where the tracked record's DWs are each cycle (rb,
//       TX register, 7-Series DW wrap register).
// Helpers are asserts like any other (in groups b / e), so they cannot hide a
// bug. The covers are reached with the b configuration too (non-vacuous).
`default_nettype none

module fv_pcie_notification_gen_us #(
    parameter integer ULTRA_SCALE  = 1,
    parameter integer DATA_BITS    = 4,
    parameter integer BUCKET_BITS  = 2,
    parameter integer INT_NUM_BITS = 3,
    parameter integer WD_LIMIT     = 12,
    parameter integer LONG_EVENTS  = 1,     // 0: events never exceed CAP
    parameter integer DUT_256_LOW  = 0,     // 1: DUT 256-bit RQ256_ALIGN=0 (DATA_BITS=4 here)
    parameter integer CHECK        = 127    // property groups, see below
) (
    input  wire                 clk,
    input  wire                 rst,

    input  wire [5:0]           pcie7s_tx_buf_av,
    input  wire                 pcieus_tx_busy,
    input  wire                 m_axis_tx_tready,
    input  wire                 m_int_ready,

    input  wire [31:0]          s_cfg_data,
    input  wire                 s_cfg_valid,
    input  wire [31:0]          s_ack_data,
    input  wire                 s_ack_valid,
    input  wire [31:0]          s_evd_data,
    input  wire                 s_evd_valid,
    input  wire                 s_evd_last
);

localparam integer DWID = 8 << DATA_BITS;
localparam integer LW   = DATA_BITS - 2;         // log2(DW per beat)
localparam integer W    = 1 << LW;               // DW per beat
localparam integer UW   = ULTRA_SCALE ? 62 : 1;
localparam integer BB   = BUCKET_BITS;
localparam integer NB   = 1 << BB;
localparam integer IB   = INT_NUM_BITS;
localparam integer CW   = 4;                     // sequence counters
localparam integer PW   = 9;                     // ring pointer, 256 slots + phase
localparam integer QD   = 4;                     // in-flight queue depth
localparam integer S7_TX_BUF_AV = 1;             // as instantiated by the DUT
// CHECK bits: 1 A, 2 B, 4 C+D, 8 E, 16 F, 32 G, 64 H (unselected asserts are
// dropped; splitting them makes the unbounded proofs much faster)
localparam CK_A  = (CHECK &  1) != 0;
localparam CK_B  = (CHECK &  2) != 0;
localparam CK_H  = (CHECK & 64) != 0;
// 128: assume H instead (sound when H is proven on its own, prove_*_h:
// that proof does not rely on any other group)
localparam AS_H  = (CHECK & 128) != 0;
// 256: assume B and its helpers instead (sound when prove_*_b passes: that
// proof only assumes H)
localparam AS_B  = (CHECK & 256) != 0;
localparam EN_B  = CK_B || AS_B;
`define FV_BCHK(c) begin if (CK_B) assert(c); else assume(c); end
localparam CK_CD = (CHECK &  4) != 0;
localparam CK_E  = (CHECK &  8) != 0;
localparam CK_F  = (CHECK & 16) != 0;
localparam CK_G  = (CHECK & 32) != 0;

////////////////////////////////////////////////////////////////////////////
// DUT
// DUT_256_LOW: DUT port is 256 bits, the TLP is in the low half
localparam integer DUT_DB = DUT_256_LOW ? 5 : DATA_BITS;
localparam integer DDW    = 8 << DUT_DB;
localparam integer DKW    = DDW / 32;
wire [DDW-1:0]    dut_tdata;
wire [DKW-1:0]    dut_tkeep;
wire [DWID-1:0]   m_axis_tx_tdata = dut_tdata[DWID-1:0];
wire [W-1:0]      m_axis_tx_tkeep = dut_tkeep[W-1:0];
wire              dut_hi_zero;
generate
if (DUT_256_LOW) begin: g_hi
    assign dut_hi_zero = dut_tdata[DDW-1:DWID] == 0 && dut_tkeep[DKW-1:W] == 0;
end else begin: g_nohi
    assign dut_hi_zero = 1'b1;
end
endgenerate
wire              m_axis_tx_tlast;
wire              m_axis_tx_tvalid;
wire [UW-1:0]     m_axis_tx_tuser;
wire [IB-1:0]     m_int_data;
wire              m_int_valid;
wire              s_cfg_ready;
wire              s_ack_ready;
wire              s_evd_ready;

(* anyconst *) reg [15:0] cfg_pcie_reqid;
(* anyconst *) reg [1:0]  cfg_pcie_attr;

pcie_notification_gen_us #(
    .EVENT_WIDTH(32),
    .INT_NUM_BITS(IB),
    .BUCKET_BITS(BB),
    .DATA_BITS(DUT_DB),
    .ULTRA_SCALE(ULTRA_SCALE),
    .EN64BIT(0),
    .LONG_EVENTS(LONG_EVENTS),
    .RQ256_ALIGN(DATA_BITS == 5)
) dut (
    .clk(clk), .rst(rst),
    .cfg_pcie_attr(cfg_pcie_attr), .cfg_pcie_reqid(cfg_pcie_reqid),
    .pcie7s_tx_buf_av(pcie7s_tx_buf_av), .pcieus_tx_busy(pcieus_tx_busy),
    .m_axis_tx_tready(m_axis_tx_tready), .m_axis_tx_tdata(dut_tdata),
    .m_axis_tx_tkeep(dut_tkeep), .m_axis_tx_tlast(m_axis_tx_tlast),
    .m_axis_tx_tvalid(m_axis_tx_tvalid), .m_axis_tx_tuser(m_axis_tx_tuser),
    .m_int_data(m_int_data), .m_int_valid(m_int_valid), .m_int_ready(m_int_ready),
    .s_cfg_data(s_cfg_data), .s_cfg_valid(s_cfg_valid), .s_cfg_ready(s_cfg_ready),
    .s_ack_data(s_ack_data), .s_ack_valid(s_ack_valid), .s_ack_ready(s_ack_ready),
    .s_evd_data(s_evd_data), .s_evd_valid(s_evd_valid), .s_evd_last(s_evd_last),
    .s_evd_ready(s_evd_ready)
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

function [3:0] cap_of;  // record capacity in DWs for header eventsz
    input [3:0] sz;
    cap_of = (DATA_BITS == 3 && sz == 4'd0) ? 4'd2 : 4'd4;
endfunction

reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) assume(rst == f_init);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;
reg f_chk = 1'b0;                           // a clocked check may look back
always @(posedge clk) f_chk <= !rst;

wire evd_hs = s_evd_valid && s_evd_ready;
wire cfg_hs = s_cfg_valid && s_cfg_ready;
wire ack_hs = s_ack_valid && s_ack_ready;
wire tx_hs  = m_axis_tx_tvalid && m_axis_tx_tready;
wire int_hs = m_int_valid && m_int_ready;
wire tlp_done = tx_hs && m_axis_tx_tlast;

////////////////////////////////////////////////////////////////////////////
// Sources (AXI-S)
always @(*) if (rst) begin
    assume(!s_evd_valid);
    assume(!s_cfg_valid);
    assume(!s_ack_valid);
end

always @(posedge clk)
    if (f_chk) begin
        if ($past(s_evd_valid && !s_evd_ready)) begin
            assume(s_evd_valid);
            assume(s_evd_data == $past(s_evd_data));
            assume(s_evd_last == $past(s_evd_last));
        end
        if ($past(s_cfg_valid && !s_cfg_ready)) begin
            assume(s_cfg_valid);
            assume(s_cfg_data == $past(s_cfg_data));
        end
        if ($past(s_ack_valid && !s_ack_ready)) begin
            assume(s_ack_valid);
            assume(s_ack_data == $past(s_ack_data));
        end
    end

// Event framing: next word is a header
reg f_sop;
always @(posedge clk)
    if (rst)
        f_sop <= 1'b1;
    else if (evd_hs)
        f_sop <= s_evd_last;

wire          hdr_hs   = evd_hs && f_sop;
wire [BB-1:0] h_b      = s_evd_data[6 +: BB];
wire [IB-1:0] h_int    = s_evd_data[6 + BB +: IB];
wire          h_hasint = h_int != {IB{1'b1}};
wire [3:0]    h_cap    = cap_of(s_evd_data[15:12]);

wire [BB-1:0] cfg_b    = s_cfg_data[BB-1:0];
wire [BB-1:0] ack_b    = s_ack_data[16 +: BB];
wire [PW-1:0] ack_p    = s_ack_data[9:1];

////////////////////////////////////////////////////////////////////////////
// Host / ring model, per bucket
reg [NB-1:0]    m_cfg;          // configured since reset
reg [NB-1:0]    m_ackk;         // acked since configured (AP known)
reg [NB*20-1:0] m_page;
reg [NB*PW-1:0] m_iss;          // records accepted (header handshake)
reg [NB*PW-1:0] m_done;         // records written (TLP completed)
reg [NB*PW-1:0] m_ap;           // host ack pointer

wire [PW-1:0] h_iss   = m_iss[h_b*PW +: PW];
wire [PW-1:0] h_ap    = m_ap[h_b*PW +: PW];
wire [PW-1:0] h_used  = h_iss - h_ap;            // unread records in ring
wire          h_full  = h_used[PW-1];            // 256 unread

// Sequence counters
reg [CW-1:0]  f_ev;             // headers accepted
reg [CW-1:0]  f_end;            // events ended (last word accepted)
reg [CW-1:0]  f_tx;             // TLPs completed
reg [2:0]     f_tx_beat;        // beat inside current TLP
reg [CW-1:0]  f_int_exp;        // interrupts owed (counted at header)
reg [CW-1:0]  f_int_due;        // interrupts owed for ended events
reg [CW-1:0]  f_int;            // interrupts delivered

// Current (last accepted) event
reg           cur_act;          // header accepted, last word not yet
reg           cur_hasint;
reg [3:0]     cur_cap;
reg [2:0]     cur_n;            // words accepted (saturating)

// LONG_EVENTS = 0: an event never exceeds its record, N <= CAP. Word index
// cur_n is presented only while < CAP, and the word at CAP - 1 is the last.
always @(*)
    if (!LONG_EVENTS && !rst && s_evd_valid && !f_sop) begin
        assume(cur_n < cur_cap);
        assume(cur_n + 1 < cur_cap || s_evd_last);
    end

// In-flight queue, indexed by event number
reg [QD*BB-1:0] q_b;
reg [QD*PW-1:0] q_k;
reg [QD*4-1:0]  q_cap;
wire [1:0]      q_wi = f_ev[1:0];

// Environment constraints on the host
wire [PW-1:0] a_done = m_done[ack_b*PW +: PW];
wire [PW-1:0] a_old  = m_ap[ack_b*PW +: PW];
wire [PW-1:0] a_used = a_done - ack_p;           // unread after a first ack
wire [PW-1:0] a_adv  = ack_p - a_old;
wire [PW-1:0] a_avl  = a_done - a_old;
wire [PW-1:0] c_inf  = m_iss[cfg_b*PW +: PW] - m_done[cfg_b*PW +: PW];

always @(*) begin
    if (s_evd_valid && f_sop)
        assume(m_cfg[h_b] && m_ackk[h_b]);
    if (s_cfg_valid && m_cfg[cfg_b])
        assume(c_inf == 0);                      // nothing in flight
    if (s_cfg_valid && s_ack_valid)
        assume(cfg_b != ack_b);
    if (s_ack_valid && m_cfg[ack_b]) begin
        if (!m_ackk[ack_b])
            assume(a_used <= 9'd256);
        else
            assume(a_adv <= a_avl);
    end
end

////////////////////////////////////////////////////////////////////////////
// TLP lookup: event f_tx is either in the queue or presented on s_evd
wire          tx_live = f_tx == f_ev;
wire [1:0]    tq      = f_tx[1:0];
wire [BB-1:0] tx_b    = tx_live ? h_b   : q_b[tq*BB +: BB];
wire [PW-1:0] tx_k    = tx_live ? h_iss : q_k[tq*PW +: PW];
wire [3:0]    tx_cap  = tx_live ? h_cap : q_cap[tq*4 +: 4];
wire          tx_known = !tx_live || s_evd_valid && f_sop;
wire [31:0]   tx_addr = { m_page[tx_b*20 +: 20], tx_k[7:0], 4'b0000 };
wire          tx_sw   = DATA_BITS == 5 && tx_k[0];          // 256: addr[4]
wire [5:0]    tx_off  = (ULTRA_SCALE ? W : 3) + (tx_sw ? 4 : 0); // DW offset of payload DW0
wire [5:0]    tx_olst = tx_off + tx_cap - 1'b1;
wire [5:0]    tx_klst = tx_olst >> LW;                       // last beat
wire          tx_odd  = !ULTRA_SCALE && !tx_olst[0];         // 7S: last beat has 1 DW

////////////////////////////////////////////////////////////////////////////
// Tracked event
(* anyseq *) wire f_pick;
reg           f_t;
reg [CW-1:0]  f_t_idx;
reg [PW-1:0]  f_t_k;
reg [3:0]     f_t_cap;
reg [IB-1:0]  f_t_int;
reg           f_t_hasint;
reg [CW-1:0]  f_t_iord;
reg [127:0]   f_t_w;
reg [2:0]     f_t_n;
reg           f_t_end;

wire f_t_rel = f_t && f_t_end && sgt(f_tx, f_t_idx) &&
               (!f_t_hasint || sgt(f_int, f_t_iord));

always @(posedge clk)
    if (rst) begin
        f_t <= 1'b0;
    end else if (f_t_rel) begin
        f_t <= 1'b0;
    end else if (!f_t && hdr_hs && f_pick) begin
        f_t        <= 1'b1;
        f_t_idx    <= f_ev;
        f_t_k      <= h_iss;
        f_t_cap    <= h_cap;
        f_t_int    <= h_int;
        f_t_hasint <= h_hasint;
        f_t_iord   <= f_int_exp;
        f_t_w      <= { 96'h0, s_evd_data };
        f_t_n      <= 3'd1;
        f_t_end    <= s_evd_last;
    end else if (f_t && !f_t_end && evd_hs) begin
        if (f_t_n < 4)
            f_t_w[f_t_n*32 +: 32] <= s_evd_data;
        if (f_t_n != 3'd7)
            f_t_n <= f_t_n + 1'b1;
        f_t_end <= s_evd_last;
    end

function [31:0] t_exp;  // expected record DW j of the tracked event
    input [2:0] j;
    t_exp = (j >= f_t_n) ? 32'h0 :
            (j == 0)     ? { f_t_k[8], f_t_w[30:0] } : f_t_w[j*32 +: 32];
endfunction

////////////////////////////////////////////////////////////////////////////
// Counter / model updates
always @(posedge clk)
    if (rst) begin
        m_cfg     <= 0;
        m_ackk    <= 0;
        f_ev      <= 0;
        f_end     <= 0;
        f_tx      <= 0;
        f_tx_beat <= 0;
        f_int_exp <= 0;
        f_int_due <= 0;
        f_int     <= 0;
        cur_act   <= 1'b0;
    end else begin
        if (cfg_hs) begin
            m_cfg[cfg_b]               <= 1'b1;
            m_ackk[cfg_b]              <= 1'b0;
            m_page[cfg_b*20 +: 20]     <= s_cfg_data[31:12];
            m_iss[cfg_b*PW +: PW]      <= 0;
            m_done[cfg_b*PW +: PW]     <= 0;
        end
        if (ack_hs) begin
            m_ap[ack_b*PW +: PW]       <= ack_p;
            if (m_cfg[ack_b])
                m_ackk[ack_b]          <= 1'b1;
        end
        if (hdr_hs) begin
            m_iss[h_b*PW +: PW]        <= h_iss + 1'b1;
            q_b[q_wi*BB +: BB]         <= h_b;
            q_k[q_wi*PW +: PW]         <= h_iss;
            q_cap[q_wi*4 +: 4]         <= h_cap;
            f_ev                       <= f_ev + 1'b1;
            if (h_hasint)
                f_int_exp              <= f_int_exp + 1'b1;
            cur_hasint                 <= h_hasint;
            cur_cap                    <= h_cap;
            cur_n                      <= 3'd1;
            cur_act                    <= !s_evd_last;
        end else if (evd_hs) begin
            if (cur_n != 3'd7)
                cur_n                  <= cur_n + 1'b1;
            if (s_evd_last)
                cur_act                <= 1'b0;
        end
        if (evd_hs && s_evd_last) begin
            f_end <= f_end + 1'b1;
            if (hdr_hs ? h_hasint : cur_hasint)
                f_int_due <= f_int_due + 1'b1;
        end
        if (tlp_done)
            m_done[tx_b*PW +: PW]      <= m_done[tx_b*PW +: PW] + 1'b1;
        if (tx_hs) begin
            f_tx_beat <= m_axis_tx_tlast ? 3'd0 : f_tx_beat + 1'b1;
            if (m_axis_tx_tlast)
                f_tx <= f_tx + 1'b1;
        end
        if (int_hs)
            f_int <= f_int + 1'b1;
    end

////////////////////////////////////////////////////////////////////////////
// Expected TLP header
wire [10:0] tx_dwcnt = { 7'h0, tx_cap };

// 7-Series 3DW MemWr header DW0 / DW1
wire [31:0] s7_dw0 = { 1'b0, 2'b10, 5'b00000,                   // Fmt, Type=MemWr
                       1'b0, 3'b000, 1'b0, 1'b0, 1'b0, 1'b0,    // TC, Attr2, LN, TH
                       1'b0, 1'b0, cfg_pcie_attr, 2'b00,        // TD, EP, Attr, AT
                       tx_dwcnt[9:0] };
wire [31:0] s7_dw1 = { cfg_pcie_reqid, 8'h00, 4'hf, 4'hf };    // ReqID, Tag, BEs

// US+ RQ descriptor (address-aligned mode)
wire [127:0] us_desc = { 1'b0, 1'b0, cfg_pcie_attr, 3'b000, 1'b0,
                         16'h0000, 8'h00, cfg_pcie_reqid, 1'b0, 4'b0001,
                         tx_dwcnt, 32'h0, tx_addr };
wire [UW-1:0] us_tuser = { {(UW-11){1'b0}}, tx_sw, 2'b00, 8'hff }; // addr_offset, BEs

////////////////////////////////////////////////////////////////////////////
// Properties
wire f_gate = ULTRA_SCALE ? !pcieus_tx_busy : (pcie7s_tx_buf_av > S7_TX_BUF_AV);

always @(*) if (!rst) begin
    // H: bounded in flight
    if (CK_H) begin
        assert(!sgt(f_tx, f_ev) && !sgt(f_ev, f_tx + 2'd3));
        assert(!sgt(f_end, f_ev) && !sgt(f_ev, f_end + 1'b1));
        assert(!sgt(f_int, f_int_exp) && !sgt(f_int_exp, f_int + 2'd3));
        assert(cur_act == (f_ev != f_end));
        if (f_t)
            assert(!sgt(f_t_idx, f_ev - 1'b1) && !sgt(f_ev, f_t_idx + 3'd4));
        if (f_tx_beat != 0)                          // inside TLP f_tx
            assert(tx_known && f_tx_beat <= tx_klst);
        // record capacities in flight are legal (2 only on 7-Series)
        if (f_t)
            assert(f_t_cap == 4 || DATA_BITS == 3 && f_t_cap == 2);
        if (cur_act)
            assert(cur_cap == 4 || DATA_BITS == 3 && cur_cap == 2);
        if (sgt(f_ev, f_tx))
            assert(q_cap[f_tx[1:0]*4 +: 4] == 4 || DATA_BITS == 3 && q_cap[f_tx[1:0]*4 +: 4] == 2);

    end
    if (AS_H) begin
        assume(!sgt(f_tx, f_ev) && !sgt(f_ev, f_tx + 2'd3));
        assume(!sgt(f_end, f_ev) && !sgt(f_ev, f_end + 1'b1));
        assume(!sgt(f_int, f_int_exp) && !sgt(f_int_exp, f_int + 2'd3));
        assume(cur_act == (f_ev != f_end));
        if (f_t)
            assume(!sgt(f_t_idx, f_ev - 1'b1) && !sgt(f_ev, f_t_idx + 3'd4));
        if (f_tx_beat != 0)                          // inside TLP f_tx
            assume(tx_known && f_tx_beat <= tx_klst);
        // record capacities in flight are legal (2 only on 7-Series)
        if (f_t)
            assume(f_t_cap == 4 || DATA_BITS == 3 && f_t_cap == 2);
        if (cur_act)
            assume(cur_cap == 4 || DATA_BITS == 3 && cur_cap == 2);
        if (sgt(f_ev, f_tx))
            assume(q_cap[f_tx[1:0]*4 +: 4] == 4 || DATA_BITS == 3 && q_cap[f_tx[1:0]*4 +: 4] == 2);

    end
    if (EN_B) begin
        // B: flow control, never take a record for a full ring
        if (hdr_hs)
            `FV_BCHK(!h_full)
    end

    // C, D: every TLP
    if (CK_CD && m_axis_tx_tvalid && DUT_256_LOW)
        assert(dut_hi_zero);                      // 256 port, RQ256_ALIGN=0
    if (CK_CD && tx_hs) begin
        assert(tx_known);                         // TLP of a presented event
        if (f_tx_beat != 0)
            assert(sgt(f_ev, f_tx));              // payload after the header word
        if (tx_known) begin
            assert(m_axis_tx_tlast == (f_tx_beat == tx_klst));
            if (!ULTRA_SCALE)
                assert(m_axis_tx_tkeep == ((m_axis_tx_tlast && tx_odd) ? 2'b01 : 2'b11));
            else if (DATA_BITS == 5 && f_tx_beat != 0)
                assert(m_axis_tx_tkeep == (tx_sw ? 8'hff : 8'h0f));
            else
                assert(&m_axis_tx_tkeep);

            if (f_tx_beat == 0) begin
                if (ULTRA_SCALE) begin
                    assert(m_axis_tx_tdata[127:0] == us_desc);
                    assert((m_axis_tx_tdata >> 128) == 0);
                    assert(m_axis_tx_tuser == us_tuser);
                end else begin
                    assert(m_axis_tx_tdata[31:0]  == s7_dw0);
                    assert(m_axis_tx_tdata[63:32] == s7_dw1);
                end
            end
            if (!ULTRA_SCALE && f_tx_beat == 1)
                assert(m_axis_tx_tdata[31:0] == tx_addr);
        end
    end

    // F: interrupts
    if (CK_F && m_int_valid) begin
        assert(sgt(f_int_exp, f_int));          // owed to some event
        if (f_t && f_t_hasint && f_int == f_t_iord) begin
            assert(m_int_data == f_t_int);
            // TLP header out, record complete (all its data in memwr)
            assert(sgt(f_tx, f_t_idx) || f_tx == f_t_idx && f_tx_beat != 0);
            assert(f_t_end || f_t_n >= f_t_cap);
        end
    end
end

// E: record data of the tracked event, every payload lane
genvar l;
generate for (l = 0; l < W; l = l + 1) begin: lane
    wire [5:0]  o   = f_tx_beat * W + l;
    wire [2:0]  j   = o[2:0] - tx_off[2:0];    // payload DW index
    wire        pl  = o >= tx_off && o <= tx_olst;
    wire [31:0] d   = m_axis_tx_tdata[l*32 +: 32];
    wire [31:0] e   = t_exp(j);
    always @(*)
        if (CK_E && !rst && tx_hs && f_t && f_tx == f_t_idx && pl) begin
            assert(j < f_t_n || f_t_end);           // not sent before it arrived
            assert(d == (ULTRA_SCALE ? e : bswap(e)));
        end
`ifdef FV_PROBES
    // helper: the TX register holds it while valid, not only at handshake
    always @(*)
        if (CK_E && !rst && m_axis_tx_tvalid && f_t && f_tx == f_t_idx && pl) begin
            assert(j < f_t_n || f_t_end);
            assert(d == (ULTRA_SCALE ? e : bswap(e)));
        end
`endif
end endgenerate

// A: AXI-S rules
always @(posedge clk)
    if (CK_A && f_past_valid && $past(rst) && !rst) begin
        assert(!m_axis_tx_tvalid);
        assert(!m_int_valid);
    end

always @(posedge clk)
    if (CK_A && f_chk && !rst) begin
        if ($past(m_axis_tx_tvalid && !m_axis_tx_tready)) begin
            assert(m_axis_tx_tvalid);
            assert(m_axis_tx_tdata == $past(m_axis_tx_tdata));
            assert(m_axis_tx_tkeep == $past(m_axis_tx_tkeep));
            assert(m_axis_tx_tlast == $past(m_axis_tx_tlast));
            if (ULTRA_SCALE)    // tuser is not driven in 7-Series mode
                assert(m_axis_tx_tuser == $past(m_axis_tx_tuser));
        end
        if ($past(m_int_valid && !m_int_ready)) begin
            assert(m_int_valid);
            assert(m_int_data == $past(m_int_data));
        end
    end

// G: no deadlock (bounded progress under a fair environment)
wire f_fair    = m_axis_tx_tready && m_int_ready && f_gate;
wire f_blocked = s_evd_valid && f_sop && h_full;    // legit wait for the host
wire f_pend    = s_evd_valid && !f_blocked ||
                 sgt(f_end, f_tx) ||                 // ended event, TLP not done
                 cur_act && cur_n >= cur_cap && f_tx != f_ev ||  // full record
                 sgt(f_int_due, f_int);
wire f_prog    = evd_hs || tx_hs || int_hs;
reg  [4:0] f_wd;
always @(posedge clk)
    if (rst || !f_fair || !f_pend || f_prog)
        f_wd <= 0;
    else if (f_wd != 5'h1f)
        f_wd <= f_wd + 1'b1;

always @(*) if (CK_G && !rst) assert(f_wd < WD_LIMIT);

`ifdef FV_PROBES
////////////////////////////////////////////////////////////////////////////
// Internal probes (attached by the .sby script with connect, BUCKET_BITS=2
// only) and helper invariants tying the host model to the DUT ring RAMs.
// They are proved like any other assert; they only give the unbounded
// prover the inductive strengthening it would otherwise have to find.
(* keep *) wire [NB*PW-1:0] p_wptr;        // dut.dmacfg_w   (write pointer per bucket)
(* keep *) wire [NB*PW-1:0] p_ack;         // dut.dmacfg_ack (ack pointer per bucket)
(* keep *) wire [NB*20-1:0] p_page;        // dut.dmacfg_c   (page per bucket)
(* keep *) wire             p_req_valid;   // dut.s_evd_req_valid
(* keep *) wire             p_slots_full;  // dut.ntfy_slots_full
(* keep *) wire             p_sop;         // dut.s_evd_sop

wire f_hdr_bus = f_sop && !p_req_valid;   // presented header has its slot
genvar hb;
generate for (hb = 0; hb < NB; hb = hb + 1) begin: hlp
    wire [PW-1:0] iss  = m_iss[hb*PW +: PW];
    wire [PW-1:0] done = m_done[hb*PW +: PW];
    wire [PW-1:0] ap   = m_ap[hb*PW +: PW];
    wire          cur  = f_hdr_bus && h_b == hb;
    wire [PW-1:0] used = iss - ap;
    wire [PW-1:0] infl = iss - done;
    wire [PW-1:0] rd   = done - ap;
    // events in flight (queue entries f_tx .. f_ev-1) that target this bucket
    wire [CW-1:0] nq   = f_ev - f_tx;
    wire [1:0]    q0   = f_tx[1:0];
    wire [1:0]    q1   = f_tx[1:0] + 2'd1;
    wire [1:0]    q2   = f_tx[1:0] + 2'd2;
    wire [2:0]    qcnt = (nq > 0 && q_b[q0*BB +: BB] == hb) +
                         (nq > 1 && q_b[q1*BB +: BB] == hb) +
                         (nq > 2 && q_b[q2*BB +: BB] == hb);
    always @(*) if (EN_B && !rst) begin
        if (m_cfg[hb]) begin
            `FV_BCHK(p_wptr[hb*PW +: PW] == iss + cur)
            `FV_BCHK(p_page[hb*20 +: 20] == m_page[hb*20 +: 20])
            `FV_BCHK(infl == qcnt)
            if (!m_ackk[hb])                    // no record before the first ack
                `FV_BCHK(iss == 0 && done == 0 && !cur)
        end
        if (m_cfg[hb] && m_ackk[hb]) begin
            `FV_BCHK(p_ack[hb*PW +: PW] == ap)
            `FV_BCHK(rd <= used && used <= 9'd256)
            if (cur)
                `FV_BCHK(!used[PW-1])            // the slot taken was free
        end
    end
end endgenerate

// in-flight events only target configured, acked buckets
wire [CW-1:0] f_nq = f_ev - f_tx;
genvar qd;
generate for (qd = 0; qd < 3; qd = qd + 1) begin: hlq
    wire [1:0]    qi = f_tx[1:0] + qd;
    wire [BB-1:0] qb = q_b[qi*BB +: BB];
    always @(*) if (EN_B && !rst && f_nq > qd)
        `FV_BCHK(m_cfg[qb] && m_ackk[qb])
end endgenerate

always @(*) if (EN_B && !rst) begin
    `FV_BCHK(p_sop == f_sop)
    if (!f_sop)
        `FV_BCHK(!p_req_valid)                  // mid-event: slot already taken
    if (f_hdr_bus)
        `FV_BCHK(s_evd_valid)
    if (!p_slots_full)
        `FV_BCHK(s_evd_valid && f_sop && !h_full)
end

// E helpers: where the tracked record's DWs are at every cycle
localparam integer CWD = (DATA_BITS == 3) ? 64 : 128;   // record beat (core)
localparam integer WPB = CWD / 32;                       // DWs per record beat
localparam integer WIW = (DATA_BITS == 3) ? 1 : 2;
(* keep *) wire [CWD-1:0]  p_rb_data;      // dut.rb_data
(* keep *) wire            p_rb_valid;     // dut.rb_valid
(* keep *) wire            p_rb_last;      // dut.rb_last
(* keep *) wire [WIW-1:0]  p_rb_widx;      // dut.rb_widx
(* keep *) wire            p_rec_beat;     // dut.rec_beat (7-Series)
(* keep *) wire            p_rec_2beat;    // dut.rec_2beat (7-Series)
(* keep *) wire            p_rec_pad;      // dut.rec_pad
(* keep *) wire            p_rec_drop;     // dut.rec_drop
(* keep *) wire            p_ovf;          // dut.ovf_flag
(* keep *) wire            p_inpkt;        // dut.inpacket
(* keep *) wire [31:0]     p_wrap;         // dut.memwr.tmp_axis_data_wrap (7-Series)
(* keep *) wire [1:0]      p_mstate;       // dut.memwr.dma_state (7-Series)
(* keep *) wire            p_pkt_last;     // dut.memwr.pcie_pkt_last (7-Series)

// US+ records are 1 beat: the DUT has no rec_beat / rec_2beat (constant 0)
wire q_rec_beat  = (DATA_BITS == 3) && p_rec_beat;
wire q_rec_2beat = (DATA_BITS == 3) && p_rec_2beat;
wire f_t_cur  = f_t && f_t_idx == f_ev - 1'b1;           // tracked is the newest event
wire f_t_2b   = DATA_BITS == 3 && f_t_cap == 4;          // two record beats
wire f_nxt_bus = f_sop && !p_req_valid;                  // next event has its slot
wire f_rb_jb  = f_t_2b && p_rb_last;                     // beat held in rb (valid)
wire [2:0] f_t_rec_n = (f_t_n > f_t_cap) ? f_t_cap[2:0] : f_t_n;  // words in record

always @(*) if (CK_E && !rst) begin
    if (p_rb_valid)
        assert(p_rb_widx == 0);
    if (s_evd_valid && f_sop && p_inpkt)
        assert(p_ovf == h_iss[PW-1]);                     // phase for this header
    if (p_inpkt && f_sop)
        assert(s_evd_valid);                              // header held since last cycle
    if (f_nxt_bus || !p_slots_full)
        assert(p_inpkt);
    if (f_t_cur) begin
        if (!f_nxt_bus)
            assert(q_rec_2beat == f_t_2b);
        if (p_rec_pad)
            assert(f_t_end && f_t_2b && f_t_n <= 2 && !p_rec_drop);
        if (p_rec_drop)
            assert(!f_t_end && f_t_n >= f_t_cap);
        if (!p_rb_valid && p_rb_widx != 0) begin            // beat being filled
            assert(!f_t_end && !p_rec_drop && !p_rec_pad);
            assert(f_t_n == q_rec_beat * WPB + p_rb_widx);
        end
        if (p_rb_valid) begin                                // complete beat in rb
            assert(f_t_end || f_t_rec_n >= (f_rb_jb + 1) * WPB);
            if (!f_t_2b)
                assert(p_rb_last);
        end
    end
end

genvar rl;
generate for (rl = 0; rl < WPB; rl = rl + 1) begin: hle
    wire [31:0] rbw = p_rb_data[rl*32 +: 32];
    wire [2:0]  jf  = q_rec_beat * WPB + rl;                 // beat being filled
    wire [2:0]  jv  = f_rb_jb * WPB + rl;                    // complete beat
    always @(*) if (CK_E && !rst && f_t_cur) begin
        if (!p_rb_valid && p_rb_widx != 0)
            assert(rbw == ((rl < p_rb_widx) ? t_exp(jf) : 32'h0));
        if (p_rb_valid)
            assert(rbw == t_exp(jv));
    end
end endgenerate

// 7-Series 3DW: memwr keeps the upper DW of the last record beat for the next
// TX beat
wire [2:0] f_kg = m_axis_tx_tvalid ? f_tx_beat : f_tx_beat - 1'b1;  // last loaded beat
wire [3:0] f_wj = { f_kg, 1'b0 } - 1'b1;                           // DW in wrap reg
always @(*)
    if (CK_E && !rst && !ULTRA_SCALE && f_t && f_tx == f_t_idx &&
        (m_axis_tx_tvalid || f_tx_beat != 0) && f_kg != 0 && f_wj < f_t_cap)
        assert(p_wrap == bswap(t_exp(f_wj[2:0])));

// 7-Series 3DW: memwr state vs. the tracked TLP. ADDR (2): only the header
// is loaded; TRANSFER (3): beats 1 .. cap/2 loaded, pkt_last at cap/2 (the
// tail beat comes from the wrap register); any other state: tail loaded.
wire f_tstart = f_t && f_tx == f_t_idx && (m_axis_tx_tvalid || f_tx_beat != 0);
always @(*)
    if (CK_E && !rst && !ULTRA_SCALE && f_tstart) begin
        if (p_mstate == 2)
            assert(f_kg == 0);
        if (p_mstate == 3)
            assert(f_kg != 0 && f_kg <= f_t_cap[3:1] && p_pkt_last == (f_kg == f_t_cap[3:1]));
        if (p_mstate < 2)
            assert(f_kg == f_t_cap[3:1] + 1'b1);
        if (f_t_cur && p_rb_valid) begin               // rb holds the next beat read
            assert(p_mstate >= 2);
            if (p_mstate == 2)
                assert(!f_rb_jb);
            if (p_mstate == 3)
                assert(f_rb_jb && !p_pkt_last);
        end
    end
`endif

////////////////////////////////////////////////////////////////////////////
// Covers
reg [NB-1:0] f_bkt_seen;     // buckets that received a record
reg          f_blk_seen;     // header waited on a full ring
reg          f_blk_pass;     // ... and was accepted later
reg          f_long_done;    // an event longer than the record completed
reg          f_noint_done;   // an event without interrupt completed
reg          f_int_seen;     // tracked interrupt delivered
always @(posedge clk)
    if (rst) begin
        f_bkt_seen   <= 0;
        f_blk_seen   <= 1'b0;
        f_blk_pass   <= 1'b0;
        f_long_done  <= 1'b0;
        f_noint_done <= 1'b0;
        f_int_seen   <= 1'b0;
    end else begin
        if (tlp_done)
            f_bkt_seen[tx_b] <= 1'b1;
        if (f_blocked)
            f_blk_seen <= 1'b1;
        if (hdr_hs && f_blk_seen)
            f_blk_pass <= 1'b1;
        if (f_t_rel && f_t_n > f_t_cap)
            f_long_done <= 1'b1;
        if (f_t_rel && !f_t_hasint)
            f_noint_done <= 1'b1;
        if (int_hs && f_t && f_t_hasint && f_int == f_t_iord)
            f_int_seen <= 1'b1;
    end

always @(posedge clk) if (!rst) begin
    // events of 1 .. 6 words written out (record + interrupt done)
    cover(f_t_rel && f_t_n == 1);
    cover(f_t_rel && f_t_n == 2);
    cover(f_t_rel && f_t_n == 3);
    cover(f_t_rel && f_t_n == 4);
    if (LONG_EVENTS) begin
        cover(f_t_rel && f_t_n == 5);
        cover(f_t_rel && f_t_n == 6);
        // a later event still goes through after a long (dropped tail) event
        cover(f_long_done && tlp_done);
    end
    if (DATA_BITS == 3) begin
        cover(f_t_rel && f_t_n == 1 && f_t_cap == 4);    // padded 2nd beat
        cover(f_t_rel && f_t_n == 2 && f_t_cap == 2);    // full 1-beat record
        if (LONG_EVENTS)
            cover(f_t_rel && f_t_n == 3 && f_t_cap == 2);    // truncated
    end
    // several records back to back (4 events done)
    cover(f_tx == f_ev && f_tx == 4);
    // multi-bucket: records in every ring
    cover(&f_bkt_seen);
    // flow control: header held on a full ring, accepted after the host ack
    cover(f_blk_pass && tlp_done);
    // interrupts
    cover(f_int_seen && f_noint_done);
    if (DATA_BITS == 5) begin
        cover(tlp_done && tx_sw);
        cover(tlp_done && !tx_sw);
    end
end
`endif

endmodule
