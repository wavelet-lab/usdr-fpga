// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for dma_rxrq_us (+ bsig_to_burstbuffer) (SymbiYosys).
//
// Configuration (host writes on s_al, only while the DMA is stopped):
//   group 0, slot s  DMA buffer s page address [31:12]
//   group 6, slot s  DMA buffer s address [63:32] (DMA_ADDR64 = 1)
//   group 1          burst size: wdata[BSB-3:DB-3] = words - 1
//   group 2          bursts per DMA buffer - 1 (B = 1 .. 32)
//   group 7          DMA buffer limit in 4 KiB pages - 1
// Burst size, burst count, limit, cfg_max_payload_sz (MPS) and one buffer
// page are free constants; every write of a group carries that constant.
// B is any of 1 .. 32. The DMA is started (axis_control) only after groups
// 1, 2 and 7 were written, with the DMA off for >= 3 cycles, nothing in
// flight on m_tcq and no s_al write in the same cycle.
//
// Front end model: fe_ext_rx / fe_simple_rx as connected in
// usdr_app_generic_us. The DMA drives the FE burst logic reset
// (fifo_burst_rst) and the FE returns fifo_burst_rst_ack, registered with
// its burst state. FE_SLOW = 0: ASYNC_BURST_CLOCK = 0 (burst clock = clk);
// FE_SLOW = 1: an arbitrary slower burst clock (fe_tick), reset, ack and
// toggles cross 2-flop synchronizers. Words arrive at any
// rate up to one per cycle (fe_word). A burst is N words. At its first
// word the burst is either filled or skipped: skipped when fe_dskip
// (pseudo-random skip) or when the FIFO holds CAP filled, unreleased bursts
// (FIFO full, cfg_rxclk_total = CAP). At the last word fifo_burst_fill
// (filled, = wptr[0]) or fifo_burst_skip (skipped) toggles, registered.
// fifo_burst_mlowmrk toggles, one cycle after the FE's brst_cur_wcnt crosses
// a multiple of the MPS (only inside filled bursts, not at the last word),
// exactly as rts_mlowmrk in the FE. fifo_burst_release frees one burst.
//
// m_tcq consumer (al_ram_to_pcie_memwr): m_tcq_ready free; one completion
// (m_tcq_cvalid) per accepted request, any time after the accept.
// Host: int_ready free. stat_cnf (event processed, the host has read
// axis_fburts / axis_fbuffs) only for an interrupt already taken; the host
// confirms (axis_confirm) only buffers it was notified about.
// USB = 1: inplace_cnf_enabled = 1, inplace_cnf_ready free, no stat_cnf,
// no confirm.
//
// Bookkeeping: "words" are DATA_BITS-wide FIFO words. The harness counts
// filled words (f_fw), words reported to the DMA (f_rep = filled + MPS
// chunks of the current burst), words requested on m_tcq (f_rq), completed
// (f_cmp) and released (f_rel), and mirrors each DMA buffer: burst bitmap
// (shifted in from bit 31, as the host reads it: burst i of B at bit
// 32 - B + i), all-filled flag, number of all-skipped buffers before it.
// All-skipped buffers are not DMA buffers (not counted, not sent). One DMA
// buffer, whose sequence number is congruent to the free slot fv_slot mod
// 32, is picked non-deterministically at its start and tracked.
//
// Properties (CHECK bits):
//   1  A  AXI-S: m_tcq valid + laddr / raddr / length / tag held until ready;
//         int_valid and inplace_cnf_valid held until ready; no m_tcq valid
//         right after reset or raised while the DMA is off.
//   2  B  Requests: length <= MPS, no 4 KiB crossing, laddr = FIFO word
//         offset of the request (requests are contiguous in the FIFO),
//         every requested word was reported filled before, at most one
//         request in flight, the buffer it goes to was confirmed back by
//         the host (< 32 buffers unconfirmed).
//   4  C  Tracked buffer: its requests cover exactly its words (no request
//         crosses its start or end), all requests except the last are
//         exactly MPS, so it gets exactly ceil(words / MPS) requests; raddr
//         = page + offset inside the buffer.
//   8  D  Burst info: inram counter = number of DMA buffers; while the
//         tracked buffer is the one to be notified, axis_fburts_data is its
//         bitmap, axis_fbuffs_data[23:0] the number of all-skipped buffers
//         before it, [31] all bursts filled. ntfysent / confirmed counters.
//   16 E  Release and interrupts: never release a burst before its words
//         were transferred (completed), release one burst per cycle from
//         the cycle after the completion is counted,
//         an interrupt per DMA buffer, only after all its words completed;
//         no interrupt in USB mode.
//   32 F  Bounds: inram - xfred <= 31 (buf_stats has 32 slots), DMA buffers
//         - notified < 64 (bursts_b_stats has 64 slots).
//   64 G  No deadlock (LIVE env): with every responder answering within
//         D_FAIR cycles, a complete DMA buffer gets its interrupt
//         (USB: in-place confirmation), with progress every < WD_LIMIT
//         cycles.
//   128 H Refinement map (FV_PROBES only): DUT registers and the buf_stats /
//         bursts_b_stats / dma_addrs slots in use related to the harness
//         model (a queue of complete, not yet closed DMA buffers). Proven
//         on its own (prove_db4_h), assumed by the other groups with bit
//         256 (prove_db4_h<g>). Work in progress: not converged yet.
//
// Usage limits 1, 2 (unsupported configurations, see the module header and
// dma_rxrq_us.md), excluded from the default environment (tasks bug*,
// expected to fail):
//   1 (BUG1 = 1)  limit: a DMA buffer must span >= 2 words. 1-word bursts
//     with 1 burst per buffer: two DMA buffers
//     complete in consecutive cycles, the second one's buf_stats entry is
//     written with the full_buffer_filled_z_reset value (finished, 0 bytes)
//     instead of tbuffer_data. That buffer is closed by a noop (its
//     interrupt comes with no data) and every later buffer gets the
//     previous buffer's FIFO data.
//   2 (MPS_MAX = 3)  limit: cfg_max_payload_sz = 3 (1024 B) needs
//     BUFFER_BURST_BITS >= 7 (default 6, as here): m_tcq_length is
//     [BUFFER_BURST_BITS-1+3:DATA_BITS], narrower than pcie_reqsize_z /
//     dma_req_len, so a long request is truncated while the full length is
//     counted (laddr / raddr advance by the short length, the FIFO burst is
//     released before it was read).
// Stop (STOP = 1): the host may stop and start at any time (start is
// latched by the DMA). A stopped DMA must have nothing in flight on m_tcq
// and must not drop int_valid / inplace_cnf_valid; the FE must be reset
// between sessions. Before the deferred stop + FE reset handshake (RTL fix
// of 2026-11-30) a stop while a request was issued left m_tcq_valid high
// with m_tcq_laddr reset under it and dropped int / in-place valid.
// Usage limit: CAP <= 30. With a FE FIFO of more bursts than that,
// inram - xfred can reach 32 and the in-progress buffer overwrites the
// buf_stats slot of a buffer that is not sent yet (one burst per buffer and
// a slow host / PCIe link).
`default_nettype none

module fv_dma_rxrq_us #(
    parameter integer DATA_BITS        = 4,
    parameter integer BUFFER_SIZE_BITS = 10,
    parameter integer DMA_ADDR64       = 0,
    parameter integer CAP              = 4,    // FE FIFO capacity, bursts
    parameter integer NMIN             = 1,    // min burst words
    parameter integer BUG1             = 0,    // 0: exclude 1-word bursts with
                                               // 1 burst per buffer (bug 1)
    parameter integer NMAX             = 0,    // max burst words (0: any)
    parameter integer FIX_BZ           = -1,   // >= 0: bursts per buffer - 1 fixed (covers)
    parameter integer COVER_SET        = 0,    // see Cover
    parameter integer MPS_MAX          = 2,    // cfg_max_payload_sz <= MPS_MAX (3: bug 2)
    parameter integer USB              = 0,
    parameter integer STOP             = 0,    // 1: stop / start at any time
    parameter integer FE_SLOW          = 0,    // 1: FE burst clock is an arbitrary
                                               // slower clock (fe_tick = its edge):
                                               // reset / toggles cross 2-flop syncs
    parameter integer D_FAIR           = 2,
    parameter integer WD_LIMIT         = 24,
    parameter integer CHECK            = 63
)(
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  s_al_waddr,
    input  wire [31:0] s_al_wdata,
    input  wire        s_al_wvalid,
    input  wire [2:0]  axis_control_data,
    input  wire        axis_control_valid,
    input  wire        axis_confirm_valid,
    input  wire        int_ready,
    input  wire        stat_cnf_valid,
    input  wire        inplace_cnf_ready,
    input  wire        m_tcq_ready,
    input  wire        m_tcq_cvalid,
    input  wire        fe_word,
    input  wire        fe_dskip,
    input  wire        fe_tick,
    input  wire        f_pick
);

localparam integer DB  = DATA_BITS;
localparam integer BSB = BUFFER_SIZE_BITS;
localparam integer RAW = DMA_ADDR64 ? 64 : 32;
localparam integer TBW = BSB + 5;
localparam integer NW  = BSB - DB;            // burst words - 1 width
localparam integer CW  = NW + 12;             // cumulative word counters:
                                              // > 64 buffers of 32 bursts
localparam integer SW  = 8;                   // buffer sequence counters
localparam integer FL  = 12 - DB;             // words in 4 KiB, log2

localparam CK_A = (CHECK &  1) != 0;
localparam CK_B = (CHECK &  2) != 0;
localparam CK_C = (CHECK &  4) != 0;
localparam CK_D = (CHECK &  8) != 0;
localparam CK_E = (CHECK & 16) != 0;
localparam CK_F = (CHECK & 32) != 0;
localparam CK_G = (CHECK & 64) != 0;
// 128: H, refinement map (helper invariants on DUT internals, FV_PROBES)
// 256: assume H instead (sound when H is proven on its own: that proof
//      assumes nothing from the other groups)
localparam CK_H = (CHECK & 128) != 0;
localparam AS_H = (CHECK & 256) != 0;

////////////////////////////////////////////////////////////////////////////
// DUT
wire              s_al_wready;
wire              axis_control_ready;
wire              axis_confirm_ready;
wire [31:0]       axis_stat_data;
wire              axis_stat_valid;
wire [31:0]       axis_fburts_data;
wire              axis_fburts_valid;
wire [31:0]       axis_fbuffs_data;
wire              axis_fbuffs_valid;
wire              int_valid;
wire              stat_cnf_ready;
wire              inplace_cnf_valid;
wire              rx_streamingready;
wire              rx_dmaactive;
wire              m_tcq_valid;
wire [BSB-1:DB]   m_tcq_laddr;
wire [RAW-1:DB]   m_tcq_raddr;
wire [8:DB]       m_tcq_length;
wire [0:0]        m_tcq_tag;
wire              m_tcq_cready;
wire              fifo_burst_release;

wire              fe_skip_t;        // FE toggles as the DMA sees them
wire              fe_fill_t;
wire              fe_ml_t;
wire              dut_fb_rst;
wire              fe_ack;

(* anyconst *) reg [1:0]      fv_mps;

dma_rxrq_us #(
    .BUFFER_SIZE_BITS(BSB),
    .BUFFER_BURST_BITS(6),
    .REMOTE_ADDR_WIDTH(RAW),
    .MEM_TAG(1),
    .DATA_BITS(DB),
    .ULTRA_SCALE(1),
    .DMA_ADDR64(DMA_ADDR64)
) dut (
    .clk(clk), .rst(rst),
    .s_al_waddr(s_al_waddr), .s_al_wdata(s_al_wdata),
    .s_al_wvalid(s_al_wvalid), .s_al_wready(s_al_wready),
    .axis_control_data(axis_control_data), .axis_control_valid(axis_control_valid),
    .axis_control_ready(axis_control_ready),
    .axis_confirm_valid(axis_confirm_valid), .axis_confirm_ready(axis_confirm_ready),
    .axis_stat_data(axis_stat_data), .axis_stat_valid(axis_stat_valid), .axis_stat_ready(1'b1),
    .axis_fburts_data(axis_fburts_data), .axis_fburts_valid(axis_fburts_valid),
    .axis_fburts_ready(1'b1),
    .axis_fbuffs_data(axis_fbuffs_data), .axis_fbuffs_valid(axis_fbuffs_valid),
    .axis_fbuffs_ready(1'b1),
    .int_ready(int_ready), .int_valid(int_valid),
    .stat_cnf_ready(stat_cnf_ready), .stat_cnf_valid(stat_cnf_valid),
    .inplace_cnf_enabled(USB != 0),
    .inplace_cnf_valid(inplace_cnf_valid), .inplace_cnf_ready(inplace_cnf_ready),
    .rx_streamingready(rx_streamingready), .rx_dmaactive(rx_dmaactive),
    .cfg_max_payload_sz(fv_mps), .fe_stat(6'd0),
    .m_tcq_valid(m_tcq_valid), .m_tcq_ready(m_tcq_ready),
    .m_tcq_laddr(m_tcq_laddr), .m_tcq_raddr(m_tcq_raddr),
    .m_tcq_length(m_tcq_length), .m_tcq_tag(m_tcq_tag),
    .m_tcq_cvalid(m_tcq_cvalid), .m_tcq_cready(m_tcq_cready), .m_tcq_ctag(1'b0),
    .fifo_burst_release(fifo_burst_release),
    .fifo_burst_rst(dut_fb_rst), .fifo_burst_rst_ack(fe_ack),
    .fifo_burst_avail_z({(BSB-5){1'b0}}),
    .fifo_burst_skip(fe_skip_t),
    .fifo_burst_fill(fe_fill_t),
    .fifo_burst_mlowmrk(fe_ml_t)
);

`ifdef FORMAL
function sneg;                      // a < 0 on a wrapping counter
    input [CW-1:0] a;
    sneg = a[CW-1];
endfunction

reg [1:0] f_rc = 2'd0;               // reset: first 2 cycles
always @(posedge clk) if (f_rc != 2'd3) f_rc <= f_rc + 1'b1;
always @(*) assume(rst == (f_rc < 2'd2));

reg f_chk = 1'b0;                   // $past() refers to a cycle after reset
reg f_chk0 = 1'b0;
always @(posedge clk) begin
    f_chk0 <= !rst;
    f_chk  <= f_chk0;
end

wire on = rx_dmaactive && !rst;     // DMA running, FE out of reset
reg f_on_q = 1'b0;
always @(posedge clk) f_on_q <= on;

////////////////////////////////////////////////////////////////////////////
// Configuration constants
(* anyconst *) reg [NW-1:0]   fv_wz;      // burst words - 1
(* anyconst *) reg [4:0]      fv_bz;      // bursts per DMA buffer - 1
(* anyconst *) reg [TBW-1:12] fv_lim;     // DMA buffer limit, pages - 1
(* anyconst *) reg [4:0]      fv_slot;    // tracked DMA buffer slot
(* anyconst *) reg [RAW-1:12] fv_page;    // its page

wire [CW-1:0] f_n   = {{(CW-NW){1'b0}}, fv_wz} + 1'b1;   // words per burst
wire [3:0]    f_ml2 = 7 - DB + fv_mps;                    // log2 MPS words
wire [CW-1:0] f_m   = {{(CW-1){1'b0}}, 1'b1} << f_ml2;    // MPS words

wire [31:0] f_bufw = ({27'd0, fv_bz} + 32'd1) * {{(32-CW){1'b0}}, f_n};
wire [31:0] f_limw = ({{(32-TBW+12){1'b0}}, fv_lim} + 32'd1) << FL;

always @(*) begin
    assume(fv_mps <= MPS_MAX);
    if (FIX_BZ >= 0)
        assume(fv_bz == FIX_BZ);
    if (NMAX > 0)
        assume(fv_wz < NMAX);
    assume(fv_wz >= NMIN - 1);
    // Bug 1: two DMA buffers completing in consecutive cycles (1-word
    // bursts, 1 burst per buffer): the second buffer's size is replaced by
    // the buf_stats reset value, it is closed by a noop and its data is
    // sent with the next buffer. Excluded unless BUG1 = 1.
    if (BUG1 == 0)
        assume(fv_wz != 0 || fv_bz != 0);
    assume(f_bufw <= f_limw);       // the DMA buffer holds B bursts
end

////////////////////////////////////////////////////////////////////////////
// s_al configuration writes and control
wire [2:0] al_g      = s_al_waddr[7:5];
wire       ctl_start = axis_control_valid &&  axis_control_data[0] && !axis_control_data[2];
wire       ctl_stop  = axis_control_valid && !axis_control_data[0] && !axis_control_data[2];

reg f_w1, f_w2, f_w7, f_wlo, f_whi;
reg [1:0] f_off;
reg       f_pend;                   // accepted request waiting for completion
reg       f_startq = 1'b0;          // start requested since the last stop

always @(posedge clk)
    if (rst || ctl_stop)
        f_startq <= 1'b0;
    else if (ctl_start)
        f_startq <= 1'b1;

always @(*) begin
    if (rst || rx_dmaactive || ctl_start || f_startq)
        assume(!s_al_wvalid);
    if (s_al_wvalid) begin
        if (al_g == 3'd1) assume(s_al_wdata[BSB-3:DB-3] == fv_wz);
        if (al_g == 3'd2) assume(s_al_wdata[4:0] == fv_bz);
        if (al_g == 3'd7) assume(s_al_wdata[TBW-1:12] == fv_lim);
        if (al_g == 3'd0 && s_al_waddr[4:0] == fv_slot)
            assume(s_al_wdata[31:12] == fv_page[31:12]);
    end
    if (rst)
        assume(!axis_control_valid);
    if (ctl_start)
        if (STOP != 0)      // the DMA defers and latches stop / start itself
            assume(f_w1 && f_w2 && f_w7);
        else
            assume(!rx_dmaactive && f_w1 && f_w2 && f_w7 && f_off == 2'd3 &&
                   !m_tcq_valid && !f_pend);
    if (ctl_stop)
        assume(STOP != 0);
end

generate
if (DMA_ADDR64) begin: g_a64
    always @(*)
        if (s_al_wvalid && al_g == 3'd6 && s_al_waddr[4:0] == fv_slot)
            assume(s_al_wdata == fv_page[63:32]);
end
endgenerate

always @(posedge clk)
    if (rst) begin
        f_w1 <= 1'b0; f_w2 <= 1'b0; f_w7 <= 1'b0;
        f_wlo <= 1'b0; f_whi <= (DMA_ADDR64 == 0);
        f_off <= 2'd0;
    end else begin
        if (s_al_wvalid) begin
            if (al_g == 3'd1) f_w1 <= 1'b1;
            if (al_g == 3'd2) f_w2 <= 1'b1;
            if (al_g == 3'd7) f_w7 <= 1'b1;
            if (al_g == 3'd0 && s_al_waddr[4:0] == fv_slot) f_wlo <= 1'b1;
            if (al_g == 3'd6 && s_al_waddr[4:0] == fv_slot) f_whi <= 1'b1;
        end
        if (rx_dmaactive)
            f_off <= 2'd0;
        else if (f_off != 2'd3)
            f_off <= f_off + 1'b1;
    end

////////////////////////////////////////////////////////////////////////////
// m_tcq consumer
wire          tcq_hs = m_tcq_valid && m_tcq_ready;
wire [CW-1:0] rq_len = {{(CW-(9-DB)){1'b0}}, m_tcq_length} + 1'b1;
reg  [CW-1:0] f_plen;

always @(*) begin
    if (rst || !f_pend)
        assume(!m_tcq_cvalid);
end

always @(posedge clk)
    if (rst)
        f_pend <= 1'b0;
    else begin
        if (m_tcq_cvalid)
            f_pend <= 1'b0;
        if (tcq_hs) begin
            f_pend <= 1'b1;
            f_plen <= rq_len;
        end
    end

////////////////////////////////////////////////////////////////////////////
// Front end (fe_ext_rx, ASYNC_BURST_CLOCK = 0)
reg [CW-1:0] fe_widx;       // word index inside the burst
reg [CW-1:0] fe_mcnt;       // brst_cur_wcnt
reg          fe_bskip;      // current burst is skipped
reg          fe_wprev;      // wmrk_prev
reg          fe_skip_r = 1'b0, fe_fill_r = 1'b0, fe_ml_r = 1'b0;   // FE side toggles
reg [CW-1:0] f_fills;       // FIFO wptr (filled bursts)
reg [CW-1:0] f_rels;        // FIFO rptr (released bursts)

wire [CW-1:0] f_occ  = f_fills - f_rels;
wire       fe_full   = f_occ >= CAP;
wire       fe_first  = fe_widx == 0;
wire       fe_last   = fe_widx == f_n - 1'b1;
wire       fe_cskip  = fe_first ? (fe_dskip || fe_full) : fe_bskip;
wire       fe_rbit   = fe_mcnt[f_ml2];
wire       fe_sml    = fe_rbit ^ fe_wprev;

// FE burst reset: the request (fifo_burst_rst) and the FE burst clock
// side (clk_burst_rst, fe_crst). The FE state below changes on FE clock
// edges only (fe_t).
wire fe_t  = FE_SLOW == 0 || fe_tick;
wire fe_rq = rst || dut_fb_rst;
wire fe_w  = fe_word && fe_t;
reg  fe_s1 = 1'b1, fe_s2 = 1'b1, fe_rstq = 1'b1, fe_a1 = 1'b1, fe_a2 = 1'b1;
reg  fe_d_skip = 1'b0, fe_d_fill = 1'b0, fe_d_ml = 1'b0;    // DMA side syncs, 1st flop
reg  fe_e_skip = 1'b0, fe_e_fill = 1'b0, fe_e_ml = 1'b0;    // 2nd flop
wire fe_crst = FE_SLOW != 0 ? fe_s2 : fe_rq;

always @(posedge clk) begin
    if (fe_t) begin
        fe_s1   <= fe_rq;
        fe_s2   <= fe_s1;
        fe_rstq <= fe_crst;         // burst_rst_q: registered with the FE state
    end
    fe_a1 <= fe_rstq;
    fe_a2 <= fe_a1;
    if (fe_rq) begin
        {fe_d_skip, fe_d_fill, fe_d_ml} <= 3'b000;
        {fe_e_skip, fe_e_fill, fe_e_ml} <= 3'b000;
    end else begin
        {fe_d_skip, fe_d_fill, fe_d_ml} <= {fe_skip_r, fe_fill_r, fe_ml_r};
        {fe_e_skip, fe_e_fill, fe_e_ml} <= {fe_d_skip, fe_d_fill, fe_d_ml};
    end
end
assign fe_ack    = FE_SLOW != 0 ? fe_a2 : fe_rstq;
assign fe_skip_t = FE_SLOW != 0 ? fe_e_skip : fe_skip_r;
assign fe_fill_t = FE_SLOW != 0 ? fe_e_fill : fe_fill_r;
assign fe_ml_t   = FE_SLOW != 0 ? fe_e_ml   : fe_ml_r;

// FE state is the reset state
wire fe_init = fe_widx == 0 && fe_mcnt == 0 && !fe_bskip && !fe_wprev &&
               !fe_skip_r && !fe_fill_r && !fe_ml_r && f_fills == 0 && f_rels == 0;

always @(posedge clk)
    if (rst || fe_rq || fe_crst && fe_t)   // rptr: reset on both sides
        f_rels <= 0;
    else if (fifo_burst_release)
        f_rels <= f_rels + 1'b1;

always @(posedge clk)
    if (rst || fe_t && fe_crst) begin   // rst: the FE starts in reset at power-on
        fe_widx   <= 0;
        fe_mcnt   <= 0;
        fe_bskip  <= 1'b0;
        fe_wprev  <= 1'b0;
        fe_ml_r   <= 1'b0;
        fe_fill_r <= 1'b0;
        fe_skip_r <= 1'b0;
        f_fills   <= 0;
    end else if (fe_t) begin
        fe_ml_r <= fe_sml;
        if (fe_w) begin
            if (fe_first)
                fe_bskip <= fe_dskip || fe_full;
            if (fe_last) begin
                fe_widx  <= 0;
                fe_mcnt  <= 0;
                fe_wprev <= fe_sml;
                if (fe_cskip)
                    fe_skip_r <= !fe_skip_r;
                else begin
                    fe_fill_r <= !fe_fill_r;
                    f_fills   <= f_fills + 1'b1;
                end
            end else begin
                fe_widx <= fe_widx + 1'b1;
                if (!fe_cskip)
                    fe_mcnt <= fe_mcnt + 1'b1;
            end
        end
    end

// Burst events as the DMA sees them
reg q_fill = 1'b0, q_skip = 1'b0, q_ml = 1'b0;
always @(posedge clk) begin
    q_fill <= fe_fill_t;
    q_skip <= fe_skip_t;
    q_ml   <= fe_ml_t;
end
wire ev_fill = on && (fe_fill_t != q_fill);
wire ev_skip = on && (fe_skip_t != q_skip);
wire ev_ml   = on && (fe_ml_t   != q_ml);
wire ev_brst = ev_fill || ev_skip;

////////////////////////////////////////////////////////////////////////////
// DMA buffer model
reg  [5:0]    hb_cnt;       // bursts so far in the current buffer
reg  [31:0]   hb_map;
reg           hb_nz;        // a burst was filled
reg           hb_full;      // all bursts filled
reg  [23:0]   hb_zs;        // all-skipped buffers since the last DMA buffer
reg  [CW-1:0] hb_words;
reg  [5:0]    hb_nb;        // filled bursts in the current buffer
reg  [CW-1:0] f_fw;         // filled words (completed bursts)
reg  [CW-1:0] f_mlw;        // words of the current burst reported by mlowmrk
reg  [SW-1:0] f_seq;        // DMA buffers completed
wire [CW-1:0] f_rep      = f_fw + f_mlw;

wire          hb_end     = ev_brst && hb_cnt == {1'b0, fv_bz};
wire [31:0]   hb_map_n   = {ev_fill, hb_map[31:1]};
wire          hb_nz_n    = hb_nz || ev_fill;
wire          hb_full_n  = hb_full && ev_fill;
wire [CW-1:0] hb_words_n = hb_words + (ev_fill ? f_n : {CW{1'b0}});
wire [5:0]    hb_nb_n    = hb_nb + ev_fill;

always @(posedge clk)
    if (!on) begin
        hb_cnt <= 0; hb_map <= 0; hb_nz <= 1'b0; hb_full <= 1'b1;
        hb_zs <= 0; hb_words <= 0; hb_nb <= 0; f_fw <= 0; f_mlw <= 0; f_seq <= 0;
    end else begin
        if (ev_ml && !ev_brst)
            f_mlw <= f_mlw + f_m;
        if (ev_brst) begin
            f_mlw <= 0;
            if (ev_fill)
                f_fw <= f_fw + f_n;
            if (hb_end) begin
                hb_cnt <= 0; hb_map <= 0; hb_nz <= 1'b0; hb_full <= 1'b1;
                hb_words <= 0; hb_nb <= 0;
                if (hb_nz_n) begin
                    f_seq <= f_seq + 1'b1;
                    hb_zs <= 0;
                end else
                    hb_zs <= hb_zs + 1'b1;
            end else begin
                hb_cnt   <= hb_cnt + 1'b1;
                hb_map   <= hb_map_n;
                hb_nz    <= hb_nz_n;
                hb_full  <= hb_full_n;
                hb_words <= hb_words_n;
                hb_nb    <= hb_nb_n;
            end
        end
    end

////////////////////////////////////////////////////////////////////////////
// Transfer / host counters
wire int_hs = int_valid && int_ready;
wire ipc_hs = inplace_cnf_valid && inplace_cnf_ready;
wire scf_hs = stat_cnf_valid && stat_cnf_ready;
wire cnf_hs = axis_confirm_valid && axis_confirm_ready;

reg [CW-1:0] f_rq, f_cmp, f_rel;
reg [SW-1:0] f_int, f_nt, f_cf;

always @(*) begin
    if (!on || USB != 0) begin
        assume(!stat_cnf_valid);
        assume(!axis_confirm_valid);
    end
    if (f_nt == f_int)              // event processed only after its interrupt
        assume(!stat_cnf_valid);
    if (f_cf == f_nt)               // host confirms notified buffers only
        assume(!axis_confirm_valid);
end

always @(posedge clk)
    if (!on) begin
        f_rq <= 0; f_cmp <= 0; f_rel <= 0;
        f_int <= 0; f_nt <= 0; f_cf <= 0;
    end else begin
        if (tcq_hs)             f_rq  <= f_rq + rq_len;
        if (m_tcq_cvalid)       f_cmp <= f_cmp + f_plen;
        if (fifo_burst_release) f_rel <= f_rel + f_n;
        if (int_hs)             f_int <= f_int + 1'b1;
        if (scf_hs || ipc_hs)   f_nt  <= f_nt + 1'b1;
        if (cnf_hs)             f_cf  <= f_cf + 1'b1;
    end

wire [5:0] st_cnf = axis_stat_data[5:0];
wire [5:0] st_xf  = axis_stat_data[13:8];
wire [5:0] st_inr = axis_stat_data[21:16];
wire [5:0] st_nt  = axis_stat_data[29:24];

////////////////////////////////////////////////////////////////////////////
// Tracked DMA buffer
reg  [1:0]    trk_st;       // 0 idle, 1 filling, 2 complete, 3 retired
reg  [SW-1:0] trk_seq;
reg  [CW-1:0] trk_start, trk_words, trk_sum, trk_nreq;
reg  [31:0]   trk_map;
reg  [23:0]   trk_zs;
reg           trk_full, trk_pg, trk_short, trk_noop;

wire          trk_pick  = on && trk_st == 2'd0 && f_pick && hb_cnt == 0 &&
                          f_mlw == 0 && f_seq[4:0] == fv_slot;
wire [CW-1:0] rq_d      = f_rq - trk_start;          // request offset
wire [CW-1:0] rq_e      = rq_d + rq_len;             // request end offset
wire          rq_before = sneg(rq_d);
wire          trk_on    = trk_st == 2'd1 || trk_st == 2'd2;
wire          rq_trk    = trk_st == 2'd1 && !rq_before ||
                          trk_st == 2'd2 && !rq_before && rq_d < trk_words;
wire [CW-1:0] trk_nexp  = (trk_words + f_m - 1'b1) >> f_ml2;
wire [RAW-1:DB] rq_raddr = {fv_page, {FL{1'b0}}} + {{(RAW-DB-CW){1'b0}}, rq_d};

always @(posedge clk)
    if (!on)
        trk_st <= 2'd0;
    else begin
        if (trk_pick) begin
            trk_st    <= 2'd1;
            trk_seq   <= f_seq;
            trk_start <= f_fw;
            trk_pg    <= f_wlo && f_whi;
            trk_sum   <= 0;
            trk_nreq  <= 0;
            trk_short <= 1'b0;
        end
        if ((trk_st == 2'd1 || trk_pick) && hb_end && hb_nz_n) begin
            trk_st    <= 2'd2;
            trk_words <= hb_words_n;
            trk_map   <= hb_map_n;
            trk_zs    <= hb_zs;
            trk_full  <= hb_full_n;
            trk_noop  <= trk_sum == hb_words_n;
        end
        // retired once the host confirmed it (USB: notified): nothing
        // left to check, and the sequence counters may wrap later
        if (trk_st == 2'd2 && (USB != 0 ? (scf_hs || ipc_hs) && f_nt == trk_seq
                                         : cnf_hs && f_cf == trk_seq))
            trk_st <= 2'd3;
        if (tcq_hs && rq_trk) begin
            trk_sum  <= trk_sum + rq_len;
            trk_nreq <= trk_nreq + 1'b1;
            if (rq_len != f_m)
                trk_short <= 1'b1;
        end
    end

////////////////////////////////////////////////////////////////////////////
// H: refinement map (FV_PROBES). The p_* wires are left undriven here and
// connected to DUT internals by the .sby script after flatten. The harness
// keeps a queue of the DMA buffers that are complete but not yet closed by
// the DMA (xfred), and relates every DUT register and RAM slot in use to
// the harness model. These are asserts (group H, proven on its own) or
// assumptions for the other groups (AS_H).
`ifdef FV_PROBES
localparam integer FZW = TBW - DB + 1;          // [TBUFFER_WIDTH:DATA_BITS]
localparam integer BSW = FZW + 1;               // buf_stats slot
localparam integer BBW = 1 + 24 + 32;           // bursts_b_stats slot
localparam integer QD  = CAP + 1;               // buffers complete, not closed

wire [BSW-1:0] p_bs0, p_bs1, p_bs2, p_bs3, p_bs4, p_bs5, p_bs6, p_bs7,
               p_bs8, p_bs9, p_bs10, p_bs11, p_bs12, p_bs13, p_bs14, p_bs15,
               p_bs16, p_bs17, p_bs18, p_bs19, p_bs20, p_bs21, p_bs22, p_bs23,
               p_bs24, p_bs25, p_bs26, p_bs27, p_bs28, p_bs29, p_bs30, p_bs31;
wire [BBW-1:0] p_bb0, p_bb1, p_bb2, p_bb3, p_bb4, p_bb5, p_bb6, p_bb7,
               p_bb8, p_bb9, p_bb10, p_bb11, p_bb12, p_bb13, p_bb14, p_bb15,
               p_bb16, p_bb17, p_bb18, p_bb19, p_bb20, p_bb21, p_bb22, p_bb23,
               p_bb24, p_bb25, p_bb26, p_bb27, p_bb28, p_bb29, p_bb30, p_bb31,
               p_bb32, p_bb33, p_bb34, p_bb35, p_bb36, p_bb37, p_bb38, p_bb39,
               p_bb40, p_bb41, p_bb42, p_bb43, p_bb44, p_bb45, p_bb46, p_bb47,
               p_bb48, p_bb49, p_bb50, p_bb51, p_bb52, p_bb53, p_bb54, p_bb55,
               p_bb56, p_bb57, p_bb58, p_bb59, p_bb60, p_bb61, p_bb62, p_bb63;
wire [19:0]    p_ad0, p_ad1, p_ad2, p_ad3, p_ad4, p_ad5, p_ad6, p_ad7,
               p_ad8, p_ad9, p_ad10, p_ad11, p_ad12, p_ad13, p_ad14, p_ad15,
               p_ad16, p_ad17, p_ad18, p_ad19, p_ad20, p_ad21, p_ad22, p_ad23,
               p_ad24, p_ad25, p_ad26, p_ad27, p_ad28, p_ad29, p_ad30, p_ad31;
wire [32*BSW-1:0] p_bs = {p_bs31, p_bs30, p_bs29, p_bs28, p_bs27, p_bs26, p_bs25, p_bs24, p_bs23, p_bs22, p_bs21, p_bs20, p_bs19, p_bs18, p_bs17, p_bs16, p_bs15, p_bs14, p_bs13, p_bs12, p_bs11, p_bs10, p_bs9, p_bs8, p_bs7, p_bs6, p_bs5, p_bs4, p_bs3, p_bs2, p_bs1, p_bs0};
wire [64*BBW-1:0] p_bb = {p_bb63, p_bb62, p_bb61, p_bb60, p_bb59, p_bb58, p_bb57, p_bb56, p_bb55, p_bb54, p_bb53, p_bb52, p_bb51, p_bb50, p_bb49, p_bb48, p_bb47, p_bb46, p_bb45, p_bb44, p_bb43, p_bb42, p_bb41, p_bb40, p_bb39, p_bb38, p_bb37, p_bb36, p_bb35, p_bb34, p_bb33, p_bb32, p_bb31, p_bb30, p_bb29, p_bb28, p_bb27, p_bb26, p_bb25, p_bb24, p_bb23, p_bb22, p_bb21, p_bb20, p_bb19, p_bb18, p_bb17, p_bb16, p_bb15, p_bb14, p_bb13, p_bb12, p_bb11, p_bb10, p_bb9, p_bb8, p_bb7, p_bb6, p_bb5, p_bb4, p_bb3, p_bb2, p_bb1, p_bb0};
wire [32*20-1:0]  p_ad = {p_ad31, p_ad30, p_ad29, p_ad28, p_ad27, p_ad26, p_ad25, p_ad24, p_ad23, p_ad22, p_ad21, p_ad20, p_ad19, p_ad18, p_ad17, p_ad16, p_ad15, p_ad14, p_ad13, p_ad12, p_ad11, p_ad10, p_ad9, p_ad8, p_ad7, p_ad6, p_ad5, p_ad4, p_ad3, p_ad2, p_ad1, p_ad0};

wire           p_reset, p_next_buf, p_tbe, p_busy, p_dummy, p_dma_done;
wire           p_trans_last, p_noop, p_zbufn, p_complete;
wire           p_fill_p, p_skip_p, p_ml_p;
wire [FZW-1:0] p_req_sent, p_dt, p_freed, p_cur_filled, p_cur_rem;
wire [5:0]     p_req_len;
wire [4:0]     p_rem, p_cfg_bz;
wire [31:0]    p_status;
wire [23:0]    p_skipped;
wire [2:0]     p_outst;
wire [NW-1:0]  p_cfg_wz;
wire [TBW-13:0] p_cfg_lim;

`define FV_H(c) begin if (CK_H) assert(c); else if (AS_H) assume(c); end

// Queue of complete DMA buffers not yet closed (words, filled bursts)
reg  [QD*CW-1:0] q_w;
reg  [QD*8-1:0]  q_b;
reg  [5:0]       q_cnt;
reg  [CW-1:0]    x_start;        // words before the head buffer (xfred)
reg  [CW-1:0]    x_bstart;       // filled bursts before the head buffer
reg  [SW-1:0]    f_xf;           // buffers closed (dbno_xfred)
reg  [SW-1:0]    f_tbe;          // transfer_buf_end events
reg              f_reset_m;      // full_buffer_filled_z_reset model
reg              f_wr_q = 1'b0;  // s_al write in the previous cycle
always @(posedge clk) f_wr_q <= s_al_wvalid;
reg  [CW-1:0]    x_pstart;       // words before the last closed buffer
wire [SW-1:0]    f_ret = (USB != 0) ? f_nt : f_cf;   // buffers given back
wire [SW-1:0]    d_nt  = f_nt  - f_cf;
wire [SW-1:0]    d_int = f_int - f_cf;
wire [SW-1:0]    d_tbe = f_tbe - f_cf;
wire [SW-1:0]    d_xf  = f_xf  - f_cf;

wire       q_pop   = on && p_next_buf;
wire       q_push  = hb_end && hb_nz_n;
wire [5:0] q_cnt_p = q_cnt - q_pop;
integer qi;

always @(posedge clk) begin
    f_reset_m <= !on || q_push;
    if (!on) begin
        q_cnt <= 0; x_start <= 0; x_bstart <= 0; x_pstart <= 0;
        f_xf <= 0; f_tbe <= 0;
    end else begin
        if (q_pop) begin
            q_w      <= q_w >> CW;
            q_b      <= q_b >> 8;
            x_start  <= x_start  + q_w[CW-1:0];
            x_pstart <= x_start;
            x_bstart <= x_bstart + q_b[7:0];
            f_xf     <= f_xf + 1'b1;
        end
        if (q_push)
            for (qi = 0; qi < QD; qi = qi + 1)
                if (qi == q_cnt_p) begin
                    q_w[qi*CW +: CW] <= hb_words_n;
                    q_b[qi*8 +: 8]   <= {2'b00, hb_nb_n};
                end
        q_cnt <= q_cnt_p + q_push;
        if (p_tbe)
            f_tbe <= f_tbe + 1'b1;
    end
end

// Sums over the queue
reg [CW-1:0] q_wsum, q_bsum;
always @(*) begin
    q_wsum = 0;
    q_bsum = 0;
    for (qi = 0; qi < QD; qi = qi + 1)
        if (qi < q_cnt) begin
            q_wsum = q_wsum + q_w[qi*CW +: CW];
            q_bsum = q_bsum + q_b[qi*8 +: 8];
        end
end

wire [CW-1:0]  q_w0    = q_w[CW-1:0];
wire [CW-1:0]  q_b0    = {{(CW-8){1'b0}}, q_b[7:0]};
wire [CW-1:0]  hd_off  = f_rq - x_start;                 // words requested in head
wire [CW-1:0]  f_repb  = hb_words + f_mlw;                // reported, in-progress buffer
wire [BSW-1:0] bs_ip   = p_bs[f_seq[4:0]*BSW +: BSW];     // in-progress slot
wire [FZW-1:0] ip_wf   = bs_ip[FZW-1:0] + 1'b1;
wire [CW-1:0]  ip_w    = {{(CW-FZW){1'b0}}, ip_wf};       // its words
wire [CW-1:0]  hd_w    = (q_cnt != 0) ? q_w0 : ip_w;      // head words seen by the DUT
wire [3:0]     pend_ml = (fe_ml_t != q_ml) + (fe_sml != fe_ml_t);
// fills the DMA has seen (the FE toggle reaches it a cycle later)
wire [CW-1:0]  f_vfills = f_fills - (fe_fill_t != q_fill);
wire [CW-1:0]  ml_k    = (fe_mcnt >> f_ml2) << f_ml2;
wire [SW-1:0]  trk_rel = trk_seq - f_xf;                  // trk position in queue
wire [CW-1:0]  rq_end  = hd_off + rq_len;
wire [BBW-1:0] bb_trk  = p_bb[trk_seq[5:0]*BBW +: BBW];
wire [19:0]    ad_trk  = p_ad[fv_slot*20 +: 20];
wire [CW-1:0]  trk_d   = f_rq - trk_start;
wire [CW-1:0]  trk_dist = f_fw - trk_start;               // words since trk start
wire [CW-1:0]  trk_xd   = x_start - trk_start;            // ... up to the head
wire [CW-1:0]  trk_ncl  = {{(CW-SW){1'b0}}, f_xf - trk_seq}; // buffers closed since
wire [CW-1:0]  trk_rq  = sneg(trk_d) ? {CW{1'b0}} :
                         (trk_st == 2'd2 && !sneg(trk_d - trk_words)) ? trk_words : trk_d;

// Words before the tracked buffer, when it is in the queue
reg [CW-1:0] trk_qoff;
always @(*) begin
    trk_qoff = 0;
    for (qi = 0; qi < QD; qi = qi + 1)
        if (qi < trk_rel)
            trk_qoff = trk_qoff + q_w[qi*CW +: CW];
end

genvar gi;
generate
if (CK_H || AS_H) begin: g_h
    always @(*)
        if (f_chk && on) begin
            // FE model
            `FV_H(fe_widx < f_n);
            `FV_H(fe_mcnt == ((fe_widx != 0 && !fe_bskip) ? fe_widx : 0));
            `FV_H(ev_brst || f_mlw + ({{(CW-4){1'b0}}, pend_ml} << f_ml2) == ml_k);
            `FV_H(pend_ml <= 1);
            `FV_H(f_occ <= CAP);
            `FV_H(fe_widx == 0 || fe_bskip || f_occ < CAP);   // room reserved
            `FV_H(f_fw == f_vfills * f_n);
            `FV_H(f_rel == f_rels * f_n);
            // bsig_to_burstbuffer
            `FV_H(hb_cnt <= fv_bz && p_rem == fv_bz - hb_cnt[4:0]);
            `FV_H(p_zbufn == hb_nz && p_complete == hb_full);
            `FV_H(p_status == hb_map && p_skipped == hb_zs);
            `FV_H(p_cur_filled == f_repb[FZW-1:0] - 1'b1);
            `FV_H(p_cur_rem == f_n[FZW-1:0] - 1'b1 - f_mlw[FZW-1:0]);
            `FV_H(hb_nz == (hb_nb != 0) && hb_words == hb_nb * f_n && hb_nb <= hb_cnt);
            `FV_H(f_mlw < f_n);
            `FV_H(f_w1 && f_w2 && f_w7);
            // buffer counters
            `FV_H(st_inr == f_seq[5:0] && st_xf == f_xf[5:0]);
            `FV_H(st_nt == f_nt[5:0] && st_cnf == f_cf[5:0]);
            `FV_H({2'b00, q_cnt} == f_seq - f_xf && q_cnt <= QD);
            `FV_H(p_reset == f_reset_m);
            `FV_H(f_fw == x_start + q_wsum + hb_words);
            `FV_H(f_vfills == x_bstart + q_bsum + hb_nb);
            `FV_H(x_start == x_bstart * f_n);
            if (USB == 0)
                `FV_H(d_nt <= d_int && d_int <= d_tbe && d_tbe <= d_xf && d_xf <= 8'd32);
            `FV_H(((f_seq - f_nt) & 8'hff) <= QD + 32);
            // requests
            `FV_H(!sneg(hd_off) && (q_cnt == 0 && p_reset || !sneg(hd_w - hd_off)));
            `FV_H(p_reset || !sneg(f_repb - ip_w));
            `FV_H(!sneg(x_start - x_pstart) && x_start - x_pstart <= f_bufw[CW-1:0]);
            `FV_H(hb_words <= f_bufw[CW-1:0]);
            `FV_H(!(f_pend && p_trans_last) || !sneg(f_rq - f_plen - x_pstart));
            `FV_H(p_req_sent == hd_off[FZW-1:0]);
            `FV_H(m_tcq_laddr == f_rq[NW-1:0]);
            `FV_H(f_cmp == f_rq - (f_pend ? f_plen : {CW{1'b0}}));
            `FV_H(!f_pend || {{(CW-6){1'b0}}, p_req_len} + 1'b1 == f_plen);
            `FV_H(p_dt == f_cmp[FZW-1:0]);
            `FV_H(p_freed == f_rel[FZW-1:0] + (fifo_burst_release ? f_n[FZW-1:0] : {FZW{1'b0}}));
            `FV_H(!sneg(f_cmp - f_rel - (fifo_burst_release ? f_n : {CW{1'b0}})));
            `FV_H(!sneg(x_bstart + q_b0 - f_rels) || q_cnt == 0);
            `FV_H(!sneg(x_bstart + {{(CW-6){1'b0}}, hb_nb} - f_rels) || q_cnt != 0);
            `FV_H(!sneg(x_start + hd_w - f_rq) || q_cnt == 0 && p_reset);
            // complete buffers behind the head hold unreleased bursts; the
            // head too unless all its words were sent (noop pending)
            `FV_H(q_cnt == 0 || f_vfills - f_rels + (f_rels == x_bstart + q_b0) >= q_cnt + hb_nz);
            `FV_H(p_busy == (m_tcq_valid || f_pend || p_noop));
            if (m_tcq_valid) begin
                `FV_H(!f_pend && !p_noop && !p_dma_done);
                `FV_H(p_req_len == {{(6-(9-DB)){1'b0}}, m_tcq_length});
                `FV_H(rq_len <= f_m && (q_cnt == 0 && p_reset || !sneg(hd_w - rq_end)));
                `FV_H(p_trans_last || rq_len == f_m);
                `FV_H(!p_trans_last || q_cnt != 0 && rq_end == q_w0);
                `FV_H(m_tcq_raddr[11:DB] == hd_off[FL-1:0]);
                `FV_H(((f_xf - f_cf) & 8'hff) < 8'd32);
            end else begin
                `FV_H(p_noop || p_trans_last == (hd_off == 0));
                if (hd_off != 0)
                    `FV_H(m_tcq_raddr[11:DB] == hd_off[FL-1:0]);
            end
            `FV_H(!p_noop || q_cnt != 0 && hd_off == q_w0 && p_trans_last && !f_pend);
            // interrupts
            `FV_H(f_tbe == f_xf - (f_pend && p_trans_last));
            `FV_H(p_outst == f_tbe[2:0] - f_int[2:0] && ((f_tbe - f_int) & 8'hff) <= 5);
            `FV_H(!int_valid || p_outst != 0);
            // a request (or noop) is issued with < 4 interrupts owed, + 1
            // if a completion adds one in the same cycle: at most 5 owed
            `FV_H(((f_xf - f_int) & 8'hff) <= 5);
            `FV_H(!(m_tcq_valid || p_noop) || ((f_xf - f_int) & 8'hff) <= 4);
            // tracked buffer
            if (trk_st == 2'd1) begin
                `FV_H(trk_seq == f_seq && trk_start == f_fw - hb_words);
            end
            if (trk_st == 2'd2) begin
                `FV_H(trk_seq != f_seq);
                `FV_H(trk_words >= f_n && trk_words <= f_bufw[CW-1:0] &&
                      !sneg(f_fw - trk_start - trk_words));
                if (((f_seq - trk_seq) & 8'hff) <= 8'd63)
                    `FV_H(bb_trk == {trk_full, trk_zs, trk_map});
            end
            if (trk_on) begin
                `FV_H(trk_seq[4:0] == fv_slot);
                `FV_H(!sneg(trk_dist));
                // window: confirmed (USB: notified) <= trk_seq <= f_seq
                `FV_H(((f_seq - trk_seq) & 8'hff) <= QD + 33);
                `FV_H(((trk_seq - f_ret) & 8'hff) <= ((f_seq - f_ret) & 8'hff));
                if (trk_rel == 0)
                    `FV_H(trk_start == x_start);
                if (trk_rel != 0 && trk_rel <= {2'b00, q_cnt})
                    `FV_H(trk_start == x_start + trk_qoff);
                if (trk_rel < {2'b00, q_cnt})
                    `FV_H(q_w[trk_rel*CW +: CW] == trk_words);
                if (trk_rel > {2'b00, q_cnt}) begin  // closed: behind the head
                    `FV_H(trk_st == 2'd2 && !sneg(x_start - trk_start - trk_words));
                    // at most one full buffer per closed buffer since trk
                    `FV_H(trk_xd <= trk_ncl * f_bufw[CW-1:0]);
                    if (trk_seq == f_xf - 1'b1) begin
                        `FV_H(trk_start == x_pstart && trk_start + trk_words == x_start);
                    end else begin
                        `FV_H(!sneg(x_pstart - trk_start - trk_words));
                    end
                end
                `FV_H(trk_sum == trk_rq);
                `FV_H(trk_nreq == (trk_sum + f_m - 1'b1) >> f_ml2);
                `FV_H(!trk_short || trk_st == 2'd2 && trk_sum == trk_words);
                `FV_H(trk_short == ((trk_sum & (f_m - 1'b1)) != 0));
                if (trk_pg)
                    `FV_H(ad_trk == fv_page[31:12]);
                if (trk_pg && trk_rel == 0 && (m_tcq_valid || hd_off != 0))
                    `FV_H(m_tcq_raddr == rq_raddr);
            end
        end
    // harness bookkeeping
    always @(*) begin
        `FV_H(f_rc != 2'd3 || f_chk0);
        `FV_H(!f_chk || f_rc == 2'd3);
        `FV_H(!on || f_chk);                // start needs 3 writes + 3 off cycles
        `FV_H(f_rc != 2'd2 || !rx_dmaactive);
    end
    // always (after reset)
    always @(*)
        if (f_chk) begin
            `FV_H(!p_dummy);
            `FV_H(USB != 0 || !inplace_cnf_valid);
            `FV_H(p_fill_p == q_fill && p_skip_p == q_skip && p_ml_p == q_ml);
            `FV_H(!f_w1 || p_cfg_wz == fv_wz);
            `FV_H(!f_w2 || p_cfg_bz == fv_bz);
            `FV_H(!f_w7 || p_cfg_lim == fv_lim);
            `FV_H(!f_wlo || ad_trk == fv_page[31:12]);
            if (STOP == 0 && !on)
                `FV_H(!m_tcq_valid && !f_pend && !p_noop && !int_valid);
        end
    // DMA off for >= 2 cycles: the ~dma_en values (DUT and harness)
    always @(*)
        if (f_chk && !on && f_off >= 2) begin
            `FV_H(st_inr == 0 && st_xf == 0 && st_nt == 0 && st_cnf == 0);
            `FV_H(p_reset && p_dt == 0 && p_freed == 0 && p_req_sent == 0);
            `FV_H(m_tcq_laddr == 0 && !p_busy && !p_noop && !int_valid && p_outst == 0);
            `FV_H(p_cur_filled == {FZW{1'b1}});
            if (!f_wr_q)            // bsig copies the configuration a cycle later
                `FV_H(p_rem == p_cfg_bz && p_cur_rem == {{(FZW-NW){1'b0}}, p_cfg_wz});
            `FV_H(!p_zbufn && p_complete && p_skipped == 0 && p_status == 0);
            `FV_H(fe_widx == 0 && fe_mcnt == 0 && !fe_bskip && !fe_wprev);
            `FV_H(!fe_ml_t && !fe_fill_t && !fe_skip_t && !q_ml && !q_fill && !q_skip);
            `FV_H(f_fills == 0 && f_rels == 0 && f_seq == 0 && f_fw == 0 && f_mlw == 0);
            `FV_H(hb_cnt == 0 && hb_map == 0 && !hb_nz && hb_full && hb_zs == 0);
            `FV_H(hb_words == 0 && hb_nb == 0 && trk_st == 0 && q_cnt == 0);
            `FV_H(x_start == 0 && x_bstart == 0 && x_pstart == 0 && f_xf == 0 && f_tbe == 0);
            `FV_H(f_rq == 0 && f_cmp == 0 && f_rel == 0 && f_int == 0 && f_nt == 0 && f_cf == 0);
            `FV_H(f_reset_m);
        end
    // queue slots in buf_stats
    for (gi = 0; gi < QD; gi = gi + 1) begin: g_q
        wire [4:0]     sidx = f_xf[4:0] + gi;          // mod 32
        wire [BSW-1:0] slot = p_bs[sidx * BSW +: BSW];
        wire [CW-1:0]  qw   = q_w[gi*CW +: CW];
        always @(*)
            if (f_chk && on && gi < q_cnt) begin
                `FV_H(slot == {1'b1, qw[FZW-1:0] - 1'b1});
                `FV_H(qw == q_b[gi*8 +: 8] * f_n && q_b[gi*8 +: 8] != 0 &&
                      q_b[gi*8 +: 8] <= {2'b00, fv_bz} + 1'b1);
            end
    end
    always @(*)
        if (f_chk && on && !p_reset)
            `FV_H(!bs_ip[FZW]);
end
endgenerate
`endif

////////////////////////////////////////////////////////////////////////////
// A: AXI-S
generate if (CK_A) begin: g_ck_a
    always @(posedge clk)
        if (f_chk) begin
            if ($past(m_tcq_valid && !m_tcq_ready)) begin
                assert(m_tcq_valid);
                assert(m_tcq_laddr  == $past(m_tcq_laddr));
                assert(m_tcq_raddr  == $past(m_tcq_raddr));
                assert(m_tcq_length == $past(m_tcq_length));
                assert(m_tcq_tag    == $past(m_tcq_tag));
            end
            if ($past(int_valid && !int_ready))
                assert(int_valid);
            if ($past(inplace_cnf_valid && !inplace_cnf_ready))
                assert(inplace_cnf_valid);
            if (!$past(m_tcq_valid) && m_tcq_valid)
                assert($past(on));
        end

    always @(*)
        if (f_rc == 2'd2)               // first cycle after reset
            assert(!m_tcq_valid && !int_valid);

    // STOP = 1: a stopped DMA has nothing in flight on m_tcq (no request
    // presented, no completion to come into the next session) and no
    // notification pending
    if (STOP != 0) begin: g_stop
        always @(*)
            if (f_chk && !rx_dmaactive)
                assert(!m_tcq_valid && !f_pend && !int_valid && !inplace_cnf_valid);
    end

    // The DMA goes active only for a start that no later stop cancelled
    // (start is latched until the FE reset is acknowledged)
    always @(posedge clk)
        if (f_chk && on && !f_on_q)
            assert($past(f_startq) && !$past(ctl_stop));

    // The FE and the DMA agree on the session: the DMA starts only with the
    // FE burst logic in its reset state and its toggles at 0 on the DMA
    // side, and the FE is not reset under a running DMA once it has made
    // progress (otherwise FIFO pointers / burst events go out of step).
    always @(*)
        if (f_chk) begin
            if (on && !f_on_q)
                assert(fe_init && !fe_skip_t && !fe_fill_t && !fe_ml_t &&
                       !q_skip && !q_fill && !q_ml);
            if (on && fe_t && fe_crst)
                assert(fe_init);
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// B: request shape
wire [FL:0] rq_pg_end = {1'b0, m_tcq_raddr[11:DB]} + rq_len[FL:0];

generate if (CK_B) begin: g_ck_b
    always @(*)
        if (f_chk && on && m_tcq_valid) begin
            assert(rq_len <= f_m);
            assert(rq_len[CW-1:FL+1] == 0 && rq_pg_end <= (1 << FL));
            assert(m_tcq_laddr == f_rq[NW-1:0]);
            assert(!sneg(f_rep - (f_rq + rq_len)));
            assert(!f_pend);
            if (USB == 0)
                assert(((st_xf - f_cf[5:0]) & 6'h3f) < 6'd32);
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// C: tracked buffer requests
generate if (CK_C) begin: g_ck_c
    always @(*)
        if (f_chk && on) begin
            if (tcq_hs && trk_on && rq_before)
                assert(sneg(rq_e) || rq_e == 0);
            if (tcq_hs && rq_trk) begin
                assert(!trk_short);
                if (trk_st == 2'd2)
                    assert(rq_e <= trk_words);
                if (trk_pg)
                    assert(m_tcq_raddr == rq_raddr);
                if (USB == 0)
                    assert(((trk_seq - f_cf) & 8'hff) < 8'd32);
            end
            if (trk_st == 2'd2) begin
                assert(trk_sum <= trk_words);
                if (trk_sum == trk_words)
                    assert(trk_nreq == trk_nexp);
            end
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// D: burst info
generate if (CK_D) begin: g_ck_d
    always @(*)
        if (f_chk && on) begin
            assert(st_inr == f_seq[5:0]);
            assert(st_nt  == f_nt[5:0]);
            assert(st_cnf == f_cf[5:0]);
            if (trk_st == 2'd2 && f_nt == trk_seq) begin
                assert(axis_fburts_data       == trk_map);
                assert(axis_fbuffs_data[23:0] == trk_zs);
                assert(axis_fbuffs_data[31]   == trk_full);
            end
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// E: release and interrupts
// a whole burst transferred and not released, and no release pulse
reg [1:0] rel_wait;
always @(posedge clk)
    if (!on || sneg(f_cmp - f_rel - f_n) || fifo_burst_release)
        rel_wait <= 0;
    else if (rel_wait != 2'd3)
        rel_wait <= rel_wait + 1'b1;

generate if (CK_E) begin: g_ck_e
    always @(*)
        if (f_chk && on) begin
            assert(!sneg(f_cmp - f_rel));
            assert(rel_wait < 2'd2);
            if (USB != 0)
                assert(!int_valid);
            if (int_valid) begin
                assert(f_int != f_seq);
                if (f_int == trk_seq && trk_on)
                    assert(trk_st == 2'd2 && !sneg(f_cmp - trk_start - trk_words));
            end
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// F: bounds
generate if (CK_F) begin: g_ck_f
    always @(*)
        if (f_chk && on) begin
            assert(((st_inr - st_xf) & 6'h3f) <= 6'd31);
            assert(((f_seq - f_nt) & 8'hff) < 8'd64);
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// G: no deadlock (fair environment)
reg [3:0] w_rdy, w_cv, w_int, w_sc, w_cf, w_ip;
reg [7:0] f_wd;
wire      owed     = (USB != 0) ? f_seq != f_nt : f_seq != f_int;
wire      progress = tcq_hs || m_tcq_cvalid || int_hs || ipc_hs;

always @(posedge clk)
    if (rst) begin
        w_rdy <= 0; w_cv <= 0; w_int <= 0; w_sc <= 0; w_cf <= 0; w_ip <= 0;
        f_wd <= 0;
    end else begin
        w_rdy <= (m_tcq_valid && !m_tcq_ready) ? w_rdy + 1'b1 : 4'd0;
        w_cv  <= (f_pend && !m_tcq_cvalid) ? w_cv + 1'b1 : 4'd0;
        w_int <= (int_valid && !int_ready) ? w_int + 1'b1 : 4'd0;
        w_sc  <= (on && f_nt != f_int && USB == 0 && !stat_cnf_valid) ? w_sc + 1'b1 : 4'd0;
        w_cf  <= (on && f_cf != f_nt && USB == 0 && !axis_confirm_valid) ? w_cf + 1'b1 : 4'd0;
        w_ip  <= (inplace_cnf_valid && !inplace_cnf_ready) ? w_ip + 1'b1 : 4'd0;
        f_wd  <= (!on || !owed || progress) ? 8'd0 : f_wd + 1'b1;
    end

generate if (CK_G) begin: g_ck_g
    always @(*)
        begin
            assume(STOP == 0);
            assume(w_rdy <= D_FAIR && w_cv <= D_FAIR && w_int <= D_FAIR &&
                   w_sc <= D_FAIR && w_cf <= D_FAIR && w_ip <= D_FAIR);
            if (f_chk)
                assert(f_wd < WD_LIMIT);
        end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// Cover
reg f_had, f_s2;    // a request was sent; a later session started (STOP)
always @(posedge clk)
    if (rst) begin
        f_had <= 1'b0;
        f_s2  <= 1'b0;
    end else begin
        if (tcq_hs && on)
            f_had <= 1'b1;
        if (on && !f_on_q && f_had)     // the DMA really restarted
            f_s2 <= 1'b1;
    end

wire trk_done   = trk_st == 2'd2 && trk_sum == trk_words;
wire trk_mixed  = trk_map[31] != trk_map[0] || trk_map[31] != trk_map[16];
// COVER_SET 0: general, 1: a 32-burst buffer (FIX_BZ = 31, 1-word bursts),
// 2: FIFO address wrap and a full 512 B request (small FIFO)
generate
if (COVER_SET == 1) begin: g_cov_b32
    always @(*)
        if (f_chk && on)
            // 32 bursts per buffer, mixed fill / skip, all its words sent,
            // notified (the burst info is checked while f_nt == trk_seq),
            // interrupt delivered
            cover(trk_done && fv_bz == 5'd31 && trk_mixed && f_nt == trk_seq &&
                  f_int != trk_seq);
end
if (COVER_SET == 2) begin: g_cov_wrap
    always @(*)
        if (f_chk && on) begin
            // local address wraps around the FIFO
            cover(tcq_hs && ({1'b0, m_tcq_laddr} + rq_len) > (1 << NW));
            // full-MPS request at MPS 512
            cover(tcq_hs && rq_len == f_m && fv_mps == 2'd2);
        end
end
if (COVER_SET == 0) begin: g_cov
    always @(*)
        if (f_chk && on) begin
            // 1 burst per buffer, transferred and interrupted
            cover(trk_done && fv_bz == 5'd0 && (USB != 0 ? f_nt != trk_seq : f_int != trk_seq) &&
                  trk_seq != 0);
            // all-skipped buffers before the tracked one, notified
            cover(trk_done && trk_zs >= 2 && f_nt == trk_seq);
            // several requests for one buffer
            cover(trk_done && trk_nreq >= 3);
            // request issued before the buffer completed (mlowmrk)
            cover(trk_st == 2'd1 && trk_nreq != 0);
            // all words requested before the buffer completed: closed by a noop
            cover(trk_done && trk_noop && (USB != 0 ? f_nt != trk_seq : f_int != trk_seq));
            // FIFO full forces a skip
            cover(fe_w && fe_first && fe_full && !fe_dskip);
            // full-MPS request at MPS 128 / 256
            cover(tcq_hs && rq_len == f_m && fv_mps == 2'd0);
            cover(tcq_hs && rq_len == f_m && fv_mps == 2'd1);
        end
    if (MPS_MAX >= 3) begin: g_cov_mps3
        always @(*)
            if (f_chk && on)
                cover(tcq_hs && rq_len == f_m && fv_mps == 2'd3);
    end
    if (STOP != 0) begin: g_cov_stop
        // restart, then a transfer in the new session
        always @(*)
            if (f_chk && on)
                cover(f_s2 && tcq_hs);
    end
    if (STOP != 0) begin: g_cov_stop3
        always @(*)
            if (f_chk) begin
                // stop while a request waits for m_tcq_ready
                cover(ctl_stop && m_tcq_valid && !m_tcq_ready);
                // start while the stop is still pending (request in flight)
                cover(ctl_start && rx_dmaactive && (m_tcq_valid || f_pend));
            end
    end
end
endgenerate
`endif

endmodule
