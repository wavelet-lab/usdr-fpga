// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for dma_tx_wrapper (circ_dma_tx_engine + dma_tx_pcie +
// tag_allocator) (SymbiYosys).
//
// DUT configuration: as in usdr_app_generic_us for usdr (app_usdr_pcie):
// old-style host interface (TX_EX_CORE = 0, TIMESTAMP_BITS = 49, no late
// discard), SUPPORT_2CH only, ULTRA_SCALE = 0, DATA_BITS = DB. Scaled down:
// TX RAM 2^RAW bytes (2 KiB by default, 128 KiB in the product) and
// 2^TAGB request tags (8 by default, 32 in the product).
//
// Host (register bus, one write in flight at a time, AXI-S master rules:
// valid and data held until ready), following test_pcie_to_tx_dma_usdr:
//   s_dmacfg      DMA buffer page addresses (waddr 0..31), only while the
//                 DMA is stopped; the 32 KiB buffer limit (waddr 32) is left
//                 at its default
//   axis_control  start ([1:0] = 3, format [4:3]); stop ([1:0] = 0) only
//                 with STOP > 0
//   CNF_L         burst length (axis_cnf_len), BW_MAX words at most
//   CNF_T         timestamp (axis_tm_len) = post the buffer; only while the
//                 DMA runs, after a CNF_L, and (POST_LIM) only while fewer
//                 than 32 buffers are posted and not completed. LEN_FIRST:
//                 after a restart the CNF_L must be written after the start
//                 (as test_pcie_to_tx_dma_usdr does); CNF_L stalls until
//                 dma_tx_pcie finished its reset sweep. LEN_FIRST = 0: CNF_T
//                 may reuse a CNF_L written before the start.
// LUT RAMs start at 0 (FPGA INIT, FV_RAM_INIT0), so the first session may
// write CNF_L before the start and post right after it. Task "stale" leaves
// the circ completion bitmaps arbitrary instead (bits left by a stop).
//   ncfg* / nts*  free (ignored by the old-style core)
// Two register writes are >= REG_GAP cycles apart (a 1DW MWr TLP takes 2
// beats on the 64-bit / 128-bit PCIe core interface).
// cfg_max_req_sz: free constant <= MRRS_MAX. tran_usb_active = 0.
//
// PCIe mover (pcie_rq_rc_al_mem): m_tcq_ready free. Every accepted request
// (MRd) is terminated by exactly one m_tcq_cvalid carrying its tag (the
// mover merges the CplD fragments of one MRd), at any time after the accept
// and in any order: completions of different tags interleave freely and the
// MRds sharing one tag (one burst split by cfg_max_req_sz) complete in any
// order. m_tcq_cvalid / m_tcq_ctag follow AXI-S. MRds of a stopped session
// keep completing while the cores are held in reset (they are drained before
// the restart). EARLY = 0: while the cores run, no completion is presented
// before dma_tx_pcie finished its 2^TAGB cycle reset sweep after start (a
// PCIe round trip, 0.5 .. 1 us, is longer than that): a completion processed
// during the sweep is lost (the sweep has priority on req_completion) and
// its burst never finishes.
//
// Front end (fe_simple_tx): m_descr_ready free. Its read pointer fv_feptr
// (words, with wrap bit) advances by any amount, but never past the data
// described to it; s_fedma_ram_addr = fv_feptr in 256-byte units.
// s_proc_idx_valid only for descriptors already taken. All of it is reset
// while the DMA is stopped (m_fedma_rst = txdma_nactive).
//
// Host and core state differ around a stop (dma_tx_wrapper): active_h is the
// state set by the host (txdma_active); the cores (txdma_run) stop only once
// no MRd is pending at the mover and restart only once every MRd of the
// previous session terminated. The shadow state and most checks follow
// active = active_h && txdma_run && !txdma_stop.
//
// Properties (CHECK bits):
//   1   A  AXI-S: m_tcq valid / laddr / raddr / length / tag held until
//          ready; m_int_valid held; m_descr data held; internal buses
//          circ -> dma_tx_pcie request and the buffer post (bufcmd) held
//   2   AD m_descr_valid held until ready (the RTL comment says it is not)
//   4   B  MRd rules: length <= max read request, no 4 KiB crossing,
//          laddr contiguous (no gap / overlap in the RAM ring), raddr =
//          burst host address + offset, the MRds of a burst cover exactly
//          the burst, burst host address = page of its DMA buffer
//   8   C  RAM ring: no MRd writes past the FE read pointer + RAM size (no
//          overflow of the TX RAM FIFO); descriptors never ahead of the
//          requested data
//   16  D  Completion bookkeeping: dma_tx_pcie reports a burst done exactly
//          at its last completion (all of its MRds issued and terminated),
//          with the right burst tag; a tag is not reused while in use; the
//          tag allocator FIFO never overflows
//   32  E  Tracked MRd (picked non-deterministically): no descriptor covers
//          its RAM words before its completion arrived
//   64  F  Config bus: a buffer post never enters the circular engine while
//          it is held in reset (lost post); a CNF_T accepted while the DMA is
//          started enters both circ buffer FIFOs (request side, completion
//          side) in the cycle it is accepted, and nothing else does; a CNF_T
//          while stopped is taken at once (dropped), never held
//   128 G  Buffer counters: requested - completed <= posted - completed <= 32
//   256 S  Stop: a pending m_tcq request is never withdrawn; after a stop
//          the only MRd accepted is one already pending before it; the cores
//          (re)start with no MRd of an earlier session outstanding (at the
//          mover or in tag_nodelay_fifo)
//
`default_nettype none

module fv_dma_tx_wrapper #(
    parameter DB        = 3,
    parameter RAW       = 11,
    parameter TAGB      = 3,
    parameter MRRS_MAX  = 1,    // cfg_max_req_sz <= MRRS_MAX (0: 128 B, 1: 256 B ...)
    parameter BW_MAX    = 64,   // burst size limit, words
    parameter STOP      = 0,    // 0: no stop; 1: stop only when idle (all posted buffers completed, nothing in flight); 2: any time
    parameter EARLY     = 0,    // 1: completions also during the reset sweep after start
    parameter POST_LIM  = 1,
    parameter REG_GAP   = 2,    // cycles between two register writes (1DW MWr TLP = 2 beats)
    parameter LEN_FIRST = 1,    // CNF_L written after each start before the first CNF_T
    parameter POST_STOPPED = 0, // 1: CNF_T also while the DMA is stopped (dropped, must not hang the bus)
    parameter CHECK     = 511,
    parameter COVER_ON  = 1
) (
    input wire clk
);

localparam TS   = 49;
localparam SW   = RAW - 1;
localparam UB   = 8;                 // USER_BUF_BITS + BURSTS_BITS
localparam WPW  = RAW - DB + 1;      // RAM word pointer, with wrap bit
localparam RAMW = 1 << (RAW - DB);   // RAM size, words
localparam NT   = 1 << TAGB;
localparam OW   = 8;
localparam CW   = 8;
localparam LW   = 12 - DB;           // m_tcq_length width
localparam BCW  = TS + 3 + SW + RAW; // bufcmd width

`define CK(b) ((CHECK & (b)) != 0)

reg f_init = 1'b1;
reg f_pv   = 1'b0;
always @(posedge clk) begin
    f_init <= 1'b0;
    f_pv   <= 1'b1;
end
wire rst = f_init;

////////////////////////////////////////////////////////////////////////////////
// Free inputs
(* anyseq *) wire [7:0]  s_dmacfg_waddr;
(* anyseq *) wire [31:0] s_dmacfg_wdata;
(* anyseq *) wire        s_dmacfg_wvalid;
(* anyseq *) wire [31:0] cnf_len_data, tm_len_data, ncfg0_data, ncfg1_data, ntsh_data, ntsl_data, control_data;
(* anyseq *) wire        cnf_len_valid, tm_len_valid, ncfg0_valid, ncfg1_valid, ntsh_valid, ntsl_valid, control_valid;
(* anyseq *) wire        m_tcq_ready;
(* anyseq *) wire        m_tcq_cvalid;
(* anyseq *) wire [TAGB-1:0] m_tcq_ctag;
(* anyseq *) wire        m_int_ready;
(* anyseq *) wire        m_descr_ready;
(* anyseq *) wire        s_proc_idx_valid;
(* anyseq *) wire [TS-1:0] s_fedma_ts;
(* anyseq *) wire [19:0] fe_late_bursts;
(* anyseq *) wire [7:0]  stat_cpl_nodata;
(* anyseq *) wire        stat_notlp;
(* anyseq *) wire [63:0] usb_fetx_stat;
(* anyseq *) wire [3:0]  stat_ready;
(* anyseq *) wire [WPW-1:0] fe_adv;
(* anyseq *) wire        w_pick, w_which;
(* anyconst *) wire [2:0] cfg_max_req_sz;
(* anyconst *) wire [4:0] fv_bidx;

wire tran_usb_active = 1'b0;

////////////////////////////////////////////////////////////////////////////////
// DUT
wire                  s_dmacfg_wready;
wire                  cnf_len_ready, tm_len_ready, ncfg0_ready, ncfg1_ready, ntsh_ready, ntsl_ready, control_ready;
wire                  m_tcq_valid;
wire [RAW-1:DB]       m_tcq_laddr;
wire [31:DB]          m_tcq_raddr;
wire [11:DB]          m_tcq_length;
wire [TAGB-1:0]       m_tcq_tag;
wire                  m_tcq_cready;
wire                  m_int_valid;
wire                  m_descr_valid;
wire [TS+SW+RAW-DB-1:0] m_descr_data;
wire                  s_proc_idx_ready;
wire [RAW:8]          s_fedma_ram_addr;
wire [1:0]            fe_mute, fe_format;
wire                  fe_swap;
wire                  txdma_nactive, tx_buffprecharged;
wire [31:0]           st_d0, st_d1, st_d2, st_d3;
wire [3:0]            st_v;

dma_tx_wrapper #(
    .TIMESTAMP_BITS(TS),
    .TIMESTAMP_LATE_DISCARD(0),
    .RAM_ADDR_WIDTH(RAW),
    .BUS_ADDR_WIDTH(32),
    .DATA_BITS(DB),
    .REQUEST_LEN_BITS(12),
    .PCIE_TAG_BITS(TAGB),
    .SAMPLES_WIDTH(SW),
    .ULTRA_SCALE(0),
    .STAT_FE_WIDTH(20),
    .SUPPORT_8CH(1'b0),
    .SUPPORT_4CH(1'b0),
    .SUPPORT_2CH(1'b1),
    .STAT_CNTR_WIDTH(8),
    .TX_EX_CORE(1'b0)
) dut (
    .clk(clk),
    .rst(rst),

    .fe_mute(fe_mute),
    .fe_format(fe_format),
    .fe_swap(fe_swap),
    .s_fedma_ts(s_fedma_ts),
    .s_fedma_ram_addr(s_fedma_ram_addr),
    .m_descr_ready(m_descr_ready),
    .m_descr_valid(m_descr_valid),
    .m_descr_data(m_descr_data),
    .s_proc_idx_valid(s_proc_idx_valid),
    .s_proc_idx_ready(s_proc_idx_ready),
    .fe_late_bursts(fe_late_bursts),

    .s_dmacfg_waddr(s_dmacfg_waddr),
    .s_dmacfg_wdata(s_dmacfg_wdata),
    .s_dmacfg_wvalid(s_dmacfg_wvalid),
    .s_dmacfg_wready(s_dmacfg_wready),

    .m_tcq_valid(m_tcq_valid),
    .m_tcq_ready(m_tcq_ready),
    .m_tcq_laddr(m_tcq_laddr),
    .m_tcq_raddr(m_tcq_raddr),
    .m_tcq_length(m_tcq_length),
    .m_tcq_tag(m_tcq_tag),
    .m_tcq_cvalid(m_tcq_cvalid),
    .m_tcq_cready(m_tcq_cready),
    .m_tcq_ctag(m_tcq_ctag),

    .m_int_ready(m_int_ready),
    .m_int_valid(m_int_valid),
    .cfg_max_req_sz(cfg_max_req_sz),

    .axis_cnf_len_data(cnf_len_data),
    .axis_cnf_len_valid(cnf_len_valid),
    .axis_cnf_len_ready(cnf_len_ready),
    .axis_tm_len_data(tm_len_data),
    .axis_tm_len_valid(tm_len_valid),
    .axis_tm_len_ready(tm_len_ready),
    .axis_ncfg0_data(ncfg0_data),
    .axis_ncfg0_valid(ncfg0_valid),
    .axis_ncfg0_ready(ncfg0_ready),
    .axis_ncfg1_data(ncfg1_data),
    .axis_ncfg1_valid(ncfg1_valid),
    .axis_ncfg1_ready(ncfg1_ready),
    .axis_ntsh_data(ntsh_data),
    .axis_ntsh_valid(ntsh_valid),
    .axis_ntsh_ready(ntsh_ready),
    .axis_ntsl_data(ntsl_data),
    .axis_ntsl_valid(ntsl_valid),
    .axis_ntsl_ready(ntsl_ready),
    .axis_control_data(control_data),
    .axis_control_valid(control_valid),
    .axis_control_ready(control_ready),

    .axis_stat_data(st_d0),
    .axis_stat_valid(st_v[0]),
    .axis_stat_ready(stat_ready[0]),
    .axis_stat_m_data(st_d1),
    .axis_stat_m_valid(st_v[1]),
    .axis_stat_m_ready(stat_ready[1]),
    .axis_stat_ts_data(st_d2),
    .axis_stat_ts_valid(st_v[2]),
    .axis_stat_ts_ready(stat_ready[2]),
    .axis_stat_cpl_data(st_d3),
    .axis_stat_cpl_valid(st_v[3]),
    .axis_stat_cpl_ready(stat_ready[3]),

    .tx_buffprecharged(tx_buffprecharged),
    .txdma_nactive(txdma_nactive),
    .stat_cpl_nodata(stat_cpl_nodata),
    .stat_notlp(stat_notlp),
    .tran_usb_active(tran_usb_active),
    .usb_fetx_stat(usb_fetx_stat)
);

////////////////////////////////////////////////////////////////////////////////
// DUT internals (connected in the .sby script after flatten)
(* keep *) wire            p_tcq_cv, p_tcq_cr;     // tag_nodelay_fifo -> dma_tx_pcie
(* keep *) wire [TAGB-1:0] p_tcq_ct;
(* keep *) wire            p_cdone;                // dma_tx_pcie.completion_done
(* keep *) wire            p_rq_v, p_rq_r;         // circ -> dma_tx_pcie burst request
(* keep *) wire [UB-1:0]   p_rq_tag;
(* keep *) wire [RAW-1:DB] p_rq_len;
(* keep *) wire [31:DB]    p_rq_bus;
(* keep *) wire [RAW:DB]   p_rq_loc;
(* keep *) wire            p_rc_v;                 // dma_tx_pcie -> circ burst done
(* keep *) wire [UB-1:0]   p_rc_tag;
(* keep *) wire [TAGB-1:0] p_free_tag;
(* keep *) wire            p_tf_v, p_tf_r;         // tag allocator free port
(* keep *) wire            p_pcie_rdy, p_circ_rdy; // dma_tx_pcie sweep done, circ out of reset
(* keep *) wire            p_bc_v, p_bc_r;         // buffer post into circ
(* keep *) wire [BCW-1:0]  p_bc_d;
(* keep *) wire            p_dma_rst;              // circ_dma.dma_rst
(* keep *) wire [31:0]     p_stat;                 // m_dma_stat_data
(* keep *) wire            p_fifo_full;            // dma_tx_pcie.fifo_full
(* keep *) wire            p_run;                  // txdma_run: cores out of reset
(* keep *) wire            p_stop;                 // txdma_stop: cores finishing a stopped session
(* keep *) wire            p_wr_free, p_pq_r, p_cq_r, p_crc_v, p_cpl_rst;  // circ post gating
(* keep *) wire            p_pq_v, p_cq_v;         // circ buffer FIFO push valid (ready: p_pq_r / p_cq_r)
(* keep *) wire            p_cbc_v, p_cbc_r;       // buffer post as seen by circ_dma

wire active_h = !txdma_nactive;     // DMA state set by the host
wire active   = active_h && p_run && !p_stop;   // ... and the cores running it
reg  f_actp = 1'b0;
always @(posedge clk) f_actp <= active_h;

////////////////////////////////////////////////////////////////////////////////
// Host / register bus environment
wire [7:0] h_valid = { s_dmacfg_wvalid, cnf_len_valid, tm_len_valid, ncfg0_valid,
                       ncfg1_valid, ntsh_valid, ntsl_valid, control_valid };
wire [7:0] h_ready = { s_dmacfg_wready, cnf_len_ready, tm_len_ready, ncfg0_ready,
                       ncfg1_ready, ntsh_ready, ntsl_ready, control_ready };

reg        fv_lenset = 1'b0;
reg        fv_sess2  = 1'b0;   // the DMA was stopped once (RAMs hold stale data)
reg        fv_bbase_set = 1'b0;
reg [31:12] fv_bbase;

wire [14:0] h_samp = cnf_len_data[29:15];
wire [13:0] h_b14  = (fe_format == 2'd1) ? h_samp[13:0] : h_samp[14:1];
wire [13:0] h_wm1  = h_b14 >> (DB - 3);    // burst words - 1

wire [5:0] st_posted    = p_stat[5:0];
wire [5:0] st_requested = p_stat[13:8];
wire [5:0] st_completed = p_stat[21:16];
wire [5:0] st_aired     = p_stat[29:24];
wire [5:0] st_pc        = st_posted - st_completed;
wire [5:0] st_rc        = st_requested - st_completed;

always @* begin
    assume ($onehot0(h_valid));
    if (s_dmacfg_wvalid) begin
        assume (!active_h);
        assume (s_dmacfg_waddr[5] == 1'b0);
    end
    if (cnf_len_valid) begin
        assume (h_wm1 < BW_MAX);
        assume (h_b14 < (1 << (RAW - 3)));
    end
    if (tm_len_valid) begin
        assume (active_h ? fv_lenset : POST_STOPPED);
        if (POST_LIM)
            assume (st_pc < 6'd32);
    end
    assume (cfg_max_req_sz <= MRRS_MAX);
end

reg [7:0]  h_valid_p, h_ready_p;
reg [31:0] h_data_p [0:7];
always @(posedge clk) begin
    h_valid_p   <= h_valid;
    h_ready_p   <= h_ready;
    h_data_p[0] <= control_data;
    h_data_p[1] <= ntsl_data;
    h_data_p[2] <= ntsh_data;
    h_data_p[3] <= ncfg1_data;
    h_data_p[4] <= ncfg0_data;
    h_data_p[5] <= tm_len_data;
    h_data_p[6] <= cnf_len_data;
    h_data_p[7] <= s_dmacfg_wdata;
end
reg [7:0] h_waddr_p;
always @(posedge clk) h_waddr_p <= s_dmacfg_waddr;

// AXI-S master rules on the host side (valid + data held until ready)
always @* if (f_pv) begin
    if (h_valid_p[0] && !h_ready_p[0]) assume (control_valid && control_data == h_data_p[0]);
    if (h_valid_p[1] && !h_ready_p[1]) assume (ntsl_valid    && ntsl_data    == h_data_p[1]);
    if (h_valid_p[2] && !h_ready_p[2]) assume (ntsh_valid    && ntsh_data    == h_data_p[2]);
    if (h_valid_p[3] && !h_ready_p[3]) assume (ncfg1_valid   && ncfg1_data   == h_data_p[3]);
    if (h_valid_p[4] && !h_ready_p[4]) assume (ncfg0_valid   && ncfg0_data   == h_data_p[4]);
    if (h_valid_p[5] && !h_ready_p[5]) assume (tm_len_valid  && tm_len_data  == h_data_p[5]);
    if (h_valid_p[6] && !h_ready_p[6]) assume (cnf_len_valid && cnf_len_data == h_data_p[6]);
    if (h_valid_p[7] && !h_ready_p[7]) assume (s_dmacfg_wvalid && s_dmacfg_wdata == h_data_p[7] && s_dmacfg_waddr == h_waddr_p);
end

reg [3:0] f_hgap = 4'hf;   // cycles since the last register write
wire      h_hs   = |(h_valid & h_ready);
always @(posedge clk)
    f_hgap <= h_hs ? 4'd1 : (f_hgap == 4'hf) ? f_hgap : f_hgap + 1'b1;
always @* if (|h_valid && !(|(h_valid_p & ~h_ready_p)))
    assume (f_hgap >= REG_GAP);

always @(posedge clk) begin
    if (f_pv && f_actp && !active_h)
        fv_sess2 <= 1'b1;
    if (cnf_len_valid && cnf_len_ready && (active_h || !fv_sess2 || !LEN_FIRST))
        fv_lenset <= 1'b1;
    else if (f_pv && f_actp && !active_h && LEN_FIRST)
        fv_lenset <= 1'b0;
    if (s_dmacfg_wvalid && s_dmacfg_wready && s_dmacfg_waddr[5:0] == {1'b0, fv_bidx}) begin
        fv_bbase_set <= 1'b1;
        fv_bbase     <= s_dmacfg_wdata[31:12];
    end
end

////////////////////////////////////////////////////////////////////////////////
// Mover environment + completion bookkeeping
wire e_mrd  = m_tcq_valid && m_tcq_ready;
wire e_mcpl = m_tcq_cvalid && m_tcq_cready;
wire e_pcpl = p_tcq_cv && p_tcq_cr;
wire e_rq   = p_rq_v && p_rq_r;
wire e_desc = m_descr_valid && m_descr_ready;

reg [NT*OW-1:0] fv_out  = 0;  // per tag: MRds accepted by the mover, not yet terminated
reg [NT*CW-1:0] fv_iss  = 0;  // per tag: MRds issued for the burst holding the tag
reg [NT*CW-1:0] fv_pc   = 0;  // per tag: terminations processed by dma_tx_pcie
reg [NT-1:0]    fv_fin  = 0;  // per tag: last MRd of the burst issued
reg [NT*UB-1:0] fv_utag;      // per tag: burst tag
reg [WPW:0]     fv_rq_off = 0;// words requested of the current burst

reg [OW-1:0] out_ct, out_sum_nz;
reg [CW-1:0] iss_pt, pc_pt, iss_mt, pc_mt;
reg          fin_pt;
reg [UB-1:0] utag_ft;
integer i;
always @* begin
    out_ct = 0; iss_pt = 0; pc_pt = 0; fin_pt = 0; iss_mt = 0; pc_mt = 0; utag_ft = 0;
    out_sum_nz = 0;
    for (i = 0; i < NT; i = i + 1) begin
        if (m_tcq_ctag == i) out_ct  = fv_out[i*OW +: OW];
        if (p_tcq_ct   == i) begin
            iss_pt = fv_iss[i*CW +: CW];
            pc_pt  = fv_pc[i*CW +: CW];
            fin_pt = fv_fin[i];
        end
        if (m_tcq_tag  == i) begin
            iss_mt = fv_iss[i*CW +: CW];
            pc_mt  = fv_pc[i*CW +: CW];
        end
        if (p_free_tag == i) utag_ft = fv_utag[i*UB +: UB];
        if (fv_out[i*OW +: OW] != 0) out_sum_nz = 1;
    end
end
wire fv_idle = (out_sum_nz == 0) && !p_tcq_cv && !m_tcq_cvalid && !m_tcq_valid && st_posted == st_completed;
always @* if (control_valid && active_h && control_data[1:0] == 2'b00) begin
    assume (STOP != 0);
    if (STOP == 1)
        assume (fv_idle);
end

// mover rules
reg f_chold = 1'b0;
reg [TAGB-1:0] f_ctag_p;
always @(posedge clk) begin
    f_chold  <= m_tcq_cvalid && !m_tcq_cready;
    f_ctag_p <= m_tcq_ctag;
end
always @* begin
    if (m_tcq_cvalid) assume (out_ct != 0);
    if (f_chold)      assume (m_tcq_cvalid && m_tcq_ctag == f_ctag_p);
    // (MRds of a stopped session complete at any time: the cores restart
    // only after the last one)
    if (!EARLY && m_tcq_cvalid && !f_chold) assume (p_pcie_rdy && p_circ_rdy || !p_run);
end

wire [LW:0]  mrd_len   = {1'b0, m_tcq_length} + 1'b1;          // words
wire [WPW:0] off_nxt   = fv_rq_off + mrd_len;
wire         mrd_last  = (off_nxt == {1'b0, p_rq_len} + 1'b1);
wire         mrd_first = (fv_rq_off == 0);
wire [2:0]   cfg_d     = (cfg_max_req_sz > 3'd5) ? 3'd5 : cfg_max_req_sz;
wire         exp_done  = fin_pt && (pc_pt + 1'b1 == iss_pt);

reg [CW-1:0] t_iss, t_pc;
reg [OW-1:0] t_out;
reg          t_fin;
integer j;
always @(posedge clk) begin
    for (j = 0; j < NT; j = j + 1) begin
        t_out = fv_out[j*OW +: OW];
        t_iss = fv_iss[j*CW +: CW];
        t_pc  = fv_pc[j*CW +: CW];
        t_fin = fv_fin[j];
        if (e_mrd  && m_tcq_tag  == j) t_out = t_out + 1'b1;
        if (e_mcpl && m_tcq_ctag == j) t_out = t_out - 1'b1;
        if (e_pcpl && p_tcq_ct == j) begin
            if (exp_done) begin
                t_iss = 0; t_pc = 0; t_fin = 1'b0;
            end else begin
                t_pc  = t_pc + 1'b1;
            end
        end
        if (e_mrd && m_tcq_tag == j) begin
            t_iss = t_iss + 1'b1;
            t_fin = t_fin || mrd_last;
            if (mrd_first)
                fv_utag[j*UB +: UB] <= p_rq_tag;
        end
        if (!active) begin
            t_iss = 0; t_pc = 0; t_fin = 1'b0;
        end
        fv_out[j*OW +: OW] <= t_out;
        fv_iss[j*CW +: CW] <= t_iss;
        fv_pc[j*CW +: CW]  <= t_pc;
        fv_fin[j]          <= t_fin;
    end
    if (e_mrd)
        fv_rq_off <= off_nxt;
    if (e_rq || !active)
        fv_rq_off <= 0;
end

////////////////////////////////////////////////////////////////////////////////
// RAM ring + front end model
reg [WPW-1:0] fv_wptr  = 0;   // RAM word pointer of the next MRd
reg [WPW-1:0] fv_dend  = 0;   // end of the data described to the FE
reg [WPW-1:0] fv_feptr = 0;   // FE read pointer
reg [7:0]     fv_dcnt  = 0, fv_pcnt = 0;

wire [WPW-1:0] desc_words = {1'b0, m_descr_data[RAW-DB-1:0]} + 1'b1;
wire [WPW-1:0] dend_nxt   = fv_dend + desc_words;
wire [WPW-1:0] wptr_nxt   = fv_wptr + mrd_len;
wire [WPW-1:0] fe_room    = fv_dend - fv_feptr;
wire [WPW-1:0] ring_use   = wptr_nxt - fv_feptr;

assign s_fedma_ram_addr = fv_feptr[WPW-1:8-DB];

always @* begin
    assume (fe_adv <= fe_room);
    if (s_proc_idx_valid) assume (fv_dcnt != fv_pcnt);
end

always @(posedge clk) begin
    if (!active) begin
        fv_wptr  <= 0;
        fv_dend  <= 0;
        fv_feptr <= 0;
        fv_dcnt  <= 0;
        fv_pcnt  <= 0;
    end else begin
        if (e_mrd)
            fv_wptr <= wptr_nxt;
        if (e_desc) begin
            fv_dend <= dend_nxt;
            fv_dcnt <= fv_dcnt + 1'b1;
        end
        if (s_proc_idx_valid && s_proc_idx_ready)
            fv_pcnt <= fv_pcnt + 1'b1;
        fv_feptr <= fv_feptr + fe_adv;
    end
end

////////////////////////////////////////////////////////////////////////////////
// Tracked MRd
reg            w_arm = 1'b0, w_done = 1'b0;
reg [WPW-1:0]  w_s, w_e;
reg [TAGB-1:0] w_tag;
reg            w_late = 1'b0;   // completed while an older MRd of its tag was still out
always @(posedge clk) begin
    if (!active) begin
        w_arm  <= 1'b0;
        w_done <= 1'b0;
    end else begin
        if (e_mrd && !w_arm && w_pick) begin
            w_arm  <= 1'b1;
            w_done <= 1'b0;
            w_s    <= fv_wptr;
            w_e    <= wptr_nxt;
            w_tag  <= m_tcq_tag;
        end
        if (e_mcpl && w_arm && !w_done && m_tcq_ctag == w_tag && (out_ct == 1 || w_which)) begin
            w_done <= 1'b1;
            w_late <= (out_ct > 1);
        end
    end
end

wire signed [WPW-1:0] d_de_ws = dend_nxt - w_s;
wire signed [WPW-1:0] d_ds_we = fv_dend - w_e;
wire signed [WPW-1:0] d_de_wp = dend_nxt - fv_wptr;

////////////////////////////////////////////////////////////////////////////////
// Past values
reg         p_mtv, p_mtr, p_act, p_intv, p_intr, p_dv, p_dr, p_rqv, p_rqr, p_bcv, p_bcr;
reg [RAW-1:DB] p_mtl;
reg [31:DB] p_mtra;
reg [11:DB] p_mtlen;
reg [TAGB-1:0] p_mtt;
reg [TS+SW+RAW-DB-1:0] p_dd;
reg [UB-1:0]   p_rqt;
reg [RAW-1:DB] p_rql;
reg [31:DB]    p_rqb;
reg [RAW:DB]   p_rqlo;
reg [BCW-1:0]  p_bcd;
always @(posedge clk) begin
    p_mtv <= m_tcq_valid; p_mtr <= m_tcq_ready; p_act <= active;
    p_mtl <= m_tcq_laddr; p_mtra <= m_tcq_raddr; p_mtlen <= m_tcq_length; p_mtt <= m_tcq_tag;
    p_intv <= m_int_valid; p_intr <= m_int_ready;
    p_dv <= m_descr_valid; p_dr <= m_descr_ready; p_dd <= m_descr_data;
    p_rqv <= p_rq_v; p_rqr <= p_rq_r; p_rqt <= p_rq_tag; p_rql <= p_rq_len; p_rqb <= p_rq_bus; p_rqlo <= p_rq_loc;
    p_bcv <= p_bc_v; p_bcr <= p_bc_r; p_bcd <= p_bc_d;
end
wire run2 = f_pv && active && p_act;

////////////////////////////////////////////////////////////////////////////////
// Properties
generate
if (`CK(1)) begin : ck_a
    always @* if (run2) begin
        if (p_mtv && !p_mtr) begin
            assert (m_tcq_valid);
            assert (m_tcq_laddr == p_mtl && m_tcq_raddr == p_mtra && m_tcq_length == p_mtlen && m_tcq_tag == p_mtt);
        end
        if (p_intv && !p_intr && !p_dma_rst)
            assert (m_int_valid);
        if (p_dv && !p_dr && m_descr_valid)
            assert (m_descr_data == p_dd);
        if (p_rqv && !p_rqr) begin
            assert (p_rq_v);
            assert (p_rq_tag == p_rqt && p_rq_len == p_rql && p_rq_bus == p_rqb && p_rq_loc == p_rqlo);
        end
        if (p_bcv && !p_bcr) begin
            assert (p_bc_v);
            // nb_raw_bytes[DB-1:0] is never written (old-style CNF_L): free here
            assert (p_bc_d[BCW-1:DB] == p_bcd[BCW-1:DB]);
        end
    end
end
if (`CK(256)) begin : ck_a_stop
    // across a stop: a pending request is not withdrawn (the 7-series mover
    // already allocated its tag and sent DW0 on s_tcq_valid alone) and no
    // request is accepted while the DMA is stopped (dma_tx_pcie in reset
    // loses track of it, its completion later arrives as a stale tag)
    // f_spend: m_tcq_valid shown while running and pending since
    reg f_spend = 1'b0, p_runp = 1'b0;
    always @(posedge clk) begin
        f_spend <= m_tcq_valid && !m_tcq_ready && (active || f_spend);
        p_runp  <= p_run;
    end
    always @* if (f_pv) begin
        if (p_mtv && !p_mtr)
            assert (m_tcq_valid);
        if (e_mrd && !active)
            assert (f_spend);
        // cores (re)start with no MRd of an earlier session outstanding
        if (p_run && !p_runp)
            assert (out_sum_nz == 0 && !m_tcq_cvalid && !p_tcq_cv);
    end
end
if (`CK(2)) begin : ck_ad
    always @* if (run2 && p_dv && !p_dr)
        assert (m_descr_valid);
end
if (`CK(4)) begin : ck_b
    always @* if (f_pv && active && e_mrd) begin
        assert (mrd_len <= (1 << (cfg_d + 7 - DB)));
        assert ({1'b0, m_tcq_raddr[11:DB]} + mrd_len <= (1 << (12 - DB)));
        assert (m_tcq_laddr == fv_wptr[WPW-2:0]);
        assert (m_tcq_raddr == p_rq_bus + fv_rq_off);
        assert (off_nxt <= {1'b0, p_rq_len} + 1'b1);
        assert (p_rq_v);
    end
    always @* if (f_pv && active && e_rq)
        assert (fv_rq_off == {1'b0, p_rq_len} + 1'b1);
    always @* if (f_pv && active && p_rq_v && fv_bbase_set && p_rq_tag[7:3] == fv_bidx)
        assert (p_rq_bus == {fv_bbase, {(12-DB){1'b0}}});
end
if (`CK(8)) begin : ck_c
    always @* if (f_pv && active && e_mrd)
        assert (ring_use <= RAMW);
    always @* if (f_pv && active && e_desc)
        assert (d_de_wp <= 0);
end
if (`CK(16)) begin : ck_d
    always @* if (f_pv && active) begin
        if (e_pcpl) begin
            assert (pc_pt < iss_pt);
            assert (p_cdone == exp_done);
        end
        if (e_mrd && mrd_first)
            assert (iss_mt == 0 && pc_mt == 0);
        if (p_rc_v)
            assert (p_rc_tag == utag_ft);
        assert (!(p_tf_v && !p_tf_r));
    end
end
if (`CK(32)) begin : ck_e
    always @* if (f_pv && active && e_desc && w_arm && !w_done)
        assert (!(d_de_ws > 0 && d_ds_we < 0));
end
if (`CK(64)) begin : ck_f
    always @* if (f_pv) begin
        // a post reaches circ_dma only through an accepted CNF_T, never in
        // dma_rst; a CNF_T accepted while started reaches circ_dma (only a
        // post while stopped is dropped)
        assert (!(p_cbc_v && p_cbc_r && p_dma_rst));
        assert (!(p_cbc_v && p_cbc_r && !(p_bc_v && p_bc_r)));
        assert (!(p_bc_v && p_bc_r && !(p_cbc_v && p_cbc_r) && active_h));
        assert ((p_pq_v && p_pq_r) == (p_cbc_v && p_cbc_r));
        assert ((p_cq_v && p_cq_r) == (p_cbc_v && p_cbc_r));
        // CNF_T is never held while the DMA is stopped and the cores are down
        // (the register bus would hang: the start is a register write too)
        if (p_bc_v && !active_h && !p_run)
            assert (p_bc_r);
    end
end
if (`CK(128)) begin : ck_g
    always @* if (f_pv && active && !p_dma_rst) begin
        assert (st_rc <= st_pc);
        if (POST_LIM)
            assert (st_pc <= 6'd32);
    end
end
endgenerate

////////////////////////////////////////////////////////////////////////////////
// Covers
reg [3:0] fv_nmrd = 0;   // MRds of the current burst
always @(posedge clk) begin
    if (e_rq || !active) fv_nmrd <= 0;
    else if (e_mrd && fv_nmrd != 4'hf) fv_nmrd <= fv_nmrd + 1'b1;
end
reg fv_wrapped = 1'b0;
always @(posedge clk) if (active && fv_dend[WPW-1]) fv_wrapped <= 1'b1;

generate
if (COVER_ON) begin : covers
    always @* if (f_pv && active) begin
        cover (e_mrd);
        cover (e_rq && fv_nmrd >= 3);                                   // burst split into 3+ MRds
        cover (e_desc);
        cover (w_done && w_late);                                       // MRd terminated before an older one of its tag
        cover (p_rc_v && p_rc_tag[7:3] != st_completed[4:0]);           // later buffer done first
        cover (p_rq_v && !m_tcq_valid && p_fifo_full);                  // RAM ring full stall
        cover (e_desc && fv_wrapped);                                   // RAM ring wrapped
        cover (m_int_valid);
    end
    // CNF_T held back only by the completion RAM write port (bufcmd_wr_free)
    wire wr_stall = p_bc_v && !p_bc_r && p_pq_r && p_cq_r && !p_wr_free && !p_dma_rst && active;
    reg  wr_stall_p = 1'b0;
    always @(posedge clk) wr_stall_p <= wr_stall;
    always @* if (f_pv) begin
        cover (wr_stall && p_crc_v);                 // by an m_rc / skip write
        cover (wr_stall && p_cpl_rst);               // by a buffer-done write
        cover (wr_stall_p && p_bc_v && p_bc_r);      // ... and taken right after
        cover (wr_stall_p && p_bc_v && p_bc_r && fv_wrapped);
    end
    if (POST_STOPPED) begin : cover_post_stopped
        always @* if (f_pv)
            cover (p_bc_v && p_bc_r && !active_h);   // CNF_T while stopped, dropped
    end
    if (STOP != 0) begin : cover_stop
        always @* if (f_pv) begin
            cover (e_mcpl && !p_run);                                  // completion drained while stopped
            cover (e_mrd && !active_h);                                // pending MRd taken after the stop
            cover (e_desc && active && fv_sess2);                      // second session delivers data
        end
    end
end
endgenerate

endmodule
