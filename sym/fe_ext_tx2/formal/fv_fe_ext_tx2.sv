// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for the complete fe_ext_tx2 TX path (SymbiYosys).
//
//   descriptor -> descr pipes/FIFOs -> data_packeter_rb (RAM read requests)
//   RAM (production model: axis_opt_pipeline PIPE_PASSTHROUGH + BRAM)
//   -> rb_data_pipe -> data_unpacker2 -> data_expander -> data_shuffle2
//   -> elastic FIFO -> data_txsync_out -> DAC
//
// The harness plays the driver, as test_fe_ext_tx.v / fetx_conf do: after reset
// it programs the core through the command port with an arbitrary (anyconst)
// configuration - packing mode (task), number of active lanes (FE_CMD_EXPAND,
// 2..RAW_CHANS) and ANY shuffle register values - then pushes descriptors.
// Every descriptor is free: timestamp (timed / "no timestamp" bit), RAM
// address, discard flag and size (any whole number of frames of 2^expand lanes,
// MINW..2^WL RAM words). dac_ready and dac_sync are free, so bursts are
// played, aborted (late) and truncated in the RAM reader in any order.
// m_proc_idx_ready is held high as circ_dma_tx_engine does (free with
// PIDX_FREE=1).
//
// Burst tracking: every stage counts finished bursts (beats with last); the
// harness may pick any non-discard descriptor as the tracked burst (f_pick),
// latches its size / timestamp and checks it wherever it is - by symmetry this
// covers every burst.
//
// Internal links are observed through f_* wires bound to fe_ext_tx2 nets by
// `connect -set` in the .sby script (yosys has no hierarchical references).
//
// Properties
//   A1  AXI-S on every internal link and on the outputs: valid held and payload
//       stable while stalled. Payload = control (last, tag, lbcnt / lccnt,
//       descriptor fields); data bits too in the FV_DATA tasks.
//         descr_time_n, descr_addr_n (pipes), descr_time, descr_addr (FIFOs),
//         m_fifo_ar, rbbuff, unpacker, expander, shuffle stage 0, shuffle,
//         buffer (elastic FIFO), dac, m_proc_idx
//   B1  no lost / duplicated beats: the tracked burst has exactly the expected
//       number of beats at every stage (RAM requests, RAM data, unpacker,
//       expander, shuffle, elastic FIFO), last only on its final beat, the tag
//       of its descriptor on every beat, the descriptor lbcnt on every RAM
//       beat and the expected lccnt on the last unpacked word.
//       Relaxed once data_txsync_out skips (aborts) the tracked burst: the
//       RAM reader may then truncate it.
//   B2  data_txsync_out takes a time descriptor exactly when it starts a burst,
//       only on the first beat of a burst, and it is the descriptor of that
//       burst (pairing of the time and data queues).
//   B3  no DAC gap inside a played burst (DAC ready => data available), else
//       data_txsync_out repeats stale data
//   B4  no proc_idx notification is lost (a burst completes while the previous
//       notification is still pending)
//   B5  configuration registers hold the programmed values when streaming
//   D1  (FV_DATA) any bit of any output lane of any beat of a played burst
//       equals the RAM bit the reference mapping predicts (RAM holds a
//       background bit and the tracked value at the predicted source) (unpacking mode,
//       expansion, shuffle routing from the programmed registers); 12-bit
//       mode: low 4 bits of a lane are zero. Together with B1 every DAC sample
//       of a played burst is the right one: nothing lost, duplicated, reordered
//       or misrouted.
`default_nettype none

module fv_fe_ext_tx2 #(
    parameter integer RAW_CHANS = 4,
    parameter integer MODE      = 0,     // 0 - 16 bit, 1 - 12 bit, 2 - 3x16
    parameter integer ASYNC     = 0,     // fe_ext_tx2 ASYNC_CLK (both clocks = clk)
    parameter integer CMDW      = 3,     // DAC_CMD_WIDTH (burst tag bits)
    parameter integer WL        = 2,     // max RAM words per burst = 2^WL
    parameter integer MINW      = 2,     // min RAM words per burst
    parameter integer MAXOUT    = 0,     // max bursts outstanding (0 - unlimited)
    parameter integer DISCARD   = 1,     // discard descriptors allowed
    parameter integer EXP       = 0,     // FE_CMD_EXPAND fixed to EXP (0 - free)
    parameter integer KFIX      = 0,     // all bursts of one (anyconst) size
    parameter [6:0]   CHK       = 7'h7f, // enabled checks: {D1,B5,B4,B3,B2,B1,A1}
    parameter integer PIDX_FREE = 0,     // m_proc_idx_ready free (else held high,
                                         // as circ_dma_tx_engine does)
    parameter integer ADDR_FREE = 0,     // descriptor RAM address free (else 0; the
                                         // RAM model does not depend on it)
    parameter integer RST_RDY   = 1      // dac_ready high in the first cycle after
                                         // reset (data_txsync_out does not reset
                                         // time_check_trigger / _late)
) (
    input  wire                     clk,
    // descriptor source
    input  wire                     f_dv,
    input  wire                     f_disc,
    input  wire [7:0]               f_k,        // frames in burst
    input  wire [7:0]               f_ts,
    input  wire [15:0]              f_addr,
    input  wire                     f_pick,     // track this descriptor
    // RAM content
    input  wire [16*RAW_CHANS-1:0]  f_rnd,
    // sinks
    input  wire                     dac_ready,
    input  wire                     dac_sync,
    input  wire                     proc_idx_ready
);

localparam integer C    = RAW_CHANS;
localparam integer LC   = $clog2(C);
localparam integer DB   = LC + 1;            // log2(bytes per RAM word)
localparam integer OW   = 16 * C;
localparam integer BW   = 2 * C;             // bytes per RAM word
localparam integer RAW  = DB + WL;           // RAM_ADDR_WIDTH
localparam integer TSW  = 6;                 // TIMESTAMP_BITS (msb - no timestamp)
localparam integer AW   = RAW - DB + 1;      // descriptor RAM address field
localparam integer DAW  = RAW + AW + 1;      // DESCR_ADDR_WIDTH
localparam integer FDW  = TSW + DAW;         // FE_DESCR_WIDTH
localparam integer IDW  = CMDW + DB + 1;     // RAM read id
localparam integer NB   = 5;                 // burst counters
localparam integer BCW  = 8;                 // beat counters
localparam integer L3   = 3 * C / 4;         // 3x16: valid lanes per word
localparam         M12  = (MODE != 0);
localparam         M3   = (MODE == 2);

localparam [7:0] FE_CMD_EXPAND    = 8'h0d;
localparam [7:0] FE_CMD_FMT12     = 8'h0e;
localparam [7:0] FE_CMD_SHUFFLE_0 = 8'h10;

localparam [1:0] ST_IDLE = 2'b00, ST_BURST = 2'b10, ST_SKIP = 2'b11;

// ---------------------------------------------------------------------------
// reset
// ---------------------------------------------------------------------------
reg [1:0] f_rcnt = 2'd0;
always @(posedge clk) if (f_rcnt != 2'd3) f_rcnt <= f_rcnt + 1'b1;
wire rst = (f_rcnt != 2'd3);
reg  f_rst_q = 1'b1;
always @(posedge clk) f_rst_q <= rst;
always @(*) if (RST_RDY && !rst && f_rst_q) assume(dac_ready);

// ---------------------------------------------------------------------------
// configuration (anyconst)
// ---------------------------------------------------------------------------
(* anyconst *) reg [3:0]        f_e;          // FE_CMD_EXPAND: 2^f_e lanes per frame
(* anyconst *) reg [C*LC-1:0]   f_shuffle;    // FE_CMD_SHUFFLE_*

always @(*) begin
    assume(f_e >= 1);                         // COMPLEX_MODE_ONLY
    if (EXP != 0)
        assume(f_e == EXP);
    assume(f_e <= LC);
    if (M3)
        assume(f_e == LC);                    // 3x16: one frame per word
end

// bytes in k frames (frame = 2^f_e lanes; 2 or 1.5 bytes per lane): shift/add
// only, no multiplier in the model
function [15:0] fv_bytes;
    input [7:0] k;
    begin
        fv_bytes = M12 ? (({8'd0, k} + {7'd0, k, 1'b0}) << (f_e - 1)) : ({8'd0, k} << (f_e + 1));
    end
endfunction

// ---------------------------------------------------------------------------
// command sequencer (fetx_conf)
// ---------------------------------------------------------------------------
localparam integer NCMD  = 2 + LC;
localparam [3:0]   CFG_W = ASYNC ? 4'd8 : 4'd0;   // command CDC latency
reg  [3:0]  f_cs;
reg  [3:0]  f_cw;
reg  [31:0] cmd_data;
wire        cmd_valid = !rst && (f_cs < NCMD);
wire        cmd_ready;
wire [3:0]  f_sst = f_cs - 4'd2;

always @(*) begin
    if (f_cs == 0)
        cmd_data = {FE_CMD_FMT12, 22'd0, M3 ? 1'b1 : 1'b0, M12 ? 1'b1 : 1'b0};
    else if (f_cs == 1)
        cmd_data = {FE_CMD_EXPAND, 20'd0, f_e};
    else
        cmd_data = {FE_CMD_SHUFFLE_0 + {4'd0, f_sst}, 24'd0} |
                   ((f_shuffle >> (C * f_sst)) & {C{1'b1}});
end

always @(posedge clk)
    if (rst) begin
        f_cs <= 0;
        f_cw <= 0;
    end else begin
        if (cmd_valid && cmd_ready)
            f_cs <= f_cs + 1'b1;
        if (f_cs == NCMD && f_cw != CFG_W)
            f_cw <= f_cw + 1'b1;
    end

wire f_cfg_done = (f_cs == NCMD) && (f_cw == CFG_W);

// ---------------------------------------------------------------------------
// DUT ports
// ---------------------------------------------------------------------------
reg              d_valid;
reg  [TSW-1:0]   d_ts;
reg  [7:0]       d_k;
reg              d_disc;
reg  [AW-1:0]    d_addr;
wire             s_descr_ready;
wire [15:0]      d_n   = fv_bytes(d_k);                 // bytes
wire [RAW-1:0]   d_c   = d_n - 1'b1;                 // descriptor: bytes - 1
wire [FDW-1:0]   s_descr_data = {d_ts, d_c, d_addr, d_disc};
wire             f_d_hs = d_valid && s_descr_ready;

wire [RAW-1:DB]  araddr;
wire             arvalid;
wire             arready;
wire [IDW-1:0]   arid;
reg  [OW-1:0]    rdata;
wire             rvalid;
wire [IDW-1:0]   rid;
wire             rready;
wire [OW-1:0]    dac_data;
wire             dac_valid;
wire             proc_idx_valid;
wire             f_ar_hs = arvalid && arready;

// ---------------------------------------------------------------------------
// internal nets (bound in the .sby script)
// ---------------------------------------------------------------------------
(* keep *) wire              f_dtn_valid, f_dtn_ready;
(* keep *) wire [TSW-1:0]    f_dtn_data;
(* keep *) wire              f_dan_valid, f_dan_ready;
(* keep *) wire [DAW-1:0]    f_dan_data;
(* keep *) wire              f_dt_valid, f_dt_ready;
(* keep *) wire [TSW-1:0]    f_dt_data;
(* keep *) wire              f_da_valid, f_da_ready;
(* keep *) wire [DAW-1:0]    f_da_data;
(* keep *) wire              f_rb_valid, f_rb_ready, f_rb_last;
(* keep *) wire [CMDW-1:0]   f_rb_tag;
(* keep *) wire [DB-1:0]     f_rb_lb;
(* keep *) wire              f_up_valid, f_up_ready, f_up_last;
(* keep *) wire [CMDW-1:0]   f_up_tag;
(* keep *) wire [LC-1:0]     f_up_lccnt;
(* keep *) wire              f_ex_valid, f_ex_ready, f_ex_last;
(* keep *) wire [CMDW-1:0]   f_ex_tag;
(* keep *) wire              f_s0_valid, f_s0_ready, f_s0_last;
(* keep *) wire [CMDW-1:0]   f_s0_tag;
(* keep *) wire              f_sh_valid, f_sh_ready, f_sh_last;
(* keep *) wire [CMDW-1:0]   f_sh_tag;
(* keep *) wire              f_bf_valid, f_bf_ready, f_bf_last;
(* keep *) wire [CMDW-1:0]   f_bf_tag;
(* keep *) wire [1:0]        f_tx_state;
(* keep *) wire              f_tx_trig;
(* keep *) wire              f_pi_valid, f_pi_ready;
(* keep *) wire [LC-1:0]     f_cfg_expand;
(* keep *) wire              f_cfg_fmt12, f_cfg_fmt16x3;
(* keep *) wire [C*LC-1:0]   f_cfg_shuffle;
`ifdef FV_DATA
(* keep *) wire [OW-1:0]     f_rb_data, f_up_data, f_ex_data, f_s0_data, f_sh_data, f_bf_data;
`define FV_PL(d) d
`else
`define FV_PL(d) 1'b0
`endif

// ---------------------------------------------------------------------------
// burst tracking
// ---------------------------------------------------------------------------
reg  [NB-1:0]    n_d;            // non-discard descriptors accepted
reg              f_picked;
reg  [NB-1:0]    f_tr;           // tracked burst ordinal
reg  [7:0]       f_tr_k;         // frames
reg  [TSW-1:0]   f_tr_ts;

wire [CMDW-1:0]  f_tr_tag = f_tr[CMDW-1:0];
wire [15:0]      f_tr_n   = fv_bytes(f_tr_k);                          // bytes
wire [15:0]      f_tr_c   = f_tr_n - 1'b1;
wire [BCW-1:0]   x_ar     = (f_tr_c >> DB) + 1'b1;                  // RAM words
wire [15:0]      f_tr_s   = {8'd0, f_tr_k} << f_e;                  // samples (lanes)
// unpacked words: 16 - RAM words; 12 - ceil(S / C); 3x16 - frames
wire [BCW-1:0]   x_up     = M3 ? f_tr_k : !M12 ? x_ar : ((f_tr_s + C - 1) >> LC);
wire [BCW-1:0]   x_ex     = f_tr_k;                                 // one beat per frame
wire [DB-1:0]    x_lb     = f_tr_c[DB-1:0];
wire [LC-1:0]    x_lcc    = f_tr_s[LC-1:0] - 1'b1;                  // lanes in last word - 1

always @(posedge clk)
    if (rst) begin
        n_d      <= 0;
        f_picked <= 1'b0;
    end else if (f_d_hs && !d_disc) begin
        n_d <= n_d + 1'b1;
        if (f_pick && !f_picked) begin
            f_picked <= 1'b1;
            f_tr     <= n_d;
            f_tr_k   <= d_k;
            f_tr_ts  <= d_ts;
        end
    end

// per stage: finished bursts, beats of the current burst
// (dn_*: the tracked burst has passed the stage - the wrapping burst counter
//  must not select another burst later)
`define FV_STAGE(name, v, r, l) \
    reg  [NB-1:0]  n_``name; \
    reg  [BCW-1:0] bc_``name; \
    reg            dn_``name; \
    wire           hs_``name  = (v) && (r); \
    wire           cur_``name = f_picked && !dn_``name && (n_``name == f_tr); \
    always @(posedge clk) \
        if (rst) begin \
            n_``name  <= 0; \
            bc_``name <= 0; \
            dn_``name <= 1'b0; \
        end else if (hs_``name) begin \
            bc_``name <= (l) ? {BCW{1'b0}} : bc_``name + 1'b1; \
            if (l) n_``name <= n_``name + 1'b1; \
            if ((l) && cur_``name) dn_``name <= 1'b1; \
        end

`FV_STAGE(ar, arvalid,    arready,    arid[0])
`FV_STAGE(rb, f_rb_valid, f_rb_ready, f_rb_last)
`FV_STAGE(up, f_up_valid, f_up_ready, f_up_last)
`FV_STAGE(ex, f_ex_valid, f_ex_ready, f_ex_last)
`FV_STAGE(s0, f_s0_valid, f_s0_ready, f_s0_last)
`FV_STAGE(sh, f_sh_valid, f_sh_ready, f_sh_last)
`FV_STAGE(bf, f_bf_valid, f_bf_ready, f_bf_last)

// ---------------------------------------------------------------------------
// descriptor source (registered, AXI-S by construction)
// ---------------------------------------------------------------------------
wire [15:0]   f_kn    = fv_bytes(f_k);
(* anyconst *) reg [7:0] f_kc;
always @(*) begin
    if (KFIX)
        assume(f_k == f_kc);
    assume(f_k != 0);
    assume(f_kn >  BW * (MINW - 1));
    assume(f_kn <= (BW << WL));
end

always @(*) if (!PIDX_FREE) assume(proc_idx_ready);

// bursts outstanding: accepted, not yet through the elastic FIFO
wire [NB-1:0] f_outst = n_d - n_bf;
wire          f_room  = (MAXOUT == 0) || (f_outst + 2 <= MAXOUT);

always @(posedge clk)
    if (rst) begin
        d_valid <= 1'b0;
    end else if (!d_valid || s_descr_ready) begin
        d_valid <= f_dv && f_cfg_done && f_room;
        d_ts    <= f_ts[TSW-1:0];
        d_k     <= f_k;
        d_disc  <= DISCARD ? f_disc : 1'b0;
        d_addr  <= ADDR_FREE ? f_addr[AW-1:0] : {AW{1'b0}};
    end

// ---------------------------------------------------------------------------
// DUT + RAM
// ---------------------------------------------------------------------------
fe_ext_tx2 #(
    .TIMESTAMP_BITS(TSW),
    .RAM_ADDR_WIDTH(RAW),
    .RAW_CHANS(C),
    .RAM_CHECK_BIT(DB),
    .FRAME_LENGTH(4),
    .ASYNC_CLK(ASYNC),
    .DAC_CMD_WIDTH(CMDW)
) dut (
    .clk(clk), .rst(rst), .rst_fe(rst),

    .m_proc_idx_valid(proc_idx_valid), .m_proc_idx_ready(proc_idx_ready),

    .s_descr_ready(s_descr_ready), .s_descr_valid(d_valid), .s_descr_data(s_descr_data),

    .m_fedma_clk(clk), .m_fedma_rst(rst), .m_fedma_ts(), .m_fedma_ram_addr(),

    .cfg_mute(2'b00), .cfg_swap(1'b0), .cfg_format(2'b00),
    .sig_underrun(),

    .m_fifo_araddr(araddr), .m_fifo_arvalid(arvalid), .m_fifo_arready(arready), .m_fifo_arid(arid),
    .m_fifo_rdata(rdata), .m_fifo_rvalid(rvalid), .m_fifo_rid(rid), .m_fifo_rready(rready),

    .s_fe_cmd_data(cmd_data), .s_fe_cmd_valid(cmd_valid), .s_fe_cmd_ready(cmd_ready),

    .dac_time(), .dac_data(dac_data), .dac_valid(dac_valid), .dac_frame(),
    .dac_ready(dac_ready), .dac_sync(dac_sync)
);

// RAM read port as in usdr_app_generic_us (tx_ram_p + BRAM, enable = ar handshake)
axis_opt_pipeline #(.WIDTH(IDW), .PIPE_PASSTHROUGH(1'b1)) ram_p (
    .clk(clk), .rst(rst),
    .s_rx_tdata(arid), .s_rx_tvalid(arvalid), .s_rx_tready(arready),
    .m_tx_tdata(rid),  .m_tx_tvalid(rvalid),  .m_tx_tready(rready)
);

// ---------------------------------------------------------------------------
// A1: AXI-S stability
// ---------------------------------------------------------------------------
`define FV_AXIS(name, v, r, p) \
    reg name``_stall; \
    reg [$bits(p)-1:0] name``_q; \
    always @(posedge clk) begin \
        name``_stall <= !rst && (v) && !(r); \
        name``_q     <= (p); \
    end \
    always @(*) if (CHK[0] && !rst && name``_stall) begin \
        assert(v); \
        assert((p) == name``_q); \
    end

`FV_AXIS(f_ax_dtn, f_dtn_valid, f_dtn_ready, f_dtn_data)
`FV_AXIS(f_ax_dan, f_dan_valid, f_dan_ready, f_dan_data)
`FV_AXIS(f_ax_dt,  f_dt_valid,  f_dt_ready,  f_dt_data)
`FV_AXIS(f_ax_da,  f_da_valid,  f_da_ready,  f_da_data)
`FV_AXIS(f_ax_ar,  arvalid,     arready,     ({araddr, arid}))
`FV_AXIS(f_ax_rb,  f_rb_valid,  f_rb_ready,  ({f_rb_last, f_rb_tag, f_rb_lb, `FV_PL(f_rb_data)}))
`FV_AXIS(f_ax_up,  f_up_valid,  f_up_ready,  ({f_up_last, f_up_tag, f_up_lccnt, `FV_PL(f_up_data)}))
`FV_AXIS(f_ax_ex,  f_ex_valid,  f_ex_ready,  ({f_ex_last, f_ex_tag, `FV_PL(f_ex_data)}))
`FV_AXIS(f_ax_s0,  f_s0_valid,  f_s0_ready,  ({f_s0_last, f_s0_tag, `FV_PL(f_s0_data)}))
`FV_AXIS(f_ax_sh,  f_sh_valid,  f_sh_ready,  ({f_sh_last, f_sh_tag, `FV_PL(f_sh_data)}))
`FV_AXIS(f_ax_bf,  f_bf_valid,  f_bf_ready,  ({f_bf_last, f_bf_tag, `FV_PL(f_bf_data)}))
`FV_AXIS(f_ax_dac, dac_valid,   dac_ready,   (`FV_PL(dac_data)))
`FV_AXIS(f_ax_pi,  proc_idx_valid, proc_idx_ready, 1'b0)

// tracked burst skipped (late) by data_txsync_out: the RAM reader may truncate it
reg  f_skip_r;
wire f_skip_now = cur_bf && (f_tx_state == ST_SKIP);
wire f_skip     = f_skip_r || f_skip_now;
always @(posedge clk)
    if (rst)
        f_skip_r <= 1'b0;
    else if (f_skip_now)
        f_skip_r <= 1'b1;

// B1
`define FV_B1(name, l, tag, x) \
    always @(*) if (CHK[1] && !rst && hs_``name && cur_``name && !f_skip) begin \
        assert(bc_``name < (x)); \
        assert((l) == (bc_``name == (x) - 1'b1)); \
        assert((tag) == f_tr_tag); \
    end

`FV_B1(ar, arid[0],   arid[IDW-1 -: CMDW], x_ar)
`FV_B1(rb, f_rb_last, f_rb_tag, x_ar)
`FV_B1(up, f_up_last, f_up_tag, x_up)
`FV_B1(ex, f_ex_last, f_ex_tag, x_ex)
`FV_B1(s0, f_s0_last, f_s0_tag, x_ex)
`FV_B1(sh, f_sh_last, f_sh_tag, x_ex)
`FV_B1(bf, f_bf_last, f_bf_tag, x_ex)

always @(*) if (CHK[1] && !rst && f_picked && !f_skip) begin
    if (hs_ar && cur_ar)
        assert(arid[DB:1] == x_lb);
    if (hs_rb && cur_rb)
        assert(f_rb_lb == x_lb);
    if (hs_up && cur_up && f_up_last)
        assert(f_up_lccnt == x_lcc);
end

// B2: time descriptor taken exactly at a burst start, and it is the burst's own
wire f_dt_hs   = f_dt_valid && f_dt_ready;
wire f_start   = hs_bf && (f_tx_state == ST_IDLE);
always @(*) if (CHK[2] && !rst) begin
    assert(f_dt_hs == f_start);
    if (f_start)
        assert(bc_bf == 0);
    if (f_start && cur_bf)
        assert(f_dt_data == f_tr_ts);
end

// B3: no gap inside a played burst
always @(*) if (CHK[3] && !rst && f_tx_state == ST_BURST && dac_ready)
    assert(f_bf_valid);

// B4: proc_idx notification never overwritten while pending
always @(*) if (CHK[4] && !rst && f_pi_valid && !f_pi_ready)
    assert(!(f_ar_hs && arid[0]));

// B5: configuration took effect before the first descriptor
always @(*) if (CHK[5] && !rst && f_cfg_done) begin
    assert(f_cfg_expand  == f_e[LC-1:0]);
    assert(f_cfg_fmt12   == M12);
    assert(f_cfg_fmt16x3 == M3);
    assert(f_cfg_shuffle == f_shuffle);
end

// ---------------------------------------------------------------------------
// RAM content
// ---------------------------------------------------------------------------
`ifdef FV_DATA
(* anyconst *) reg [BCW-1:0] f_ok;      // output beat in burst
(* anyconst *) reg [LC-1:0]  f_ol;      // output lane
(* anyconst *) reg [3:0]     f_ob;      // bit in lane
(* anyconst *) reg           f_tval;

// shuffle source lane of every output lane, from the programmed registers
//   stage 0  : lane p takes input lane p ^ stage0[p]
//   stage j>0: output pair l/2 takes stage-0 pair (l/2) ^ x, x[j-1] = stage_j[l & ~1]
function [LC-1:0] fv_shuffle_src;
    input [C*LC-1:0] cfg;
    input integer    l;
    integer j, x, p;
    begin
        x = 0;
        for (j = 1; j < LC; j = j + 1)
            if (cfg[C * j + (l & ~1)])
                x = x | (1 << (j - 1));
        p = (((l >> 1) ^ x) << 1) | (l & 1);
        fv_shuffle_src = p ^ (cfg[p] ? 1 : 0);
    end
endfunction

wire [LC-1:0] f_src_l [0:C-1];
genvar gl;
generate
for (gl = 0; gl < C; gl = gl + 1) begin : g_src
    assign f_src_l[gl] = fv_shuffle_src(f_shuffle, gl);
end
endgenerate

wire [LC-1:0]  f_m    = f_src_l[f_ol];                        // expander lane
wire [3:0]     f_spw  = LC - f_e;                             // log2(beats per word)
wire [BCW-1:0] f_u    = f_ok >> f_spw;                        // unpacked word
wire [BCW-1:0] f_st   = f_ok - (f_u << f_spw);                // expander stage
wire [15:0]    f_L    = (f_st << f_e) + f_m;                  // unpacked lane
wire           f_zero = M12 && !M3 && (f_ob < 4);             // 12 bit: zero padding
wire [15:0]    f_pos  = !M12 ? f_u * OW + 16 * f_L + f_ob :
                        M3   ? f_u * 12 * C + 16 * f_L + f_ob :
                               f_u * 12 * C + 12 * f_L + f_ob - 4;
wire [15:0]    f_pw   = f_pos >> (LC + 4);                    // RAM word in burst
wire [LC+3:0]  f_pb   = f_pos[LC+3:0];                        // bit in RAM word
wire           f_pok  = (f_L < (M3 ? L3 : C)) && (f_zero || f_pos < 8 * f_tr_n);
wire [15:0]    f_obit = 16 * f_ol + f_ob;

// RAM content: background bit f_bg everywhere, f_tval at the source of the
// checked output bit. The TX control path never looks at data (unpacker,
// expander, shuffle and txsync decisions are data independent), so every
// output bit is a selected RAM bit or a constant: with f_tval != f_bg any wrong
// selection - lost / duplicated / reordered / misrouted beat or lane, payload
// changed while stalled - shows up at the checked bit; f_bg = 1 checks the
// 12-bit zero padding.
(* anyconst *) reg f_bg;
always @(posedge clk)
    if (f_ar_hs) begin
        rdata <= {OW{f_bg}};
        if (cur_ar && !f_zero && bc_ar == f_pw)
            rdata[f_pb] <= f_tval;
    end

// D1: checked on the DAC output register, the cycle after it was loaded
wire f_play = (f_tx_state == ST_BURST) || (f_tx_state == ST_IDLE && f_tx_trig);
reg  f_chk;
always @(posedge clk)
    f_chk <= !rst && hs_bf && cur_bf && f_play && (bc_bf == f_ok) && f_pok;

always @(*) if (CHK[6] && !rst && f_chk)
    assert(dac_data[f_obit] == (f_zero ? 1'b0 : f_tval));

always @(posedge clk) if (!rst)
    cover(f_chk);
`else
always @(posedge clk)
    if (f_ar_hs)
        rdata <= f_rnd;
`endif

// ---------------------------------------------------------------------------
// covers
// ---------------------------------------------------------------------------
reg [2:0] f_nplay, f_nskip, f_ntrunc;
always @(posedge clk)
    if (rst) begin
        f_nplay  <= 0;
        f_nskip  <= 0;
        f_ntrunc <= 0;
    end else begin
        if (hs_bf && f_bf_last && f_tx_state == ST_BURST && f_nplay != 7)
            f_nplay <= f_nplay + 1'b1;
        if (hs_bf && f_bf_last && f_tx_state == ST_SKIP && f_nskip != 7)
            f_nskip <= f_nskip + 1'b1;
        if (f_skip_now && hs_ar && cur_ar && arid[0] && bc_ar + 1'b1 < x_ar && f_ntrunc != 7)
            f_ntrunc <= f_ntrunc + 1'b1;
    end

always @(posedge clk) if (!rst) begin
    cover(f_nplay == 2);
    cover(f_nplay == 1 && f_nskip == 1);
    cover(f_ntrunc == 1);                                          // aborted in the RAM reader
    cover(cur_bf && hs_bf && f_bf_last && f_tx_state == ST_BURST); // tracked burst played
    cover(proc_idx_valid && proc_idx_ready && f_nplay == 1);
end

// lead of the RAM reader (bursts) when data_txsync_out aborts a burst: an abort
// truncates the reader's current burst if its tag (mod 2^DAC_CMD_WIDTH) is the
// aborted one, so a lead >= 2^DAC_CMD_WIDTH truncates the wrong burst
wire [NB-1:0] f_lead = n_ar - n_bf;
wire          f_abort_start = hs_bf && f_tx_state == ST_IDLE && !f_tx_trig;
always @(posedge clk) if (!rst) begin
    cover(f_abort_start && f_lead == 3);
    cover(f_abort_start && f_lead == 4);
    cover(f_abort_start && f_lead == 5);
    cover(f_abort_start && f_lead == 6);
    cover(f_abort_start && f_lead == 7);
    cover(f_abort_start && f_lead >= 8);
end

endmodule

`default_nettype wire
