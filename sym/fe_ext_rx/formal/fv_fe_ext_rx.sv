// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for the complete fe_ext_rx RX path (SymbiYosys).
//
// The harness plays the driver: after reset it programs the core through the
// command port (as fe_ext_rx_ctl.ferx_conf does) with an arbitrary (anyconst)
// configuration - burst size, compaction, ANY shuffle register values,
// capacity, throttling - starts the stream and may then stop/start it at any
// time. Input data, valid and the DMA release are free (AXI-S source, release
// only of committed bursts).
//
// Internal links are observed through f_* wires bound to fe_ext_rx nets by
// `connect -set` in the .sby script (yosys has no hierarchical references).
//
// Properties
//   A1  AXI-S stability (valid/payload held while stalled; data bits of the
//       payload in the FV_DATA tasks) on
//       burster->shuffle, shuffle->compacter, compacter->packer.
//       burster->shuffle may drop valid only when the stream is stopped
//       (benign: the shuffle input register ignores its input while stalled).
//   A2  s_in_ready never low for two consecutive cycles while streaming
//   A3  the command port is always ready
//   B1  RAM writes of a burst: consecutive addresses from the burst base,
//       never past the burst, tlast exactly on the last word, tkeep all ones
//       except the last word (prefix of the burst byte count)
//   B2  a committed burst wrote all its words, a skipped burst none
//   B3  no write into a committed, unreleased burst; fifo_burst_avail_z ==
//       committed - released - 1; never more than the capacity outstanding
//   D1  (FV_DATA) a tracked input bit - any word of any burst, any lane, any
//       bit - is written to the RAM word/bit the reference mapping predicts
//       (shuffle routing from the programmed registers, compaction, packing)
`default_nettype none

module fv_fe_ext_rx #(
    parameter integer RAW_CHANS = 4,
    parameter integer MODE      = 0,     // 0 - 16 bit, 1 - 12 bit, 2 - 3x16
    parameter integer AW        = 12,    // BUFFER_SIZE_ADDR
    parameter integer SPS_MAX   = 15     // max burst_sps (words per burst - 1)
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire [RAW_CHANS*16-1:0]  s_in_data,
    input  wire                     s_in_valid,
    input  wire                     fifo_burst_release,
    input  wire                     f_ctl_req,       // issue a stop/start
    input  wire                     f_pick           // choose the tracked word
);

localparam integer FE_STAGES = $clog2(RAW_CHANS);
`include "fe_ext_rx_defs.vh"

localparam integer OW    = 16 * RAW_CHANS;
localparam integer OB    = 2 * RAW_CHANS;
localparam integer DBITS = FE_STAGES + 1;
localparam integer LOW   = $clog2(OW);
localparam integer RAWW  = AW - DBITS;            // RAM word address bits
localparam integer RAMW  = 1 << RAWW;
localparam integer PB    = 6;
localparam integer CNTW  = AW - PB + 1;
localparam integer CAPMX = (1 << (AW - PB)) - 1;   // core saturates the capacity here
localparam         M12   = (MODE != 0);
localparam         M3    = (MODE == 2);

wire                    s_in_ready;
wire                    m_rxfe_tvalid;
wire [AW-1:DBITS]       m_rxfe_taddr;
wire [OW-1:0]           m_rxfe_tdata;
wire [OB-1:0]           m_rxfe_tkeep;
wire                    m_rxfe_tlast;
wire [CNTW-1:0]         fifo_burst_avail_z;
wire                    fifo_burst_skip;
wire                    fifo_burst_fill;
wire                    o_running;
reg  [31:0]             cmd_data;
reg                     cmd_valid;
wire                    cmd_ready;

fe_ext_rx #(
    .BUFFER_SIZE_ADDR(AW), .DATA_WIDTH(16), .RAW_CHANS(RAW_CHANS)
) dut (
    .rst(rst), .clk(clk),
    .s_in_data(s_in_data), .s_in_valid(s_in_valid), .s_in_ready(s_in_ready),
    .o_enable(), .o_tstp(), .o_running(o_running), .o_ch_enabled(),
    .m_rxfe_tvalid(m_rxfe_tvalid), .m_rxfe_taddr(m_rxfe_taddr), .m_rxfe_tdata(m_rxfe_tdata),
    .m_rxfe_tkeep(m_rxfe_tkeep), .m_rxfe_tlast(m_rxfe_tlast),
    .cfg_mlowmrk(2'b00),
    .fifo_burst_clk(clk), .fifo_burst_rst(rst),
    .s_fifo_burst_cmd_data(cmd_data), .s_fifo_burst_cmd_valid(cmd_valid), .s_fifo_burst_cmd_ready(cmd_ready),
    .fifo_burst_timer_rst(rst),
    .fifo_burst_avail_z(fifo_burst_avail_z), .fifo_burst_release(fifo_burst_release),
    .fifo_burst_skip(fifo_burst_skip), .fifo_burst_fill(fifo_burst_fill),
    .fifo_burst_mlowmrk()
);

`ifdef FORMAL
// ---------------------------------------------------------------------------
// internal nets (bound in the .sby script)
// ---------------------------------------------------------------------------
(* keep *) wire                 f_bur_valid, f_bur_ready, f_bur_last;
(* keep *) wire [OW-1:0]        f_bur_data;
(* keep *) wire                 f_shf_valid, f_shf_ready, f_shf_last;
(* keep *) wire [OW-1:0]        f_shf_data;
(* keep *) wire                 f_cmp_valid, f_cmp_ready, f_cmp_last;
(* keep *) wire [RAW_CHANS-1:0] f_cmp_keep;
(* keep *) wire [OW-1:0]        f_cmp_data;
(* keep *) wire                 f_bur_rst, f_active;

// ---------------------------------------------------------------------------
// reset / environment
// ---------------------------------------------------------------------------
// reset held for the first cycles (burster_rst is a register set by rst,
// the datapath under it needs one more cycle)
reg [1:0] f_rcnt = 2'd0;
always @(posedge clk) if (f_rcnt != 2'd3) f_rcnt <= f_rcnt + 1'b1;
wire f_init = (f_rcnt != 2'd3);
always @(*) assume(rst == f_init);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

// AXI-S source
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(s_in_valid) && !$past(s_in_ready)) begin
        assume(s_in_valid);
        assume(s_in_data == $past(s_in_data));
    end

// ---------------------------------------------------------------------------
// configuration (anyconst) and its derived burst geometry
// ---------------------------------------------------------------------------
(* anyconst *) reg [3:0]                     f_sps;        // 1..16 words per burst
(* anyconst *) reg [2:0]                     f_chcnt;
(* anyconst *) reg [RAW_CHANS*FE_STAGES-1:0] f_shuffle;
(* anyconst *) reg [5:0]                     f_cap;
(* anyconst *) reg                           f_ten;
(* anyconst *) reg [1:0]                     f_tsend, f_tskip;

wire [12:0] f_x     = ({9'd0, f_sps} + 13'd1) << f_chcnt;     // samples per burst
wire [12:0] f_bytes = M12 ? (13'd3 * f_x + 13'd1) >> 1 : f_x << 1;
wire [12:0] f_c     = f_bytes - 1'b1;
wire [12:0] f_words = (f_c >> DBITS) + 1'b1;
wire [12:0] f_lastb = f_bytes - ((f_words - 1'b1) << DBITS);  // bytes in the last word
wire [OB-1:0] f_lastk = (f_lastb >= OB) ? {OB{1'b1}} : ({OB{1'b1}} >> (OB - f_lastb));

always @(*) begin
    assume(f_chcnt <= FE_STAGES);
    if (M3)
        assume(f_chcnt >= 3);              // 3x16: 3 of every 4 complex lanes
    assume(f_cap >= 1);
    assume(f_cap <= CAPMX);
    assume(f_sps <= SPS_MAX);
    assume(f_cap * f_words <= RAMW);
end

// ---------------------------------------------------------------------------
// command sequencer (ferx_conf, ferx_throttle, ferx_start, then stop/start)
// ---------------------------------------------------------------------------
localparam integer N_CONF = 7 + FE_STAGES;
reg [4:0] f_cs;
reg       f_streaming;
wire [7:0] f_shf_addr = FE_CMD_SHUFFLE_0 + {3'd0, f_cs} - 8'd5;

always @(*) begin
    cmd_valid = !rst;
    cmd_data  = 0;
    if (f_cs < 5)
        case (f_cs)
        0: cmd_data = {FE_CMD_BURST_SAMPLES,  20'd0, f_sps};
        1: cmd_data = {FE_CMD_BURST_BYTES,    11'd0, f_c};
        2: cmd_data = {FE_CMD_BURST_CAPACITY, 18'd0, f_cap};
        3: cmd_data = {FE_CMD_PACKER,         22'd0, M3 ? 1'b1 : 1'b0, M12 ? 1'b1 : 1'b0};
        default: cmd_data = {FE_CMD_COMPACTER, 21'd0, f_chcnt};
        endcase
    else if (f_cs < 5 + FE_STAGES)
        cmd_data = {f_shf_addr, 24'd0} | ((f_shuffle >> (RAW_CHANS * (f_cs - 5))) & {RAW_CHANS{1'b1}});
    else if (f_cs == 5 + FE_STAGES)
        cmd_data = {FE_CMD_BURST_THROTTLE, 7'd0, f_ten, 6'd0, f_tsend, 6'd0, f_tskip};
    else if (f_cs == 6 + FE_STAGES)
        cmd_data = {FE_CMD_RESET, 21'd0, FE_SCMD_START_IMM};
    else begin
        cmd_valid = !rst && f_ctl_req;
        cmd_data  = {FE_CMD_RESET, 21'd0, f_streaming ? FE_SCMD_STOP_IMM : FE_SCMD_START_IMM};
    end
end

always @(posedge clk)
    if (rst) begin
        f_cs        <= 0;
        f_streaming <= 1'b0;
    end else if (cmd_valid && cmd_ready) begin
        if (f_cs < N_CONF)
            f_cs <= f_cs + 1'b1;
        if (f_cs >= N_CONF - 1)
            f_streaming <= !f_streaming;
    end

// ---------------------------------------------------------------------------
// A: AXI-S
// ---------------------------------------------------------------------------
// A3
always @(*) if (!rst) assert(cmd_ready);

// A1 (data bits of the payload only with FV_DATA: keeps the 16*RAW_CHANS-bit
//     datapath out of the unbounded proofs; compacter / packer payload
//     stability is proven unbounded in their own harnesses)
`ifdef FV_DATA
localparam integer PW = OW;
`define FV_PL(d) d
`else
localparam integer PW = 1;
`define FV_PL(d) 1'b0
`endif
reg f_bur_stall, f_shf_stall, f_cmp_stall;
reg [PW:0]           f_bur_q, f_shf_q;
reg [PW+RAW_CHANS:0] f_cmp_q;
always @(posedge clk) begin
    f_bur_stall <= !rst && !f_bur_rst && f_bur_valid && !f_bur_ready;
    f_shf_stall <= !rst && !f_bur_rst && f_shf_valid && !f_shf_ready;
    f_cmp_stall <= !rst && !f_bur_rst && f_cmp_valid && !f_cmp_ready;
    f_bur_q     <= {f_bur_last, `FV_PL(f_bur_data)};
    f_shf_q     <= {f_shf_last, `FV_PL(f_shf_data)};
    f_cmp_q     <= {f_cmp_keep, f_cmp_last, `FV_PL(f_cmp_data)};
end

always @(*) if (!rst && !f_bur_rst) begin
    if (f_bur_stall) begin
        assert(f_bur_valid || !f_active);
        if (f_bur_valid)
            assert({f_bur_last, `FV_PL(f_bur_data)} == f_bur_q);
    end
    if (f_shf_stall) begin
        assert(f_shf_valid);
        assert({f_shf_last, `FV_PL(f_shf_data)} == f_shf_q);
    end
    if (f_cmp_stall) begin
        assert(f_cmp_valid);
        assert({f_cmp_keep, f_cmp_last, `FV_PL(f_cmp_data)} == f_cmp_q);
    end
end

// A2
reg f_ready_q = 1'b1;
always @(posedge clk) f_ready_q <= rst || s_in_ready;
always @(*) if (!rst && f_active && !f_bur_rst) assert(s_in_ready || f_ready_q);

// ---------------------------------------------------------------------------
// B: bursts in RAM
// ---------------------------------------------------------------------------
reg  [7:0]      f_oi;          // words written of the current output burst
reg  [RAWW-1:0] f_base;        // its base (RAM words)
reg  [RAWW-1:0] f_oldest;      // base of the oldest unreleased burst
reg  [6:0]      f_outst;       // committed - released
reg             f_pfill, f_pskip;
reg  [3:0]      f_inflight;    // bursts through the burster, not yet resolved

wire f_fill_ev = fifo_burst_fill != f_pfill;
wire f_skip_ev = fifo_burst_skip != f_pskip;
wire f_res_ev  = f_fill_ev || f_skip_ev;
wire f_bur_hs  = f_bur_valid && f_bur_ready;
wire [7:0] f_onext = f_oi + (m_rxfe_tvalid ? 8'd1 : 8'd0);

always @(*) if (fifo_burst_release) assume(f_outst != 0);

always @(posedge clk)
    if (rst) begin
        f_oi       <= 0;
        f_base     <= 0;
        f_oldest   <= 0;
        f_outst    <= 0;
        f_pfill    <= 1'b0;
        f_pskip    <= 1'b0;
        f_inflight <= 0;
    end else begin
        f_pfill  <= fifo_burst_fill;
        f_pskip  <= fifo_burst_skip;
        f_oi     <= f_res_ev ? 8'd0 : f_onext;
        if (f_fill_ev) begin
            f_base <= f_base + f_words;
            if (f_outst == 0 || (fifo_burst_release && f_outst == 1))
                f_oldest <= f_base;
        end
        if (fifo_burst_release && !(f_fill_ev && f_outst == 0))
            f_oldest <= f_oldest + f_words;
        f_outst    <= f_outst + (f_fill_ev ? 1'b1 : 1'b0) - (fifo_burst_release ? 1'b1 : 1'b0);
        f_inflight <= f_inflight + ((f_bur_hs && f_bur_last) ? 1'b1 : 1'b0) - (f_res_ev ? 1'b1 : 1'b0);
    end

wire [RAWW-1:0] f_off_oldest = m_rxfe_taddr - f_oldest;
wire [RAWW-1:0] f_exp_addr   = f_base + f_oi;
wire [CNTW-1:0] f_exp_avail  = f_outst + f_fill_ev - 1'b1;

always @(*) if (!rst) begin
    // B1
    if (m_rxfe_tvalid) begin
        assert(f_oi < f_words);
        assert(m_rxfe_taddr == f_exp_addr);
        assert(m_rxfe_tlast == (f_oi == f_words - 1));
        assert(m_rxfe_tkeep == ((f_oi == f_words - 1) ? f_lastk : {OB{1'b1}}));
        // B3
        if (f_outst != 0)
            assert({1'b0, f_off_oldest} >= f_outst * f_words);
    end
    // B2
    assert(!(f_fill_ev && f_skip_ev));
    if (f_fill_ev)
        assert(f_onext == f_words);
    if (f_skip_ev)
        assert(f_onext == 0);
    if (f_res_ev)
        assert(f_inflight != 0);
    // B3
    // (a commit is visible in wptr together with its fill toggle)
    assert(f_outst + f_fill_ev <= f_cap);
    assert(fifo_burst_avail_z == f_exp_avail);
end

// ---------------------------------------------------------------------------
// D: data of a tracked bit
// ---------------------------------------------------------------------------
`ifdef FV_DATA
(* anyconst *) reg [3:0]           f_tw;    // word in burst
(* anyconst *) reg [FE_STAGES-1:0] f_tl;    // compacter/shuffle output lane
(* anyconst *) reg [3:0]           f_tb;    // bit in sample

wire [2:0] f_ngl = FE_STAGES - f_chcnt;     // log2(input words per compacter word)
always @(*) begin
    assume(f_tw <= f_sps);
    assume((f_tl >> f_chcnt) == (f_tw & ((5'd1 << f_ngl) - 1'b1)));   // lane kept by the compacter
    if (M3)       assume(f_tl % 8 < 6);
    if (M12 && !M3) assume(f_tb < 12);
end

// shuffle routing of the tracked lane, from the programmed registers
wire [FE_STAGES-1:0] f_src_l [0:RAW_CHANS-1];
genvar gl;
generate
for (gl = 0; gl < RAW_CHANS; gl = gl + 1) begin : g_src
    assign f_src_l[gl] = fe_shuffle_src(f_shuffle, gl);
end
endgenerate
wire [FE_STAGES-1:0] f_src  = f_src_l[f_tl];
wire [LOW-1:0]       f_ibit = {f_src, 4'd0} + ((M12 && !M3) ? f_tb + 4'd4 : f_tb);

// expected position in the burst stream
wire [3:0]  f_g    = f_tw >> f_ngl;              // compacter word in burst
wire [15:0] f_off  = !M12 ? f_g * OW + 16 * f_tl + f_tb :
                     M3   ? f_g * 12 * RAW_CHANS + 16 * ((f_tl / 8) * 6 + f_tl % 8) + f_tb :
                            f_g * 12 * RAW_CHANS + 12 * f_tl + f_tb;
wire [7:0]     f_ew = f_off >> LOW;
wire [LOW-1:0] f_eb = f_off[LOW-1:0];

reg [3:0] f_iw;         // burster words of the current burst
reg       f_picked, f_val, f_done;
reg [3:0] f_ahead;      // bursts to resolve before the tracked one
always @(posedge clk)
    if (rst) begin
        f_iw     <= 0;
        f_picked <= 1'b0;
        f_done   <= 1'b0;
        f_ahead  <= 0;
    end else begin
        if (f_picked && f_ahead == 0 && f_res_ev)
            f_done <= 1'b1;
        if (f_bur_hs)
            f_iw <= f_bur_last ? 4'd0 : f_iw + 1'b1;
        if (f_bur_hs && f_pick && !f_picked && f_iw == f_tw) begin
            f_picked <= 1'b1;
            f_val    <= f_bur_data[f_ibit];
            f_ahead  <= f_inflight - (f_res_ev ? 1'b1 : 1'b0);
        end else if (f_picked && f_res_ev && f_ahead != 0) begin
            f_ahead <= f_ahead - 1'b1;
        end
    end

always @(*) if (!rst && f_picked && !f_done && f_ahead == 0 && m_rxfe_tvalid && f_oi == f_ew) begin
    assert(m_rxfe_tkeep[f_eb / 8]);
    assert(m_rxfe_tdata[f_eb] == f_val);
end

always @(posedge clk) if (!rst)
    cover(f_picked && !f_done && f_ahead == 0 && m_rxfe_tvalid && f_oi == f_ew && f_fill_ev);
`endif

// ---------------------------------------------------------------------------
// covers
// ---------------------------------------------------------------------------
reg [2:0] f_ncommit, f_nskip;
always @(posedge clk)
    if (rst) begin
        f_ncommit <= 0;
        f_nskip   <= 0;
    end else begin
        if (f_fill_ev && f_ncommit != 7) f_ncommit <= f_ncommit + 1'b1;
        if (f_skip_ev && f_nskip   != 7) f_nskip   <= f_nskip   + 1'b1;
    end

always @(posedge clk) if (!rst) begin
    cover(f_ncommit == 2);
    cover(f_nskip == 1);
    cover(f_past_valid && !$past(s_in_ready) && f_active);     // packer flush stall
    cover(f_ncommit == 1 && f_words > 1 && f_lastk != {OB{1'b1}});  // partial last word
    cover(f_ten && f_ncommit == 2);
end
`endif

endmodule

`default_nettype wire
