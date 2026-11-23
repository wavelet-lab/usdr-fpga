// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for data_expander (SymbiYosys).
//
// data_expander splits every input beat of CH_COUNT lanes into
// CH_COUNT / 2^E output words of 2^E lanes (E = max(cfg_expand, SKIP_LOW_BITS)),
// carried in the low lanes of m_out_data. A last beat only produces the words
// up to lane s_in_lccnt (index of its last valid lane).
//
// s_in_ready = m_out_ready && !stall, where `stall` is a register. To accept a
// beat in the cycle where its final word is emitted, `stall` has to be cleared
// one cycle earlier. For a last beat that produces a single word (and so is
// accepted the cycle it shows up) that means knowing the beat before it
// arrives - this is what the s_in_nxt_* lookahead port is for.
//
// Lookahead contract (what "used correctly" means; minimal form, see below):
//   Let SINGLE(v, last, lccnt) = v && last && (lccnt >> E) == 0
//   (a last beat that produces exactly one output word).
//   In every cycle t in which the s_in beat is replaced
//   (!s_in_valid || s_in_ready), out of reset:
//       SINGLE(s_in_*)[t+1] == SINGLE(s_in_nxt_*)[t]
//   i.e. the lookahead announces exactly the single-word last beat that is
//   presented in the next cycle - never missing, never spurious.
//   Outside such cycles (s_in stalled) the lookahead is don't-care.
//   An exact one-beat lookahead (s_in_*[t+1] == s_in_nxt_*[t] on replacement,
//   e.g. data_unpacker2's m_out_nxt_*) implies this contract.
//   Both directions are necessary: the bad_missing / bad_spurious tasks drop
//   one of them and are expected to FAIL.
//
// Other assumptions:
//   * rst asserted in the first cycle
//   * s_in follows AXI-Stream (valid/data/tag/last/lccnt held until accepted)
//   * s_in_valid is low in the first cycle after reset (the source is reset
//     together with the expander - true for data_unpacker2). The expander
//     ignores the lookahead during reset, so a single-word last beat in that
//     cycle would be duplicated.
//   * cfg_expand <= log2(CH_COUNT), changes only while rst is asserted
//
// Reference model: an output word is produced in every cycle with
// s_in_valid && m_out_ready (the expander has a single output register and
// one-cycle latency). The k-th word of a beat carries input lanes
// k*2^E .. k*2^E + 2^E - 1.
//
// Properties:
//   P1  s_in_ready (when s_in_valid && m_out_ready) is high exactly on the
//       final word of the beat - no beat is dropped early or repeated.
//       This is the property the stall/lookahead logic exists for.
//   P2  m_out_valid == model valid
//   P3  m_out_data low 2^E lanes == expected lanes
//   P4  m_out_last == beat last && final word; m_out_tag == beat tag
//   P5  AXI-S master stability while m_out is stalled
//   P6  s_in_ready only with m_out_ready
`default_nettype none

module fv_data_expander #(
    parameter integer DATA_WIDTH    = 3,
    parameter integer CH_COUNT      = 4,
    parameter integer TAG_WIDTH     = 2,
    parameter integer SKIP_LOW_BITS = 0
) (
    input  wire                           clk,
    input  wire                           rst,
    input  wire [$clog2(CH_COUNT)-1:0]    cfg_expand,
    input  wire [CH_COUNT*DATA_WIDTH-1:0] s_in_data,
    input  wire [TAG_WIDTH-1:0]           s_in_tag,
    input  wire                           s_in_valid,
    input  wire [$clog2(CH_COUNT)-1:0]    s_in_lccnt,
    input  wire                           s_in_last,
    input  wire                           s_in_nxt_valid,
    input  wire [$clog2(CH_COUNT)-1:0]    s_in_nxt_lccnt,
    input  wire                           s_in_nxt_last,
    input  wire                           m_out_ready
);

localparam integer C_WIDTH = $clog2(CH_COUNT);
localparam integer W       = CH_COUNT * DATA_WIDTH;

wire                 s_in_ready;
wire [W-1:0]         m_out_data;
wire [TAG_WIDTH-1:0] m_out_tag;
wire                 m_out_valid;
wire                 m_out_last;

data_expander #(
    .DATA_WIDTH(DATA_WIDTH), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH),
    .SKIP_LOW_BITS(SKIP_LOW_BITS)
) dut (
    .rst(rst), .clk(clk),
    .cfg_expand(cfg_expand),
    .s_in_data(s_in_data), .s_in_tag(s_in_tag), .s_in_valid(s_in_valid),
    .s_in_lccnt(s_in_lccnt), .s_in_last(s_in_last), .s_in_ready(s_in_ready),
    .s_in_nxt_valid(s_in_nxt_valid), .s_in_nxt_lccnt(s_in_nxt_lccnt),
    .s_in_nxt_last(s_in_nxt_last),
    .m_out_data(m_out_data), .m_out_tag(m_out_tag), .m_out_valid(m_out_valid),
    .m_out_last(m_out_last), .m_out_ready(m_out_ready)
);

`ifdef FORMAL
reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
always @(*) assume(cfg_expand <= C_WIDTH);
`ifndef FV_CFG_IDLE
always @(posedge clk)
    if (f_past_valid && !rst)
        assume($stable(cfg_expand));
`else
// cfg_expand may also change out of reset, but only while the whole pipeline
// is idle: nothing on s_in, nothing announced on the lookahead, m_out empty
// (fe_ext_tx2 writes FE_CMD_EXPAND whenever the host sends it).
always @(posedge clk)
    if (f_past_valid && !rst && !$past(rst) && !$stable(cfg_expand))
        assume($past(!s_in_valid && !s_in_nxt_valid && !m_out_valid));
`ifdef FV_CFG_IDLE_READY
// ... and the sink is ready for at least one idle cycle after the change
reg f_cfg_chg = 1'b0;
always @(posedge clk)
    if (rst) f_cfg_chg <= 1'b0;
    else if (f_past_valid && !$stable(cfg_expand)) f_cfg_chg <= 1'b1;
    else if (m_out_ready) f_cfg_chg <= 1'b0;
always @(*) if (!rst && f_cfg_chg) assume(!s_in_valid);
`endif
`endif

// effective expansion (independent of the RTL clamp expression)
wire [C_WIDTH:0] f_e = (cfg_expand < SKIP_LOW_BITS) ? SKIP_LOW_BITS[C_WIDTH:0] : {1'b0, cfg_expand};

// ---------------------------------------------------------------------------
// AXI-S source
// ---------------------------------------------------------------------------
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(s_in_valid) && !$past(s_in_ready)) begin
        assume(s_in_valid);
        assume(s_in_data  == $past(s_in_data));
        assume(s_in_tag   == $past(s_in_tag));
        assume(s_in_last  == $past(s_in_last));
        assume(s_in_lccnt == $past(s_in_lccnt));
    end

// source is reset together with the expander
always @(posedge clk)
    if (f_past_valid && $past(rst))
        assume(!s_in_valid);

// ---------------------------------------------------------------------------
// Lookahead contract
// ---------------------------------------------------------------------------
wire f_cur_single = s_in_valid     && s_in_last     && ((s_in_lccnt     >> f_e) == 0);
wire f_nxt_single = s_in_nxt_valid && s_in_nxt_last && ((s_in_nxt_lccnt >> f_e) == 0);
wire f_replace    = !s_in_valid || s_in_ready;

`ifdef FV_EXACT_LOOKAHEAD
// optional: exact one-beat lookahead (data_unpacker2 style)
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(f_replace)) begin
        assume(s_in_valid == $past(s_in_nxt_valid));
        if (s_in_valid) begin
            assume(s_in_last == $past(s_in_nxt_last));
            if (s_in_last)
                assume(s_in_lccnt == $past(s_in_nxt_lccnt));
        end
    end
`endif

`ifndef FV_CFG_IDLE
// minimal contract is stated for a fixed E; with cfg changes use the exact one
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(f_replace)) begin
`ifndef FV_BAD_MISSING
        // every single-word last beat is announced
        if (f_cur_single) assume($past(f_nxt_single));
`endif
`ifndef FV_BAD_SPURIOUS
        // an announced single-word last beat does arrive
        if ($past(f_nxt_single)) assume(f_cur_single);
`endif
    end
`endif

// ---------------------------------------------------------------------------
// Reference model
// ---------------------------------------------------------------------------
wire f_emit = s_in_valid && m_out_ready;

reg  [C_WIDTH:0]     f_stage;      // words already emitted for the current beat
wire [C_WIDTH:0]     f_nwords = s_in_last ? ({1'b0, s_in_lccnt >> f_e} + 1'b1)
                                          : (CH_COUNT[C_WIDTH:0] >> f_e);
wire                 f_final  = (f_stage == f_nwords - 1'b1);

reg                  f_exp_valid;
reg  [W-1:0]         f_exp_data;
reg                  f_exp_last;
reg  [TAG_WIDTH-1:0] f_exp_tag;

reg  [W-1:0]         f_word;
integer              f_i, f_j;
always @(*) begin
    f_word = {W{1'b0}};
    for (f_i = 0; f_i < CH_COUNT; f_i = f_i + 1)      // output lane
        for (f_j = 0; f_j < CH_COUNT; f_j = f_j + 1)  // input lane
            if (f_i < (1 << f_e) && f_j == (f_stage << f_e) + f_i)
                f_word[f_i * DATA_WIDTH +: DATA_WIDTH] = s_in_data[f_j * DATA_WIDTH +: DATA_WIDTH];
end

always @(posedge clk) begin
    if (rst) begin
        f_stage     <= 0;
        f_exp_valid <= 1'b0;
    end else if (m_out_ready) begin
        f_exp_valid <= f_emit;
        if (f_emit) begin
            f_exp_data <= f_word;
            f_exp_last <= s_in_last && f_final;
            f_exp_tag  <= s_in_tag;
            f_stage    <= f_final ? 0 : f_stage + 1'b1;
        end
    end
end

// ---------------------------------------------------------------------------
// Properties
// ---------------------------------------------------------------------------
integer f_l;
always @(*) if (!f_init && !rst) begin
    // model sanity
    assert(s_in_valid || f_stage == 0);
    if (s_in_valid)
        assert(f_stage < f_nwords);
    // P6
    if (s_in_ready)
        assert(m_out_ready);
    // P1
    if (f_emit)
        assert(s_in_ready == f_final);
    // P2
    assert(m_out_valid == f_exp_valid);
    if (m_out_valid) begin
        // P4
        assert(m_out_last == f_exp_last);
        assert(m_out_tag  == f_exp_tag);
        // P3
        for (f_l = 0; f_l < CH_COUNT; f_l = f_l + 1)
            if (f_l < (1 << f_e))
                assert(m_out_data[f_l * DATA_WIDTH +: DATA_WIDTH] == f_exp_data[f_l * DATA_WIDTH +: DATA_WIDTH]);
    end
end

// P5
integer f_s;
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && !rst &&
        $past(m_out_valid) && !$past(m_out_ready)) begin
        assert(m_out_valid);
        assert($stable(m_out_last));
        assert($stable(m_out_tag));
        for (f_s = 0; f_s < CH_COUNT; f_s = f_s + 1)
            if (f_s < (1 << f_e))
                assert($stable(m_out_data[f_s * DATA_WIDTH +: DATA_WIDTH]));
    end

// ---------------------------------------------------------------------------
// Covers
// ---------------------------------------------------------------------------
wire f_in_hs = s_in_valid && s_in_ready;

always @(posedge clk) if (f_past_valid && !rst && !f_init && !$past(rst)) begin
    // full beat in the narrowest mode (CH_COUNT words)
    cover(f_in_hs && !s_in_last && f_e == 0 && f_stage == CH_COUNT - 1);
    // last beat cut short by lccnt
    cover(f_in_hs && s_in_last && f_nwords > 1 && f_nwords < (CH_COUNT >> f_e));
    // single-word last beat accepted right after a multi-word beat
    // (only possible through the lookahead)
    cover(f_in_hs && f_cur_single && f_e < C_WIDTH && $past(f_in_hs) && $past(f_stage) != 0);
    // two back-to-back single-word last beats
    cover(f_in_hs && f_cur_single && f_e < C_WIDTH && $past(f_in_hs && f_cur_single));
    // single-word last beat right after an idle cycle
    cover(f_in_hs && f_cur_single && f_e < C_WIDTH && !$past(s_in_valid));
    // back-pressure on a valid output, then accepted
    cover($past(m_out_valid && !m_out_ready) && m_out_valid && m_out_ready);
end
`endif

endmodule

`default_nettype wire
