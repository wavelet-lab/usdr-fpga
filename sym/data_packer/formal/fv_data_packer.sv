// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for data_packer (SymbiYosys).
//
// All packing modes are checked in every task: cfg_mode_12 / cfg_mode_3x16
// are free inputs, stable out of reset.
//   16    (mode_12=0)               : word passed through, keep per byte
//   12    (mode_12=1, 3x16=0)       : top 12 bits of every lane, 4 in -> 3 out
//   3x16  (mode_12=1, 3x16=1, COMPACT_3X16=1): lanes 0..5 of every 8, 4 in -> 3 out
//   (mode_12=1, 3x16=1, COMPACT_3X16=0 behaves as 12)
//
// Assumptions:
//   * rst asserted in the first cycle; configuration changes only in reset
//   * the source follows AXI-Stream (valid/data/keep/last/tag held until
//     accepted)
//   * s_in_keep as produced by data_compacter: non-zero, contiguous from
//     lane 0, all ones unless s_in_last
//   * 3x16 is only used when CH_COUNT is a multiple of 8 (otherwise the
//     3x16 selection is undriven in the RTL)
//
// Reference model (byte stream): in 12/3x16 mode every input word yields a
// 12*CH_COUNT bit chunk; chunks are concatenated LSB first and cut into
// 16*CH_COUNT bit output words. s_in_last flushes the stream: the partial
// word is emitted with keep on the bytes that carry kept samples; when the
// last chunk spills over a word boundary and the spill carries kept bytes,
// an extra (flush) output word follows. With NO_BACKPRESSURE the spill is
// dropped instead. The next packet starts word aligned.
//
// Properties:
//   P1  s_in_ready == m_out_ready && !(flush word pending)   (BP)
//       s_in_ready == m_out_ready                            (NO_BACKPRESSURE)
//   P2  m_out_valid == model (no spurious / lost / duplicated words)
//   P3  m_out_keep == model keep
//   P4  kept output bytes == model data
//   P5  m_out_last, m_out_tag == model (tag of the closing input word)
//   P6  AXI-S master stability (valid, keep, last, tag, kept data held
//       while stalled)
`default_nettype none

module fv_data_packer #(
    parameter integer CH_COUNT        = 4,
    parameter integer TAG_WIDTH       = 1,
    parameter integer NO_BACKPRESSURE = 0,
    parameter integer COMPACT_3X16    = 1
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire                     cfg_mode_12,
    input  wire                     cfg_mode_3x16,
    input  wire [CH_COUNT*16-1:0]   s_in_data,
    input  wire [TAG_WIDTH-1:0]     s_in_tag,
    input  wire                     s_in_valid,
    input  wire                     s_in_last,
    input  wire [CH_COUNT-1:0]      s_in_keep,
    input  wire                     m_out_ready
);

localparam integer DATA_WIDTH = 16;
localparam integer OW  = 16 * CH_COUNT;   // output word bits
localparam integer OB  = 2 * CH_COUNT;    // output word bytes
localparam integer Q   = 4 * CH_COUNT;    // quarter word bits
localparam integer QB  = CH_COUNT / 2;    // quarter word bytes
localparam integer CW  = 3 * Q;           // chunk bits (12/3x16 modes)
localparam integer CB  = 3 * QB;          // chunk bytes

wire                  s_in_ready;
wire [OW-1:0]         m_out_data;
wire [TAG_WIDTH-1:0]  m_out_tag;
wire                  m_out_valid;
wire                  m_out_last;
wire [OB-1:0]         m_out_keep;

data_packer #(
    .DATA_WIDTH(DATA_WIDTH), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH),
    .NO_BACKPRESSURE(NO_BACKPRESSURE), .COMPACT_3X16(COMPACT_3X16)
) dut (
    .rst(rst), .clk(clk),
    .cfg_mode_12(cfg_mode_12), .cfg_mode_3x16(cfg_mode_3x16),
    .s_in_data(s_in_data), .s_in_tag(s_in_tag), .s_in_valid(s_in_valid),
    .s_in_last(s_in_last), .s_in_keep(s_in_keep), .s_in_ready(s_in_ready),
    .m_out_data(m_out_data), .m_out_tag(m_out_tag), .m_out_valid(m_out_valid),
    .m_out_last(m_out_last), .m_out_keep(m_out_keep), .m_out_ready(m_out_ready)
);

`ifdef FORMAL
reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

// configuration
always @(posedge clk)
    if (f_past_valid && !rst) begin
        assume($stable(cfg_mode_12));
        assume($stable(cfg_mode_3x16));
    end
always @(*) if (COMPACT_3X16 && CH_COUNT % 8 != 0) assume(!(cfg_mode_12 && cfg_mode_3x16));

wire f_m16  = !cfg_mode_12;
wire f_m3x16 = cfg_mode_12 && cfg_mode_3x16 && COMPACT_3X16;

// AXI-S source
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(s_in_valid) && !$past(s_in_ready)) begin
        assume(s_in_valid);
        assume(s_in_data == $past(s_in_data));
        assume(s_in_tag  == $past(s_in_tag));
        assume(s_in_last == $past(s_in_last));
        assume(s_in_keep == $past(s_in_keep));
    end

// keep as produced by data_compacter
always @(*) if (s_in_valid) begin
    assume(s_in_keep != 0);
    assume(((s_in_keep + 1'b1) & s_in_keep) == 0);
    if (!s_in_last)
        assume(&s_in_keep);
end

wire f_in_hs  = s_in_valid && s_in_ready;
wire f_out_hs = m_out_valid && m_out_ready;

// ---------------------------------------------------------------------------
// Input word -> chunk (12 / 3x16 modes), independent of the RTL slicing
// ---------------------------------------------------------------------------
reg [CW-1:0] f_chunk;
reg [CB-1:0] f_chunk_keep;
integer f_j, f_p, f_b;
always @(*) begin
    f_chunk      = 0;
    f_chunk_keep = 0;
    if (f_m3x16) begin
        // 16-bit lanes j with j % 8 < 6, in order
        for (f_j = 0; f_j < CH_COUNT; f_j = f_j + 1)
            if (f_j % 8 < 6) begin
                f_p = (f_j / 8) * 6 + f_j % 8;
                f_chunk[16 * f_p +: 16] = s_in_data[16 * f_j +: 16];
            end
        for (f_b = 0; f_b < CB; f_b = f_b + 1) begin
            f_p = f_b / 2;
            f_chunk_keep[f_b] = s_in_keep[(f_p / 6) * 8 + f_p % 6];
        end
    end else begin
        // top 12 bits of every lane
        for (f_j = 0; f_j < CH_COUNT; f_j = f_j + 1)
            f_chunk[12 * f_j +: 12] = s_in_data[16 * f_j + 4 +: 12];
        // a byte is kept when the lowest sample it carries is kept
        for (f_b = 0; f_b < CB; f_b = f_b + 1)
            f_chunk_keep[f_b] = s_in_keep[(8 * f_b) / 12];
    end
end

// 16-bit mode word
reg [OB-1:0] f_keep16;
always @(*)
    for (f_b = 0; f_b < OB; f_b = f_b + 1)
        f_keep16[f_b] = s_in_keep[f_b / 2];

// ---------------------------------------------------------------------------
// Reference model
// ---------------------------------------------------------------------------
reg  [1:0]            f_fill;      // quarters held in f_buf
reg  [3*Q-1:0]        f_buf;
reg  [3*QB-1:0]       f_bufk;

reg                   f_exp_valid;
reg  [OW-1:0]         f_exp_data;
reg  [OB-1:0]         f_exp_keep;
reg                   f_exp_last;
reg  [TAG_WIDTH-1:0]  f_exp_tag;

reg                   f_pnd_valid; // flush word waiting behind f_exp
reg  [2*Q-1:0]        f_pnd_data;
reg  [2*QB-1:0]       f_pnd_keep;
reg  [TAG_WIDTH-1:0]  f_pnd_tag;

// buffer + chunk, as a stream of up to 6 quarters
wire [8*Q-1:0]  f_cat   = ({{(5*Q){1'b0}}, f_buf} & ((1 << (f_fill * Q)) - 1)) |
                          ({{(5*Q){1'b0}}, f_chunk} << (f_fill * Q));
wire [8*QB-1:0] f_catk  = ({{(5*QB){1'b0}}, f_bufk} & ((1 << (f_fill * QB)) - 1)) |
                          ({{(5*QB){1'b0}}, f_chunk_keep} << (f_fill * QB));
wire [2:0]      f_total = f_fill + 3'd3;
wire            f_full  = f_total >= 3'd4;
wire [OW-1:0]   f_w0    = f_cat[0 +: OW];
wire [OB-1:0]   f_w0k   = f_catk[0 +: OB];
wire [2*Q-1:0]  f_rest  = f_cat[OW +: 2*Q];
wire [2*QB-1:0] f_restk = f_catk[OB +: 2*QB];
wire            f_flush = f_full && s_in_last && (f_restk != 0) && !NO_BACKPRESSURE;

always @(posedge clk) begin
    if (rst) begin
        f_fill      <= 0;
        f_exp_valid <= 1'b0;
        f_pnd_valid <= 1'b0;
    end else begin
        if (f_out_hs) begin
            f_exp_valid <= f_pnd_valid;
            f_exp_data  <= {{(OW-2*Q){1'b0}}, f_pnd_data};
            f_exp_keep  <= {{(OB-2*QB){1'b0}}, f_pnd_keep};
            f_exp_last  <= 1'b1;
            f_exp_tag   <= f_pnd_tag;
            f_pnd_valid <= 1'b0;
        end

        if (f_in_hs) begin
            f_exp_tag <= s_in_tag;
            if (f_m16) begin
                f_exp_valid <= 1'b1;
                f_exp_data  <= s_in_data;
                f_exp_keep  <= f_keep16;
                f_exp_last  <= s_in_last;
            end else if (f_full) begin
                f_exp_valid <= 1'b1;
                f_exp_data  <= f_w0;
                f_exp_keep  <= f_w0k;
                f_exp_last  <= s_in_last && !f_flush;
                f_pnd_valid <= f_flush;
                f_pnd_data  <= f_rest;
                f_pnd_keep  <= f_restk;
                f_pnd_tag   <= s_in_tag;
                f_fill      <= s_in_last ? 2'd0 : f_total - 3'd4;
                f_buf       <= f_rest;
                f_bufk      <= f_restk;
            end else begin
                // f_fill == 0: chunk does not fill a word
                f_exp_valid <= s_in_last;
                f_exp_data  <= f_w0;
                f_exp_keep  <= f_w0k;
                f_exp_last  <= 1'b1;
                f_fill      <= s_in_last ? 2'd0 : 2'd3;
                f_buf       <= f_chunk;
                f_bufk      <= f_chunk_keep;
            end
        end
    end
end

// ---------------------------------------------------------------------------
// Properties
// ---------------------------------------------------------------------------
integer f_l;
always @(*) if (!f_init && !rst) begin
    // P1
    if (NO_BACKPRESSURE)
        assert(s_in_ready == m_out_ready);
    else
        assert(s_in_ready == (m_out_ready && !f_pnd_valid));
    // the model never needs more than the output register + one flush word
    if (f_in_hs)
        assert(!f_pnd_valid && (!f_exp_valid || m_out_ready));
    // P2
    assert(m_out_valid == f_exp_valid);
    if (m_out_valid) begin
        // P3
        assert(m_out_keep == f_exp_keep);
        // P5
        assert(m_out_last == f_exp_last);
        assert(m_out_tag  == f_exp_tag);
        // P4
        for (f_l = 0; f_l < OB; f_l = f_l + 1)
            if (f_exp_keep[f_l])
                assert(m_out_data[8 * f_l +: 8] == f_exp_data[8 * f_l +: 8]);
    end
end

// P6
integer f_s;
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && !rst &&
        $past(m_out_valid) && !$past(m_out_ready)) begin
        assert(m_out_valid);
        assert($stable(m_out_keep));
        assert($stable(m_out_last));
        assert($stable(m_out_tag));
        for (f_s = 0; f_s < OB; f_s = f_s + 1)
            if (m_out_keep[f_s])
                assert($stable(m_out_data[8 * f_s +: 8]));
    end

// ---------------------------------------------------------------------------
// Covers (per mode)
// ---------------------------------------------------------------------------
reg [2:0] f_pkt_words;     // input words accepted in the current packet
reg [2:0] f_out_words;     // output words delivered
always @(posedge clk)
    if (rst) begin
        f_pkt_words <= 0;
        f_out_words <= 0;
    end else begin
        if (f_in_hs)
            f_pkt_words <= s_in_last ? 3'd0 : (f_pkt_words == 3'd7 ? 3'd7 : f_pkt_words + 1'b1);
        if (f_out_hs && f_out_words != 3'd7)
            f_out_words <= f_out_words + 1'b1;
    end

wire f_m12 = cfg_mode_12 && !f_m3x16;

always @(posedge clk) if (!rst && !f_init) begin
    // 16-bit mode: two words, back-pressure, partial last word
    cover(f_m16 && f_out_words == 2);
    cover(f_m16 && f_past_valid && $past(m_out_valid && !m_out_ready) && f_out_hs);
    cover(f_m16 && f_out_hs && m_out_last && !m_out_keep[OB-1]);

    // 12-bit mode: full 4 -> 3 cycle, last in every gearbox phase, flush word
    cover(f_m12 && f_out_words == 3 && f_fill == 0 && !f_exp_valid);
    cover(f_m12 && f_in_hs && s_in_last && f_fill == 0);
    cover(f_m12 && f_in_hs && s_in_last && f_fill == 3);
    cover(f_m12 && f_in_hs && s_in_last && f_fill == 2);
    cover(f_m12 && f_in_hs && s_in_last && f_fill == 1);
    cover(f_m12 && f_pnd_valid);
    cover(f_m12 && f_out_hs && m_out_last && f_past_valid && $past(f_pnd_valid));
    cover(f_m12 && f_past_valid && $past(m_out_valid && !m_out_ready) && f_out_hs);

    // 3x16 mode (when available)
    if (COMPACT_3X16 && CH_COUNT % 8 == 0) begin
        cover(f_m3x16 && f_out_words == 3 && f_fill == 0 && !f_exp_valid);
        cover(f_m3x16 && f_in_hs && s_in_last && f_fill == 0);
        cover(f_m3x16 && f_in_hs && s_in_last && f_fill == 3);
        cover(f_m3x16 && f_in_hs && s_in_last && f_fill == 2);
        cover(f_m3x16 && f_in_hs && s_in_last && f_fill == 1);
        cover(f_m3x16 && f_pnd_valid);
    end
end
`endif

endmodule

`default_nettype wire
