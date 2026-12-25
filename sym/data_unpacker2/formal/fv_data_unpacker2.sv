// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for data_unpacker2 (SymbiYosys).
//
// All unpacking modes are checked in every task: cfg_mode_12 / cfg_mode_3x16
// are free inputs, stable out of reset.
//   16    (mode_12=0)               : word passed through
//   12    (mode_12=1, 3x16=0)       : 12-bit samples, 3 in -> 4 out, sample in
//                                     the top 12 bits of every lane
//   3x16  (mode_12=1, 3x16=1)       : streams 3/6/12.. channels: a 48-bit
//                                     (4x12) slot holds 3 16-bit samples, so a
//                                     1.5*CH byte chunk is one frame in 16-bit
//                                     lanes 0 .. 3*CH/4-1 (other lanes unused)
//
// Assumptions:
//   * rst asserted in the first cycle; configuration changes only in reset
//   * the source follows AXI-Stream (valid/data/tag/last/lbcnt held until
//     accepted)
//   * s_in_lbcnt (index of the last valid byte) is only meaningful on a last
//     beat; on other beats it is free (data_packeter_rb repeats the packet's
//     final value on every beat)
//   * packets hold whole samples: 16-bit -> even byte count, 12 -> byte
//     count multiple of 3, 3x16 -> whole frames (multiple of 1.5*CH bytes, so
//     the last word is always full and m_out_lccnt == CH-1)
//   * s_in_tag is constant within a packet (it is the packet id in fe_ext_tx2)
//
// Reference model (byte stream): every accepted word appends its 2*CH bytes
// to a queue; every output word takes 2*CH (16) or 1.5*CH (12/3x16) bytes
// from its head. On a last word the packet ends after its lbcnt+1 bytes: the
// output word holding the final byte carries m_out_last and
// m_out_lccnt = (valid samples in it) - 1; the rest of the queue is dropped
// and the next packet starts aligned.
//
// Properties:
//   L1  lookahead is exact: whenever m_out is replaced
//       (!m_out_valid || m_out_ready), the next m_out_valid / last / lccnt
//       equal m_out_nxt_valid / last / lccnt (what data_expander relies on)
//   P1  no output word without model data; at most one packet in flight
//   P2  output data (valid lanes) == model
//   P3  m_out_last == model; m_out_lccnt == model on last words
//   P4  m_out_tag == tag of the packet the word belongs to
//   P5  AXI-S master stability while stalled
//   P6  m_out_valid low in the first cycle after reset
`default_nettype none

module fv_data_unpacker2 #(
    parameter integer CH_COUNT  = 4,
    parameter integer TAG_WIDTH = 2
) (
    input  wire                         clk,
    input  wire                         rst,
    input  wire                         cfg_mode_12,
    input  wire                         cfg_mode_3x16,
    input  wire [CH_COUNT*16-1:0]       s_in_data,
    input  wire [TAG_WIDTH-1:0]         s_in_tag,
    input  wire                         s_in_valid,
    input  wire                         s_in_last,
    input  wire [$clog2(CH_COUNT):0]    s_in_lbcnt,
    input  wire                         m_out_ready
);

localparam integer C_WIDTH = $clog2(CH_COUNT);
localparam integer W   = 16 * CH_COUNT;    // word bits
localparam integer WB  = 2 * CH_COUNT;     // word bytes
localparam integer QB  = CH_COUNT / 2;     // quarter word bytes
localparam integer CB  = 3 * QB;           // 12-bit chunk bytes
localparam integer QSB = 4 * WB;           // queue bytes
localparam integer L3  = 3 * CH_COUNT / 4; // 3x16 data lanes
localparam integer NB  = $clog2(QSB + 1);

wire                     s_in_ready;
wire [W-1:0]             m_out_data;
wire [TAG_WIDTH-1:0]     m_out_tag;
wire                     m_out_valid;
wire                     m_out_last;
wire [C_WIDTH-1:0]       m_out_lccnt;
wire [C_WIDTH-1:0]       m_out_nxt_lccnt;
wire                     m_out_nxt_last;
wire                     m_out_nxt_valid;

data_unpacker2 #(
    .DATA_WIDTH(16), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH), .COMPACT_3X16(1)
) dut (
    .rst(rst), .clk(clk),
    .cfg_mode_12(cfg_mode_12), .cfg_mode_3x16(cfg_mode_3x16),
    .s_in_data(s_in_data), .s_in_tag(s_in_tag), .s_in_valid(s_in_valid),
    .s_in_last(s_in_last), .s_in_lbcnt(s_in_lbcnt), .s_in_ready(s_in_ready),
    .m_out_data(m_out_data), .m_out_tag(m_out_tag), .m_out_valid(m_out_valid),
    .m_out_last(m_out_last), .m_out_lccnt(m_out_lccnt), .m_out_ready(m_out_ready),
    .m_out_nxt_lccnt(m_out_nxt_lccnt), .m_out_nxt_last(m_out_nxt_last),
    .m_out_nxt_valid(m_out_nxt_valid)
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
always @(posedge clk)
    if (f_past_valid && !rst) begin
        assume($stable(cfg_mode_12));
        assume($stable(cfg_mode_3x16));
    end

wire f_m12  = cfg_mode_12;
wire f_m3   = cfg_mode_12 && cfg_mode_3x16;
wire [NB-1:0] f_ob = f_m12 ? CB : WB;    // bytes per output word

// ---------------------------------------------------------------------------
// AXI-S source
// ---------------------------------------------------------------------------
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(s_in_valid) && !$past(s_in_ready)) begin
        assume(s_in_valid);
        assume(s_in_data  == $past(s_in_data));
        assume(s_in_tag   == $past(s_in_tag));
        assume(s_in_last  == $past(s_in_last));
        assume(s_in_lbcnt == $past(s_in_lbcnt));
    end

always @(*) assume(s_in_lbcnt < WB);

wire f_in_hs  = s_in_valid && s_in_ready;
wire f_out_hs = m_out_valid && m_out_ready;

// packet bookkeeping on the input side
reg                 f_in_pkt;      // a packet is open (non-last word accepted)
reg [TAG_WIDTH-1:0] f_in_tag;
reg [1:0]           f_in_mod3;     // packet bytes accepted so far, mod 3
reg [NB-1:0]        f_in_modf;     // ... mod 1.5*CH (3x16 frame)

always @(posedge clk)
    if (rst) begin
        f_in_pkt  <= 1'b0;
        f_in_mod3 <= 0;
        f_in_modf <= 0;
    end else if (f_in_hs) begin
        f_in_pkt  <= !s_in_last;
        f_in_tag  <= s_in_tag;
        f_in_mod3 <= s_in_last ? 2'd0 : (f_in_mod3 + WB) % 3;
        f_in_modf <= s_in_last ? 0 : (f_in_modf + WB) % CB;
    end

always @(*) if (!rst && s_in_valid) begin
    if (f_in_pkt)
        assume(s_in_tag == f_in_tag);
    if (s_in_last) begin
        if (f_m3)       assume((f_in_modf + s_in_lbcnt + 1) % CB == 0);
        else if (f_m12) assume((f_in_mod3 + s_in_lbcnt + 1) % 3 == 0);
        else       assume(s_in_lbcnt[0]);
    end
end

// ---------------------------------------------------------------------------
// Reference model: byte queue of the packet being output
// ---------------------------------------------------------------------------
reg [8*QSB-1:0]     f_q;
reg [NB-1:0]        f_qn;        // bytes in queue
reg                 f_end;       // packet end is in the queue
reg [NB-1:0]        f_end_n;     // valid bytes up to the packet end
reg [TAG_WIDTH-1:0] f_tag;

wire                f_final  = f_end && (f_end_n <= f_ob);
wire [NB-1:0]       f_vbytes = f_final ? f_end_n : f_ob;   // valid bytes in head word
wire [C_WIDTH:0]    f_lccnt  = f_m12 ? (f_vbytes * 2 / 3) - 1 : (f_vbytes / 2) - 1;

// expected head word, per lane, and which lanes are checked
reg  [W-1:0]        f_word;
reg  [CH_COUNT-1:0] f_chk;
integer f_i;
always @(*) begin
    f_word = {W{1'b0}};
    f_chk  = {CH_COUNT{1'b0}};
    for (f_i = 0; f_i < CH_COUNT; f_i = f_i + 1) begin
        if (!f_m12) begin
            f_word[16 * f_i +: 16] = f_q[16 * f_i +: 16];
            f_chk[f_i]             = (f_i <= f_lccnt);
        end else if (!f_m3) begin
            f_word[16 * f_i +: 16] = { f_q[12 * f_i +: 12], 4'b0000 };
            f_chk[f_i]             = (f_i <= f_lccnt);
        end else begin
            f_word[16 * f_i +: 16] = f_q[16 * f_i +: 16];
            f_chk[f_i]             = (f_i < L3);
        end
    end
end

always @(posedge clk) begin
    if (rst) begin
        f_qn  <= 0;
        f_end <= 1'b0;
    end else begin : upd
        reg [8*QSB-1:0] q;
        reg [NB-1:0]    qn, en;
        reg             e;
        q  = f_q;
        qn = f_qn;
        e  = f_end;
        en = f_end_n;
        if (f_out_hs) begin
            if (f_final) begin
                qn = 0;
                e  = 1'b0;
            end else begin
                q  = q >> (8 * f_ob);
                qn = qn - f_ob;
                en = en - f_ob;
            end
        end
        if (f_in_hs) begin
            q  = (q & ~({(8*QSB){1'b1}} << (8 * qn))) |
                 ({{(8*QSB-W){1'b0}}, s_in_data} << (8 * qn));
            if (qn == 0)
                f_tag <= s_in_tag;
            if (s_in_last) begin
                e  = 1'b1;
                en = qn + s_in_lbcnt + 1;
            end
            qn = qn + WB;
        end
        f_q     <= q;
        f_qn    <= qn;
        f_end   <= e;
        f_end_n <= en;
    end
end

// ---------------------------------------------------------------------------
// Properties
// ---------------------------------------------------------------------------
integer f_l;
always @(*) if (!f_init && !rst) begin
    // model sanity / P1
    assert(f_qn + WB <= QSB);
    if (f_in_hs)
        assert(!f_end || (f_out_hs && f_final));   // one packet in flight
    if (m_out_valid) begin
        assert(f_final || f_qn >= f_ob);           // no word out of thin air
        // P3
        assert(m_out_last == f_final);
        if (m_out_last)
            assert(m_out_lccnt == f_lccnt[C_WIDTH-1:0]);
        if (m_out_last && f_m3)
            assert(m_out_lccnt == CH_COUNT - 1);       // whole frame
        // P4
        assert(m_out_tag == f_tag);
        // P2
        for (f_l = 0; f_l < CH_COUNT; f_l = f_l + 1)
            if (f_chk[f_l])
                assert(m_out_data[16 * f_l +: 16] == f_word[16 * f_l +: 16]);
    end
end

// L1: exact lookahead
always @(posedge clk)
    if (f_past_valid && !$past(rst) && !rst && $past(!m_out_valid || m_out_ready)) begin
        assert(m_out_valid == $past(m_out_nxt_valid));
        if (m_out_valid) begin
            assert(m_out_last  == $past(m_out_nxt_last));
            assert(m_out_lccnt == $past(m_out_nxt_lccnt));
        end
    end

// P5
always @(posedge clk)
    if (f_past_valid && !$past(rst) && !rst && $past(m_out_valid && !m_out_ready)) begin
        assert(m_out_valid);
        assert($stable(m_out_data));
        assert($stable(m_out_last));
        assert($stable(m_out_lccnt));
        assert($stable(m_out_tag));
    end

// P6
always @(posedge clk)
    if (f_past_valid && $past(rst) && !rst)
        assert(!m_out_valid);

// ---------------------------------------------------------------------------
// Covers
// ---------------------------------------------------------------------------
reg [2:0] f_pkts = 0;
always @(posedge clk)
    if (rst) f_pkts <= 0;
    else if (f_out_hs && m_out_last && f_pkts != 3'd7) f_pkts <= f_pkts + 1'b1;

always @(posedge clk) if (f_past_valid && !rst && !f_init && !$past(rst)) begin
    // full 3 -> 4 gearbox cycle (word from the residual only)
    cover(f_m12 && !f_m3 && f_out_hs && !m_out_last && !$past(f_in_hs) && f_qn == CB);
    // flush word after a last input
    cover(f_m12 && f_out_hs && m_out_last && $past(m_out_valid && !m_out_last));
    // flush word loaded while the next packet's first word is waiting
    cover(f_m12 && m_out_valid && m_out_last &&
          $past(m_out_valid && m_out_ready && s_in_valid && !s_in_ready));
    // two packets in 12-bit mode
    cover(f_m12 && !f_m3 && f_pkts == 2);
    // 3x16 packet of three frames (crosses the 3 -> 4 gearbox)
    cover(f_m3 && f_out_hs && m_out_last && f_pkts == 0 && $past(f_out_hs) && $past(f_out_hs, 2));
    // 16-bit, back-pressure then accepted
    cover(!f_m12 && $past(m_out_valid && !m_out_ready) && f_out_hs);
end
`endif

endmodule

`default_nettype wire
