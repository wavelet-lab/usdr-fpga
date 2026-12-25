// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for data_expander.
//
// Expected behaviour (as used in fe_ext_tx2: unpacker -> expander -> shuffle):
//   E = max(cfg_expand, SKIP_LOW_BITS). Every input beat of CH_COUNT lanes is
//   split into N = CH_COUNT / 2^E output words; word k carries input lanes
//   [k*2^E +: 2^E] in its low 2^E lanes (upper lanes are don't-care).
//   A last beat stops after the word holding lane s_in_lccnt
//   (N = (s_in_lccnt >> E) + 1) and that word carries m_out_last.
//   Output tag is the tag of the input beat.
//
// Lookahead port (s_in_nxt_*): describes the beat presented on s_in_* in the
// cycle after the current one is replaced (consumed, or s_in_valid low).
// The monitor checks that contract on the s_in interface:
//   * exact      : s_in_valid/last/lccnt[t+1] == s_in_nxt_*[t] on replacement
//   * minimal    : a single-word last beat is announced iff it arrives
//                  (what data_expander actually relies on, see formal/)
//   * s_in_valid low in the first cycle after reset
//
// Sources (SRC_UNPACKER):
//   0 : synthetic AXI-S source with an exact one-beat lookahead (staging
//       register: s_in <= nxt on replacement); random gaps, random lccnt,
//       biased towards single-word last beats.
//   1 : the real data_unpacker2 (DATA_WIDTH must be 16) fed with random
//       packets in 16-bit, 12-bit and 3x16 formats - checks that the actual
//       producer of s_in_nxt_* honours the contract.
//
// Checked every cycle:
//  * output words / last / tag / low-lane data against a scoreboard built from
//    the beats seen on s_in (catches dropped, repeated or early-consumed beats)
//  * AXI-S master stability while m_out is stalled; no X on valid/ready
//  * s_in_ready only with m_out_ready
// and at the end of every phase: every expected word has been delivered.
`timescale 1ns / 1ps
`default_nettype none

module tb_data_expander;

parameter integer DATA_WIDTH    = 16;
parameter integer CH_COUNT      = 4;
parameter integer SKIP_LOW_BITS = 1;
parameter integer TAG_WIDTH     = 2;
parameter integer SRC_UNPACKER  = 0;
parameter integer NUM_BEATS     = 1500;   // source beats per phase
parameter integer SEED          = 1;

localparam integer C_WIDTH = $clog2(CH_COUNT);
localparam integer W       = CH_COUNT * DATA_WIDTH;
localparam integer QSZ     = 4 * CH_COUNT + 16;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

reg  [C_WIDTH-1:0]   cfg_expand = 0;

// expander input
wire [W-1:0]         x_data;
wire [TAG_WIDTH-1:0] x_tag;
wire                 x_valid;
wire                 x_last;
wire [C_WIDTH-1:0]   x_lccnt;
wire                 x_ready;
wire                 x_nxt_valid;
wire                 x_nxt_last;
wire [C_WIDTH-1:0]   x_nxt_lccnt;

wire [W-1:0]         m_out_data;
wire [TAG_WIDTH-1:0] m_out_tag;
wire                 m_out_valid;
wire                 m_out_last;
reg                  m_out_ready = 1'b0;

data_expander #(
    .DATA_WIDTH(DATA_WIDTH), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH),
    .SKIP_LOW_BITS(SKIP_LOW_BITS)
) dut (
    .rst(rst), .clk(clk),
    .cfg_expand(cfg_expand),
    .s_in_data(x_data), .s_in_tag(x_tag), .s_in_valid(x_valid),
    .s_in_lccnt(x_lccnt), .s_in_last(x_last), .s_in_ready(x_ready),
    .s_in_nxt_valid(x_nxt_valid), .s_in_nxt_lccnt(x_nxt_lccnt), .s_in_nxt_last(x_nxt_last),
    .m_out_data(m_out_data), .m_out_tag(m_out_tag), .m_out_valid(m_out_valid),
    .m_out_last(m_out_last), .m_out_ready(m_out_ready)
);

integer errors     = 0;
integer seed       = SEED;
integer src_prob   = 100;   // %  source offers a beat
integer sink_prob  = 100;   // %  m_out_ready
integer last_prob  = 0;     // per mille, synthetic source
integer short_prob = 0;     // %  of last beats that produce a single word
integer pkt_max    = 4;     // max packet length in words, unpacker source
reg     src_en     = 1'b0;
integer src_left   = 0;     // beats still to generate
integer cycle      = 0;
integer pkt_words  = 0;     // words left in the open packet (unpacker source)

wire [C_WIDTH:0] e_eff = (cfg_expand < SKIP_LOW_BITS) ? SKIP_LOW_BITS : cfg_expand;

task automatic fail(input [8*64-1:0] what);
begin
    errors = errors + 1;
    if (errors <= 20)
        $display("ERROR @%0t cycle %0d cfg_expand=%0d E=%0d: %0s", $time, cycle, cfg_expand, e_eff, what);
end
endtask

always @(posedge clk) begin
    cycle <= cycle + 1;
    m_out_ready <= ($unsigned($random(seed)) % 100) < sink_prob;
end

// ---------------------------------------------------------------------------
// Sources
// ---------------------------------------------------------------------------
reg                  fmt12   = 1'b0;
reg                  lbcnt_full = 1'b0;
reg                  fmt16x3 = 1'b0;

generate if (SRC_UNPACKER == 0) begin : g_syn
    // staging register p_* is the lookahead, s_* the presented beat
    reg                  p_valid, s_valid;
    reg [W-1:0]          p_data,  s_data;
    reg [TAG_WIDTH-1:0]  p_tag,   s_tag;
    reg                  p_last,  s_last;
    reg [C_WIDTH-1:0]    p_lccnt, s_lccnt;

    task automatic gen;
        integer l;
        reg [W-1:0] d;
    begin
        if (src_en && src_left > 0 && ($unsigned($random(seed)) % 100) < src_prob) begin
            src_left = src_left - 1;
            for (l = 0; l < CH_COUNT; l = l + 1)
                d[l * DATA_WIDTH +: DATA_WIDTH] = $unsigned($random(seed));
            p_valid <= 1'b1;
            p_data  <= d;
            p_tag   <= $unsigned($random(seed));
            if (($unsigned($random(seed)) % 1000) < last_prob) begin
                p_last  <= 1'b1;
                if (($unsigned($random(seed)) % 100) < short_prob)
                    p_lccnt <= $unsigned($random(seed)) % (1 << e_eff);   // single word
                else
                    p_lccnt <= $unsigned($random(seed)) % CH_COUNT;
            end else begin
                p_last  <= 1'b0;
                p_lccnt <= $unsigned($random(seed));                      // don't care
            end
        end else begin
            p_valid <= 1'b0;
            p_data  <= {W{1'bx}};
            p_tag   <= {TAG_WIDTH{1'bx}};
            p_last  <= 1'bx;
            p_lccnt <= {C_WIDTH{1'bx}};
        end
    end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            p_valid <= 1'b0;
            s_valid <= 1'b0;
        end else if (!s_valid || x_ready) begin
            s_valid <= p_valid;
            s_data  <= p_data;
            s_tag   <= p_tag;
            s_last  <= p_last;
            s_lccnt <= p_lccnt;
            gen;
        end else if (!p_valid) begin
            gen;   // lookahead may become valid while s_in is stalled
        end
    end

    assign x_data      = s_data;
    assign x_tag       = s_tag;
    assign x_valid     = s_valid;
    assign x_last      = s_last;
    assign x_lccnt     = s_lccnt;
    assign x_nxt_valid = p_valid;
    assign x_nxt_last  = p_last;
    assign x_nxt_lccnt = p_lccnt;
end else begin : g_unp
    // random packets into the real data_unpacker2
    localparam integer BB = 2 * CH_COUNT;   // bytes per input word

    reg  [CH_COUNT*16-1:0] u_data;
    reg  [TAG_WIDTH-1:0]   u_tag;
    reg                    u_valid;
    reg                    u_last;
    reg  [C_WIDTH:0]       u_lbcnt;
    wire                   u_ready;

    integer pkt_lbcnt = 0;
    reg [TAG_WIDTH-1:0] pkt_tag;

    task automatic new_packet;
        integer s, bytes, unit;
    begin
        // packet length in bytes, multiple of a complex sample
        // 12-bit: 3 bytes per sample pair (or IQ); 16-bit: 2 bytes/sample
        unit  = fmt12 ? 3 : (SKIP_LOW_BITS > 0) ? 4 : 2;
        bytes = unit * (1 + $unsigned($random(seed)) % ((pkt_max * BB) / unit));
        pkt_words = (bytes + BB - 1) / BB;
        pkt_lbcnt = (bytes - 1) % BB;
        pkt_tag   = $unsigned($random(seed));
    end
    endtask

    task automatic gen;
        integer l;
    begin
        // an open packet is always finished, even past the end of a phase
        if (src_en && (src_left > 0 || pkt_words != 0) && ($unsigned($random(seed)) % 100) < src_prob) begin
            if (src_left > 0) src_left = src_left - 1;
            if (pkt_words == 0)
                new_packet;
            for (l = 0; l < CH_COUNT; l = l + 1)
                u_data[l * 16 +: 16] <= $unsigned($random(seed));
            u_valid <= 1'b1;
            u_tag   <= pkt_tag;
            u_last  <= (pkt_words == 1);
            // like data_packeter_rb: every beat of a packet carries the
            // packet's final byte count (+lbcnt_full: BB-1 on non-last beats)
            u_lbcnt <= (pkt_words == 1 || !lbcnt_full) ? pkt_lbcnt : BB - 1;
            pkt_words = pkt_words - 1;
        end else begin
            u_valid <= 1'b0;
            u_last  <= 1'bx;
            u_lbcnt <= {(C_WIDTH+1){1'bx}};
        end
    end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            u_valid   <= 1'b0;
            pkt_words  = 0;
        end else if (!u_valid || u_ready) begin
            gen;
        end
    end

    data_unpacker2 #(
        .DATA_WIDTH(16), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH), .COMPACT_3X16(1)
    ) unpacker (
        .rst(rst), .clk(clk),
        .cfg_mode_12(fmt12), .cfg_mode_3x16(fmt16x3),
        .s_in_data(u_data), .s_in_tag(u_tag), .s_in_valid(u_valid),
        .s_in_last(u_last), .s_in_lbcnt(u_lbcnt), .s_in_ready(u_ready),
        .m_out_data(x_data), .m_out_tag(x_tag), .m_out_valid(x_valid),
        .m_out_last(x_last), .m_out_lccnt(x_lccnt), .m_out_ready(x_ready),
        .m_out_nxt_lccnt(x_nxt_lccnt), .m_out_nxt_last(x_nxt_last),
        .m_out_nxt_valid(x_nxt_valid)
    );
end endgenerate

// ---------------------------------------------------------------------------
// Lookahead contract monitor
// ---------------------------------------------------------------------------
reg                 la_armed = 1'b0;    // 0 in the first cycle after reset
reg                 la_replace;
reg                 la_nv, la_nl;
reg  [C_WIDTH-1:0]  la_nlc;

wire la_nxt_single = x_nxt_valid && x_nxt_last && ((x_nxt_lccnt >> e_eff) == 0);
wire la_cur_single = x_valid     && x_last     && ((x_lccnt     >> e_eff) == 0);
reg  la_prev_nxt_single;

integer la_exact_err  = 0;
integer la_min_err    = 0;

always @(posedge clk) begin
    if (rst) begin
        la_armed <= 1'b0;
    end else begin
        if (!la_armed) begin
            if (x_valid !== 1'b0)
                fail("s_in_valid in the first cycle after reset");
        end else if (la_replace) begin
            if (x_valid !== la_nv ||
                (x_valid && x_last !== la_nl) ||
                (x_valid && x_last && x_lccnt !== la_nlc)) begin
                la_exact_err = la_exact_err + 1;
                if (la_exact_err <= 5)
                    $display("WARN  @%0t lookahead not exact: nxt v/l/lc=%b/%b/%0d, got %b/%b/%0d",
                             $time, la_nv, la_nl, la_nlc, x_valid, x_last, x_lccnt);
            end
            // the expander ignores the lookahead in pass-through (E == log2(CH))
            if (e_eff < C_WIDTH && la_cur_single !== la_prev_nxt_single) begin
                la_min_err = la_min_err + 1;
                fail(la_cur_single ? "single-word last beat not announced by s_in_nxt_*"
                                   : "s_in_nxt_* announced a single-word last beat that did not arrive");
            end
        end
        la_armed           <= 1'b1;
        la_replace         <= !x_valid || x_ready;
        la_nv              <= x_nxt_valid;
        la_nl              <= x_nxt_last;
        la_nlc             <= x_nxt_lccnt;
        la_prev_nxt_single <= la_nxt_single;
    end
end

// ---------------------------------------------------------------------------
// Scoreboard
// ---------------------------------------------------------------------------
reg  [W-1:0]         q_data [0:QSZ-1];
reg                  q_last [0:QSZ-1];
reg  [TAG_WIDTH-1:0] q_tag  [0:QSZ-1];
integer              q_wr = 0, q_rd = 0, q_cnt = 0;

integer beats      = 0;     // beats seen on s_in
integer words_exp  = 0;
integer words_recv = 0;
integer singles    = 0;     // single-word last beats accepted
integer singles_b2b = 0;    // ... accepted the cycle after a previous beat
reg     prev_in_hs = 1'b0;

reg                  o_pv;
reg  [W-1:0]         o_pdata;
reg                  o_plast;
reg  [TAG_WIDTH-1:0] o_ptag;

integer k, l, n;
reg [W-1:0] wd;
reg [W-1:0] lane_mask;
always @(*) begin
    lane_mask = {W{1'b0}};
    for (l = 0; l < CH_COUNT; l = l + 1)
        if (l < (1 << e_eff))
            lane_mask[l * DATA_WIDTH +: DATA_WIDTH] = {DATA_WIDTH{1'b1}};
end

always @(posedge clk) begin
    if (rst) begin
        q_wr = 0; q_rd = 0; q_cnt = 0;
        o_pv       <= 1'b0;
        prev_in_hs <= 1'b0;
    end else begin
        if (m_out_valid === 1'bx) fail("m_out_valid is X");
        if (x_valid && x_ready === 1'bx) fail("s_in_ready is X");
        if (x_ready === 1'b1 && !m_out_ready) fail("s_in_ready without m_out_ready");

        // a new beat appears on s_in: expected words
        if (la_armed && la_replace && x_valid) begin
            beats = beats + 1;
            n = x_last ? (x_lccnt >> e_eff) + 1 : (CH_COUNT >> e_eff);
            for (k = 0; k < n; k = k + 1) begin
                wd = {W{1'b0}};
                for (l = 0; l < CH_COUNT; l = l + 1)
                    if (l < (1 << e_eff))
                        wd[l * DATA_WIDTH +: DATA_WIDTH] = x_data[((k << e_eff) + l) * DATA_WIDTH +: DATA_WIDTH];
                if (q_cnt == QSZ) begin
                    fail("scoreboard overflow");
                end else begin
                    q_data[q_wr] = wd;
                    q_last[q_wr] = x_last && (k == n - 1);
                    q_tag[q_wr]  = x_tag;
                    q_wr  = (q_wr + 1) % QSZ;
                    q_cnt = q_cnt + 1;
                    words_exp = words_exp + 1;
                end
            end
        end

        if (x_valid && x_ready) begin
            if (la_cur_single) begin
                singles = singles + 1;
                if (prev_in_hs) singles_b2b = singles_b2b + 1;
            end
        end
        prev_in_hs <= x_valid && x_ready;

        // output side
        if (o_pv) begin
            if (m_out_valid !== 1'b1)               fail("m_out_valid dropped while stalled");
            else if ((m_out_data & lane_mask) !== o_pdata ||
                     m_out_last !== o_plast || m_out_tag !== o_ptag)
                                                     fail("m_out changed while stalled");
        end
        o_pv    <= m_out_valid && !m_out_ready;
        o_pdata <= m_out_data & lane_mask;
        o_plast <= m_out_last;
        o_ptag  <= m_out_tag;

        if (m_out_valid && m_out_ready) begin
            words_recv = words_recv + 1;
            if (q_cnt == 0) begin
                fail("unexpected output word");
            end else begin
                if ((m_out_data & lane_mask) !== q_data[q_rd]) begin
                    fail("output data mismatch");
                    if (errors <= 20)
                        $display("       expected %h got %h", q_data[q_rd], m_out_data & lane_mask);
                end
                if (m_out_last !== q_last[q_rd]) fail("output last mismatch");
                if (m_out_tag  !== q_tag[q_rd])  fail("output tag mismatch");
                q_rd  = (q_rd + 1) % QSZ;
                q_cnt = q_cnt - 1;
            end
        end
    end
end

// ---------------------------------------------------------------------------
// Sequencing
// ---------------------------------------------------------------------------
task automatic run_phase(input integer sp, input integer kp, input integer lp,
                         input integer shp, input integer pm);
    integer t, quiet;
begin
    @(negedge clk);
    src_prob   = sp;
    sink_prob  = kp;
    last_prob  = lp;
    short_prob = shp;
    pkt_max    = pm;
    src_left   = NUM_BEATS;
    src_en     = 1'b1;
    t = 0;
    quiet = 0;
    while (quiet < 16 && t < NUM_BEATS * 64) begin
        @(negedge clk);
        t = t + 1;
        quiet = (src_left != 0 || pkt_words != 0 || x_valid || q_cnt != 0 || m_out_valid) ? 0 : quiet + 1;
        if (src_left == 0) sink_prob = (kp < 50) ? 50 : kp;
    end
    if (t >= NUM_BEATS * 64)
        fail("phase timeout (deadlock?)");
    src_en = 1'b0;
    repeat (4) @(negedge clk);
end
endtask

task automatic run_mode(input integer cfg);
begin
    @(negedge clk);
    rst = 1'b1;
    src_en = 1'b0;
    cfg_expand = cfg;
    repeat (4) @(negedge clk);
    rst = 1'b0;
    if (SRC_UNPACKER == 0) begin
        //         src sink last  short
        run_phase(100, 100,  200,   50, 0);
        run_phase( 70,  60,  300,   50, 0);
        run_phase(100,  30,  500,   80, 0);
        run_phase( 30, 100,  500,   80, 0);
        run_phase(100, 100, 1000,  100, 0);   // back-to-back single-word beats
        run_phase(100, 100, 1000,   50, 0);
        run_phase( 50,  50, 1000,  100, 0);
        run_phase( 90,  90,  700,   70, 0);
    end else begin
        //         src sink           pkt_max
        run_phase(100, 100, 0, 0, 1);         // single-word packets, full rate
        run_phase(100, 100, 0, 0, 3);
        run_phase( 70,  60, 0, 0, 4);
        run_phase(100,  30, 0, 0, 2);
        run_phase( 40, 100, 0, 0, 2);
    end
end
endtask

integer cfg, fm;
initial begin
    if ($test$plusargs("lbcnt_full")) lbcnt_full = 1'b1;
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_data_expander.vcd");
        $dumpvars(0, tb_data_expander);
    end
    for (fm = 0; fm < ((SRC_UNPACKER != 0) ? 3 : 1); fm = fm + 1) begin
        fmt12   = (fm >= 1);
        fmt16x3 = (fm == 2);
        for (cfg = 0; cfg <= C_WIDTH; cfg = cfg + 1) begin
            run_mode(cfg);
            $display("fmt=%0d cfg_expand=%0d E=%0d: beats=%0d words=%0d/%0d singles=%0d (back-to-back %0d)",
                     fm, cfg, e_eff, beats, words_recv, words_exp, singles, singles_b2b);
            if (words_recv != words_exp) fail("lost output words");
        end
    end
    $display("lookahead: exact mismatches=%0d minimal-contract violations=%0d", la_exact_err, la_min_err);
    if (errors == 0) $display("PASS");
    else             $display("FAIL: %0d errors", errors);
    $finish;
end

endmodule

`default_nettype wire
