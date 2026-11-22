// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for data_compacter.
//
// Expected behaviour (as used in fe_ext_rx: shuffle -> compacter -> packer):
//   cfg_compact = c selects K = 2^c active lanes per input word, so
//   N = CH_COUNT / K input words are merged into one output word.
//   Input word number s (0..N-1) of a group contributes lanes [s*K +: K]
//   (lane positions are kept, no shifting - the shuffle in front of the
//   compacter puts the channels into place). A group is closed early by
//   s_in_last; the output then carries keep only for the lanes written.
//   Output tag/last are those of the closing input word.
//
// Checked every cycle:
//  * output words / keep / last / tag against a scoreboard reference model
//  * data compared on every lane with keep set
//  * AXI-S master stability (valid, data, keep, last, tag held while stalled)
//  * no X on valid/keep, nor on kept data lanes / last / tag while valid
//  * s_in_ready == m_out_ready (pass-through back-pressure)
//  * at most one completed group in flight (1-cycle latency, no buffering)
// and at the end of every mode: every completed group has been delivered.
`timescale 1ns / 1ps
`default_nettype none

module tb_data_compacter;

parameter integer DATA_WIDTH = 16;
parameter integer CH_COUNT   = 4;
parameter integer TAG_WIDTH  = 2;
parameter integer NUM_WORDS  = 3000;   // input words per mode and phase
parameter integer SEED       = 1;

localparam integer C_WIDTH = $clog2(CH_COUNT);
localparam integer CFGW    = (C_WIDTH > 0) ? C_WIDTH : 1;
localparam integer W       = CH_COUNT * DATA_WIDTH;
localparam integer QSZ     = 64;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

reg  [CFGW-1:0]      cfg_compact = 0;
reg  [W-1:0]         s_in_data   = {W{1'bx}};
reg  [TAG_WIDTH-1:0] s_in_tag    = {TAG_WIDTH{1'bx}};
reg                  s_in_valid  = 1'b0;
reg                  s_in_last   = 1'bx;
wire                 s_in_ready;

wire [W-1:0]         m_out_data;
wire [TAG_WIDTH-1:0] m_out_tag;
wire                 m_out_valid;
wire                 m_out_last;
wire [CH_COUNT-1:0]  m_out_keep;
reg                  m_out_ready = 1'b0;

data_compacter #(.DATA_WIDTH(DATA_WIDTH), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH)) dut (
    .rst(rst), .clk(clk),
    .cfg_compact(cfg_compact),
    .s_in_data(s_in_data), .s_in_tag(s_in_tag), .s_in_valid(s_in_valid),
    .s_in_last(s_in_last), .s_in_ready(s_in_ready),
    .m_out_data(m_out_data), .m_out_tag(m_out_tag), .m_out_valid(m_out_valid),
    .m_out_last(m_out_last), .m_out_keep(m_out_keep), .m_out_ready(m_out_ready)
);

integer errors    = 0;
integer seed      = SEED;
integer src_prob  = 100;
integer sink_prob = 100;
integer last_prob = 0;      // per mille
reg     src_en    = 1'b0;
reg     sink_en   = 1'b0;
integer sent      = 0;      // input words accepted
integer recv      = 0;      // output words accepted
integer groups    = 0;      // groups completed by the model
integer partial   = 0;      // groups closed early by last
integer src_limit = 0;

task automatic fail;
    input [8*96-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("[%0t] ERROR: mode %0d: %0s (in=%0d out=%0d)", $time, cfg_compact, msg, sent, recv);
    end
endtask

function automatic integer rnd;
    input integer m;
    begin
        rnd = ($random(seed) & 32'h7fffffff) % m;
    end
endfunction

function automatic [W-1:0] rnd_word;
    input integer dummy;
    integer i;
    begin
        for (i = 0; i < W; i = i + 32)
            rnd_word = {rnd_word, $random(seed)};
    end
endfunction

// ---------------------------------------------------------------------------
// Reference model
// ---------------------------------------------------------------------------
reg [W-1:0]         acc_data;
reg [CH_COUNT-1:0]  acc_keep;
integer             acc_stage;

reg [W-1:0]         q_data [0:QSZ-1];
reg [CH_COUNT-1:0]  q_keep [0:QSZ-1];
reg                 q_last [0:QSZ-1];
reg [TAG_WIDTH-1:0] q_tag  [0:QSZ-1];

task automatic model_reset;
    begin
        acc_data  = {W{1'bx}};
        acc_keep  = {CH_COUNT{1'b0}};
        acc_stage = 0;
    end
endtask

task automatic model_push;
    input [W-1:0]         d;
    input                 l;
    input [TAG_WIDTH-1:0] t;
    integer k, n, j, ln;
    begin
        k = 1 << cfg_compact;
        n = CH_COUNT / k;
        for (j = 0; j < k; j = j + 1) begin
            ln = acc_stage * k + j;
            acc_data[ln * DATA_WIDTH +: DATA_WIDTH] = d[ln * DATA_WIDTH +: DATA_WIDTH];
            acc_keep[ln] = 1'b1;
        end
        if (acc_stage == n - 1 || l) begin
            if (groups - recv >= QSZ)
                fail("scoreboard overflow");
            q_data[groups % QSZ] = acc_data;
            q_keep[groups % QSZ] = acc_keep;
            q_last[groups % QSZ] = l;
            q_tag [groups % QSZ] = t;
            if (acc_stage != n - 1)
                partial = partial + 1;
            groups = groups + 1;
            model_reset;
        end else begin
            acc_stage = acc_stage + 1;
        end
    end
endtask

// ---------------------------------------------------------------------------
// Monitor (samples before the edge)
// ---------------------------------------------------------------------------
reg                 prev_valid = 1'b0;
reg                 prev_ready = 1'b0;
reg [W-1:0]         prev_data;
reg [CH_COUNT-1:0]  prev_keep;
reg                 prev_last;
reg [TAG_WIDTH-1:0] prev_tag;
integer             i;
reg                 lane_err;
reg                 completed_q = 1'b0;
integer             groups_q;

always @(posedge clk) begin
    if (!rst) begin
        if (^{m_out_valid, s_in_ready} === 1'bx)
            fail("X on m_out_valid / s_in_ready");
        if (s_in_ready !== m_out_ready)
            fail("s_in_ready != m_out_ready");

        if (m_out_valid) begin
            if (^{m_out_keep, m_out_last, m_out_tag} === 1'bx)
                fail("X on keep/last/tag while m_out_valid");
            if (m_out_keep == 0)
                fail("valid output with empty keep");
            for (i = 0; i < CH_COUNT; i = i + 1)
                if (m_out_keep[i] && ^m_out_data[i * DATA_WIDTH +: DATA_WIDTH] === 1'bx)
                    fail("X on kept data lane");
        end

        if (prev_valid && !prev_ready) begin
            if (!m_out_valid)
                fail("m_out_valid dropped while stalled");
            else if (m_out_keep !== prev_keep || m_out_last !== prev_last || m_out_tag !== prev_tag)
                fail("keep/last/tag changed while stalled");
            else begin
                lane_err = 1'b0;
                for (i = 0; i < CH_COUNT; i = i + 1)
                    if (m_out_keep[i] && m_out_data[i * DATA_WIDTH +: DATA_WIDTH] !== prev_data[i * DATA_WIDTH +: DATA_WIDTH])
                        lane_err = 1'b1;
                if (lane_err)
                    fail("data changed while stalled");
            end
        end

        if (m_out_valid && m_out_ready) begin
            if (recv >= groups) begin
                fail("unexpected output word");
            end else begin
                lane_err = 1'b0;
                for (i = 0; i < CH_COUNT; i = i + 1)
                    if (q_keep[recv % QSZ][i] &&
                        m_out_data[i * DATA_WIDTH +: DATA_WIDTH] !== q_data[recv % QSZ][i * DATA_WIDTH +: DATA_WIDTH])
                        lane_err = 1'b1;
                if (m_out_keep !== q_keep[recv % QSZ] || lane_err ||
                    m_out_last !== q_last[recv % QSZ] || m_out_tag !== q_tag[recv % QSZ]) begin
                    fail("output word mismatch");
                    if (errors <= 20) begin
                        $display("        expected keep %b last %b tag %h data %h",
                                 q_keep[recv % QSZ], q_last[recv % QSZ], q_tag[recv % QSZ], q_data[recv % QSZ]);
                        $display("        got      keep %b last %b tag %h data %h",
                                 m_out_keep, m_out_last, m_out_tag, m_out_data);
                    end
                end
            end
            recv = recv + 1;
        end

        // the compacter has a single output register: a completed group must
        // be on the output before the next one can complete
        if (groups - recv > 1)
            fail("more than one completed group pending");
        // latency: a completed group is presented exactly one cycle later,
        // and valid never rises without one
        if (completed_q && !m_out_valid)
            fail("completed group not presented in the next cycle");
        if (!completed_q && m_out_valid && !(prev_valid && !prev_ready))
            fail("m_out_valid without a completed group");

        groups_q = groups;
        if (s_in_valid && s_in_ready) begin
            model_push(s_in_data, s_in_last, s_in_tag);
            sent = sent + 1;
        end
        completed_q <= (groups != groups_q);

        prev_valid <= m_out_valid;
        prev_ready <= m_out_ready;
        prev_data  <= m_out_data;
        prev_keep  <= m_out_keep;
        prev_last  <= m_out_last;
        prev_tag   <= m_out_tag;
    end else begin
        prev_valid  <= 1'b0;
        completed_q <= 1'b0;
    end
end

// ---------------------------------------------------------------------------
// Drivers (AXI-S compliant source: data held until accepted)
// ---------------------------------------------------------------------------
reg in_acc;
always @(posedge clk) begin
    in_acc = s_in_valid && s_in_ready;
    #1;
    if (rst) begin
        s_in_valid  <= 1'b0;
        m_out_ready <= 1'b0;
    end else begin
        if (!s_in_valid || in_acc) begin
            if (src_en && sent + (s_in_valid ? 1 : 0) < src_limit && rnd(100) < src_prob) begin
                s_in_valid <= 1'b1;
                s_in_data  <= rnd_word(0);
                s_in_tag   <= rnd(1 << TAG_WIDTH);
                s_in_last  <= rnd(1000) < last_prob;
            end else begin
                s_in_valid <= 1'b0;
                s_in_data  <= {W{1'bx}};
                s_in_tag   <= {TAG_WIDTH{1'bx}};
                s_in_last  <= 1'bx;
            end
        end
        m_out_ready <= sink_en && rnd(100) < sink_prob;
    end
end

// ---------------------------------------------------------------------------
// Sequence
// ---------------------------------------------------------------------------
task automatic run_phase;
    input integer sp, kp, lp;
    integer to;
    begin
        src_prob  = sp;
        sink_prob = kp;
        last_prob = lp;
        src_limit = sent + NUM_WORDS;
        src_en    = 1'b1;
        sink_en   = 1'b1;
        to = 0;
        while (sent < src_limit && to < NUM_WORDS * 200) begin
            @(posedge clk);
            to = to + 1;
        end
        if (sent < src_limit)
            fail("timeout: source stalled");
    end
endtask

task automatic run_mode;
    input integer mode;
    integer to;
    begin
        // configuration changes only while in reset
        rst         = 1'b1;
        src_en      = 1'b0;
        sink_en     = 1'b0;
        cfg_compact = mode;
        repeat (3) @(posedge clk);
        #2;
        sent = 0; recv = 0; groups = 0; partial = 0;
        model_reset;
        rst = 1'b0;

        run_phase(100, 100,   0);     // full throughput, no early last
        run_phase( 70,  60,  50);     // random handshakes, occasional last
        run_phase(100, 100, 300);     // frequent last at full rate
        run_phase( 40,  90, 1000);    // every word closes a group
        run_phase( 90,  30, 100);     // heavy back-pressure

        // close the open group (if any) with a last word and drain
        last_prob = 1000;
        src_limit = sent + 1;
        sink_prob = 100;
        to = 0;
        while ((sent < src_limit || recv < groups || m_out_valid) && to < 1000) begin
            @(posedge clk);
            to = to + 1;
        end
        src_en = 1'b0;
        repeat (4) @(posedge clk);

        if (recv != groups)
            fail("not all groups delivered");
        $display("mode %0d (K=%0d lanes/word): %0d words in, %0d words out (%0d partial)",
                 mode, 1 << mode, sent, recv, partial);
    end
endtask

integer m;
initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_data_compacter.vcd");
        $dumpvars(0, tb_data_compacter);
    end
    $display("data_compacter: DATA_WIDTH=%0d CH_COUNT=%0d TAG_WIDTH=%0d", DATA_WIDTH, CH_COUNT, TAG_WIDTH);
    for (m = 0; m <= C_WIDTH; m = m + 1)
        run_mode(m);

    if (errors == 0)
        $display("PASS");
    else
        $display("FAIL: %0d errors", errors);
    $finish;
end

endmodule

`default_nettype wire
