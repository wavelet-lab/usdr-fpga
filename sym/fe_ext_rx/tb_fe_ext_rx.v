// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for the complete fe_ext_rx RX path, built on
// sym/lib/fe_ext_rx_tb_lib.v (command driver, reference model/scoreboard,
// AXI-S checkers).
//
// For every packing mode (16 / 12 / 3x16 when RAW_CHANS % 8 == 0) and every
// compaction (2^chcnt lanes per input word) a scenario
//   reset -> ferx_conf (random realisable channel map, random burst size)
//   -> ferx_start -> traffic phases -> drain
// is run. Phases: full rate + fast DMA (no skip allowed), random source,
// slow DMA (FIFO-full burst skipping), stream stop/start, and a throttled
// scenario per mode.
//
// Checked: every RAM write (address, data, keep, last) against the reference
// model, burst commit/skip, fifo_burst_avail_z, RAM content at DMA release
// (no overwrite of unreleased bursts), AXI-S stability of the internal links
// burster->shuffle->compacter->packer, and that s_in_ready is never low for
// two consecutive cycles (single-cycle packer flush stall only).
`timescale 1ns / 1ps
`default_nettype none

module tb_fe_ext_rx;

parameter integer RAW_CHANS      = 4;
parameter integer RAM_ADDR_WIDTH = 13;
parameter integer SEED           = 1;
parameter integer PHASE_BURSTS   = 10;    // bursts per traffic phase

localparam integer W      = 16 * RAW_CHANS;
localparam integer DBITS  = $clog2(RAW_CHANS) + 1;
localparam integer CHB    = $clog2(RAW_CHANS);
localparam integer PB     = 6;

reg clk = 1'b0;
always #2 clk = ~clk;

reg rst       = 1'b1;
reg rst_dma   = 1'b1;
reg timer_rst = 1'b1;

reg  [W-1:0] s_in_data  = {W{1'bx}};
reg          s_in_valid = 1'b0;
wire         s_in_ready;

wire                              m_rxfe_tvalid;
wire [RAM_ADDR_WIDTH-1:DBITS]     m_rxfe_taddr;
wire [W-1:0]                      m_rxfe_tdata;
wire [W/8-1:0]                    m_rxfe_tkeep;
wire                              m_rxfe_tlast;

wire [31:0] cmd_data;
wire        cmd_valid;
wire        cmd_ready;

wire [RAM_ADDR_WIDTH-PB:0] fifo_burst_avail_z;
reg                        fifo_burst_release = 1'b0;
wire                       fifo_burst_skip;
wire                       fifo_burst_fill;
wire                       o_running;

fe_ext_rx #(
    .BUFFER_SIZE_ADDR(RAM_ADDR_WIDTH),
    .DATA_WIDTH(16),
    .RAW_CHANS(RAW_CHANS)
) dut (
    .rst(rst), .clk(clk),
    .s_in_data(s_in_data), .s_in_valid(s_in_valid), .s_in_ready(s_in_ready),
    .o_enable(), .o_tstp(), .o_running(o_running), .o_ch_enabled(),
    .m_rxfe_tvalid(m_rxfe_tvalid), .m_rxfe_taddr(m_rxfe_taddr), .m_rxfe_tdata(m_rxfe_tdata),
    .m_rxfe_tkeep(m_rxfe_tkeep), .m_rxfe_tlast(m_rxfe_tlast),
    .cfg_mlowmrk(2'b00),
    .fifo_burst_clk(clk), .fifo_burst_rst(rst_dma),
    .s_fifo_burst_cmd_data(cmd_data), .s_fifo_burst_cmd_valid(cmd_valid), .s_fifo_burst_cmd_ready(cmd_ready),
    .fifo_burst_timer_rst(timer_rst),
    .fifo_burst_avail_z(fifo_burst_avail_z), .fifo_burst_release(fifo_burst_release),
    .fifo_burst_skip(fifo_burst_skip), .fifo_burst_fill(fifo_burst_fill),
    .fifo_burst_mlowmrk()
);

fe_ext_rx_ctl #(.RAW_CHANS(RAW_CHANS), .RAM_ADDR_WIDTH(RAM_ADDR_WIDTH)) ctl (
    .clk(clk), .cmd_data(cmd_data), .cmd_valid(cmd_valid), .cmd_ready(cmd_ready),
    .cfg_burst_sps(), .cfg_mode_12(), .cfg_mode_3x16(), .cfg_chcnt(), .cfg_burst_bytes(),
    .cfg_burst_words(), .cfg_capacity(), .cfg_throttle(), .cfg_tsend(), .cfg_tskip(), .cfg_src()
);

fe_ext_rx_sb #(.RAW_CHANS(RAW_CHANS), .RAM_ADDR_WIDTH(RAM_ADDR_WIDTH)) sb (
    .clk(clk), .rst(rst),
    .cfg_burst_sps(ctl.cfg_burst_sps), .cfg_mode_12(ctl.cfg_mode_12), .cfg_mode_3x16(ctl.cfg_mode_3x16),
    .cfg_chcnt(ctl.cfg_chcnt), .cfg_burst_bytes(ctl.cfg_burst_bytes), .cfg_burst_words(ctl.cfg_burst_words),
    .cfg_throttle(ctl.cfg_throttle), .cfg_tsend(ctl.cfg_tsend), .cfg_tskip(ctl.cfg_tskip), .cfg_src(ctl.cfg_src),
    .s_in_data(s_in_data), .s_in_valid(s_in_valid), .s_in_ready(s_in_ready), .o_running(o_running),
    .m_rxfe_tvalid(m_rxfe_tvalid), .m_rxfe_taddr(m_rxfe_taddr), .m_rxfe_tdata(m_rxfe_tdata),
    .m_rxfe_tkeep(m_rxfe_tkeep), .m_rxfe_tlast(m_rxfe_tlast),
    .fifo_burst_avail_z(fifo_burst_avail_z), .fifo_burst_release(fifo_burst_release),
    .fifo_burst_skip(fifo_burst_skip), .fifo_burst_fill(fifo_burst_fill)
);

// internal AXI-S links
fe_axis_chk #(.W(W + 1), .NAME("burster->shuffle")) chk_burster (
    .clk(clk), .rst(dut.burster_rst), .valid(dut.burster_valid), .ready(dut.burster_ready),
    .payload({dut.burster_last, dut.burster_data}), .allow_drop(!dut.rx_stream_active));
fe_axis_chk #(.W(W + 1), .NAME("shuffle->compacter")) chk_shuffle (
    .clk(clk), .rst(dut.burster_rst), .valid(dut.shuffle_valid), .ready(dut.shuffle_ready),
    .payload({dut.shuffle_last, dut.shuffle_data}), .allow_drop(1'b0));
fe_axis_chk #(.W(W + RAW_CHANS + 1), .NAME("compacter->packer")) chk_compact (
    .clk(clk), .rst(dut.burster_rst), .valid(dut.compact_valid), .ready(dut.compact_ready),
    .payload({dut.compact_keep, dut.compact_last, dut.compact_data}), .allow_drop(1'b0));

integer errors = 0;
integer seed   = SEED;

function integer rnd;
    input integer m;
    begin
        rnd = ($random(seed) & 32'h7fffffff) % m;
    end
endfunction

// s_in_ready low for two cycles in a row while streaming
reg ready_q = 1'b1;
always @(posedge clk) begin
    if (!rst && o_running && !dut.burster_rst && !s_in_ready && !ready_q) begin
        errors = errors + 1;
        if (errors <= 10)
            $display("%0t: ERROR: s_in_ready low for two consecutive cycles", $time);
    end
    ready_q <= s_in_ready || rst;
end

// ---------------------------------------------------------------------------
// source (AXI-S compliant) and DMA
// ---------------------------------------------------------------------------
integer src_prob = 100;
integer rel_prob = 100;
reg     src_en   = 1'b0;
reg     rel_en   = 1'b0;
reg     in_acc;
integer i;

always @(posedge clk) begin
    in_acc = s_in_valid && s_in_ready;
    #1;
    if (!s_in_valid || in_acc) begin
        if (src_en && rnd(100) < src_prob) begin
            s_in_valid <= 1'b1;
            for (i = 0; i < W; i = i + 32)
                s_in_data[i +: 32] <= $random(seed);
        end else begin
            s_in_valid <= 1'b0;
            s_in_data  <= {W{1'bx}};
        end
    end
    fifo_burst_release <= rel_en && sb.outstanding > 0 && rnd(100) < rel_prob;
end

// ---------------------------------------------------------------------------
// scenarios
// ---------------------------------------------------------------------------
// random channel map realisable by data_shuffle2 for 2^chcnt lanes per word
function [255:0] rnd_chuse;
    input integer chcnt;
    integer e, f, q;
    reg [RAW_CHANS-1:0] s0;
    reg [RAW_CHANS/2*8-1:0] pairs;
    begin
        e  = 1 << chcnt;
        rnd_chuse = 0;
        s0 = 0;
        for (f = 0; f < RAW_CHANS; f = f + 1)
            s0[f] = rnd(2);
        if (e == 1) begin
            rnd_chuse[7:0] = rnd(RAW_CHANS);
        end else begin
            for (f = 0; f < e; f = f + 1) begin
                if ((f & 1) == 0)
                    q = rnd(RAW_CHANS / 2);
                rnd_chuse[8 * f +: 8] = (2 * q + (f & 1)) ^ s0[2 * q + (f & 1)];
            end
        end
    end
endfunction

task wait_bursts;
    input integer n;
    integer target, to;
    begin
        target = sb.bursts + n;
        to = 0;
        while (sb.bursts < target && to < 400000) begin
            @(posedge clk);
            to = to + 1;
        end
        if (sb.bursts < target) begin
            errors = errors + 1;
            $display("%0t: ERROR: timeout waiting for bursts (%0d/%0d)", $time, sb.bursts, target);
        end
    end
endtask

task run_scenario;
    input        mode_12;
    input        mode_3x16;
    input [3:0]  chcnt;
    input [31:0] sps;
    input [31:0] cap;
    input        throttle;
    input [255:0] chuse;
    integer to, k, skips0;
    begin
        // reset everything, configure while the burster is held in reset
        src_en = 0; rel_en = 0;
        rst = 1; rst_dma = 1; timer_rst = 1;
        repeat (4) @(posedge clk);
        #1 rst = 0; rst_dma = 0;
        ctl.ferx_conf_cap(sps, mode_12, mode_3x16, chcnt, chuse, cap);
        if (throttle)
            ctl.ferx_throttle(1'b1, rnd(3), rnd(3));
        sb.sb_start;
        timer_rst = 0;
        ctl.ferx_start;

        // 1: full rate, fast DMA - nothing may be skipped
        src_en = 1; src_prob = 100; rel_en = 1; rel_prob = 100;
        skips0 = sb.skips;
        wait_bursts(PHASE_BURSTS);
        if (sb.skips != skips0 && cap == 0) begin
            errors = errors + 1;
            $display("%0t: ERROR: bursts skipped with a fast DMA", $time);
        end
        // 2: random source
        src_prob = 50;
        wait_bursts(PHASE_BURSTS);
        // 3: slow DMA - FIFO full, bursts skipped
        src_prob = 100; rel_prob = 3;
        wait_bursts(2 * PHASE_BURSTS);
        // 4: stop / start the stream at random points
        rel_prob = 50;
        for (k = 0; k < 4; k = k + 1) begin
            repeat (rnd(4 * (sps + 2))) @(posedge clk);
            ctl.ferx_stop;
            repeat (rnd(20)) @(posedge clk);
            ctl.ferx_start;
        end
        wait_bursts(PHASE_BURSTS);

        // drain: complete bursts must all be resolved, DMA releases all
        src_en = 0; rel_prob = 100;
        to = 0;
        while ((sb.pending(0) != 0 || sb.outstanding != 0) && to < 100000) begin
            @(posedge clk);
            to = to + 1;
        end
        if (sb.pending(0) != 0 || sb.outstanding != 0) begin
            errors = errors + 1;
            $display("%0t: ERROR: drain timeout: %0d bursts pending, %0d unreleased", $time, sb.pending(0), sb.outstanding);
        end
        sb.sb_stop;
        $display("  mode %-4s lanes %2d sps %4d cap %3d%s: %5d words, %4d bursts, %4d committed, %4d skipped",
                 !mode_12 ? "16" : mode_3x16 ? "3x16" : "12", 1 << chcnt, sps + 1, ctl.cfg_capacity,
                 throttle ? " throttled" : "", sb.words_in, sb.bursts, sb.commits, sb.skips);
    end
endtask

function [31:0] rnd_sps;
    input integer chcnt;
    integer lim;
    begin
        lim = (1 << (RAM_ADDR_WIDTH - 2)) / (1 << chcnt);   // burst <= RAM / 2
        if (lim > 1000) lim = 1000;
        case (rnd(3))
        0: rnd_sps = rnd(4);
        1: rnd_sps = rnd(40);
        default: rnd_sps = rnd(lim);
        endcase
    end
endfunction

integer m, c, mode_12, mode_3x16, rep;
initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_fe_ext_rx.vcd");
        $dumpvars(0, tb_fe_ext_rx);
    end
    $display("fe_ext_rx: RAW_CHANS=%0d RAM_ADDR_WIDTH=%0d", RAW_CHANS, RAM_ADDR_WIDTH);

    // directed: pairs moved and swapped (mis-programmed by the old ferx_conf)
    if (RAW_CHANS >= 4)
        run_scenario(0, 0, 2, 15, 0, 0, {8'd0, 8'd1, 8'd3, 8'd2});

    for (m = 0; m < 3; m = m + 1) begin
        mode_12   = (m != 0);
        mode_3x16 = (m == 2);
        if (!(mode_3x16 && RAW_CHANS % 8 != 0))
            for (c = (mode_3x16 ? 3 : 0); c <= CHB; c = c + 1)
                for (rep = 0; rep < 2; rep = rep + 1)
                    run_scenario(mode_12, mode_3x16, c, rnd_sps(c), rep ? 2 : 0, 0, rnd_chuse(c));
        if (!(mode_3x16 && RAW_CHANS % 8 != 0))
            run_scenario(mode_12, mode_3x16, CHB, rnd_sps(CHB), 0, 1, rnd_chuse(CHB));
    end

    if (chk_burster.notes)
        $display("NOTE: burster->shuffle valid dropped while stalled by a stream stop %0d time(s)", chk_burster.notes);
    errors = errors + ctl.errors + sb.errors + chk_burster.errors + chk_shuffle.errors + chk_compact.errors;
    if (errors == 0)
        $display("PASS");
    else
        $display("FAIL: %0d errors", errors);
    $finish;
end

endmodule

`default_nettype wire
