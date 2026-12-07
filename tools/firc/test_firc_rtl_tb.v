// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// Test bench of test_firc_rtl.py: two reconf_dsp_fir instances, each with its own microcode,
// AXI-S source and sink, run side by side on the same input samples.
//
// Files, read from / written to the directory the simulation runs in:
//   pad.hex, cmp.hex   configuration streams of instance a / b, one byte per line
//   samples.hex        input samples, 16 bits per line
//   pad.out, cmp.out   output samples of instance a / b, signed decimal
//
// Build parameters of tb: ULTRA_SCALE, BACKPRESSURE, MAXN (room for input samples).
// Run time settings (plusargs): +nin +period +imode +omode +drain +timeout.
// The last line printed is "RESULT timeout=.. alarm_pad=.. alarm_cmp=.. out_pad=.. out_cmp=.. clocks=..".
`timescale 1ns/100ps
// One filter instance with its own microcode, AXI-S source and sink. Outputs go to a file.
module fir_run #(
    parameter ULTRA_SCALE = 1,
    parameter BACKPRESSURE = 1,
    parameter STAGES = 8,
    parameter CFG_BYTES = 1280,
    parameter MAXN = 100,     // room for input samples; the run takes +nin of them
    parameter SEED = 1,
    parameter CFG_FILE = "",
    parameter OUT_FILE = ""
)(
    input clk,
    input rst,
    input cfg_valid,
    input integer cfg_idx,
    output reg done,
    output integer ocnt,
    output reg alarm
);
    reg [7:0]  cfg [0:CFG_BYTES-1];
    reg [15:0] smp [0:MAXN-1];
    // run time settings (plusargs), so that one simulator build serves every run
    integer nin    = 100;     // input samples
    integer period = 2;       // clocks per input sample in imode 1
    integer imode  = 0;       // 0 always valid, 1 one sample per period clocks, 2 random gaps
    integer omode  = 0;       // 0 always ready, 1 random
    integer fd, icnt, credit, tick;
    reg [31:0] lcg;           // own generator: the same stimulus in every simulator
    initial begin
        if ($value$plusargs("nin=%d", nin)) begin end
        if ($value$plusargs("period=%d", period)) begin end
        if ($value$plusargs("imode=%d", imode)) begin end
        if ($value$plusargs("omode=%d", omode)) begin end
        if (nin > MAXN) begin $display("nin %0d is over MAXN %0d", nin, MAXN); $finish; end
        $readmemh(CFG_FILE, cfg);
        $readmemh("samples.hex", smp, 0, nin - 1);
        fd = $fopen(OUT_FILE, "w");
        lcg = SEED; icnt = 0; ocnt = 0; credit = 0; tick = 0; done = 0; alarm = 0;
    end

    reg         ivalid = 1'b0;
    reg  [15:0] idata;
    wire        iready, ovalid;
    wire [15:0] odata;
    reg         oready = 1'b1;
    wire [STAGES-1:0] ovf;

    reconf_dsp_fir #(.IN_WIDTH(16), .CHANS(1), .OUT_WIDTH(16), .CFG_WIDTH(8), .STAGES(STAGES),
                     .BACKPRESSURE(BACKPRESSURE), .HAS_C_PORT(1), .ULTRA_SCALE(ULTRA_SCALE), .ROUNDING(1)) fir (
        .rst(rst), .clk(clk),
        .in_valid(ivalid), .in_data(idata), .in_channel(1'b0), .in_ready(iready),
        .out_valid(ovalid), .out_data(odata), .out_channel(), .out_ready(oready),
        .cfg_valid(cfg_valid), .cfg_data(cfg[cfg_idx < CFG_BYTES ? cfg_idx : 0]),
        .cfg_e_omux({STAGES{1'b0}}), .alarm_ovf(ovf));

    reg go;
    always @(posedge clk) begin
        if (rst) begin
            ivalid <= 1'b0;
        end else begin
            tick = tick + 1;
            if (tick % period == 0) credit = credit + 1;
            if (!ivalid || iready) begin
                if (ivalid && iready) icnt = icnt + 1;
                lcg = lcg * 32'd1664525 + 32'd1013904223;
                go = (icnt < nin) && ((imode == 0) ? 1'b1 : (imode == 1) ? (credit > 0) : ((lcg[31:16] % 100) < 60));
                if (go && imode == 1) credit = credit - 1;
                ivalid <= go;
                idata  <= go ? smp[icnt] : 16'hxxxx;
            end
            lcg = lcg * 32'd1664525 + 32'd1013904223;
            oready <= (omode == 0) ? 1'b1 : ((lcg[31:16] % 100) < 70);
            if (ovalid && oready) begin
                $fdisplay(fd, "%0d", $signed(odata));
                ocnt = ocnt + 1;
            end
            if (|ovf) alarm <= 1'b1;
            if (icnt >= nin) done <= 1'b1;
        end
    end
endmodule

module tb;
    parameter ULTRA_SCALE = 1;
    parameter BACKPRESSURE = 1;
    parameter MAXN = 100;

    reg clk = 1'b0;
    always #4 clk = ~clk;
    reg rst = 1'b1;
    reg cfg_valid = 1'b0;
    integer cfg_idx = 0;
    wire done_a, done_b, alarm_a, alarm_b;
    integer ocnt_a, ocnt_b;
    reg [63:0] drain = 4000, timeout = 4000000, t;
    integer k;

    fir_run #(.ULTRA_SCALE(ULTRA_SCALE), .BACKPRESSURE(BACKPRESSURE), .MAXN(MAXN), .SEED(11),
              .CFG_FILE("pad.hex"), .OUT_FILE("pad.out")) a (
        .clk(clk), .rst(rst), .cfg_valid(cfg_valid), .cfg_idx(cfg_idx),
        .done(done_a), .ocnt(ocnt_a), .alarm(alarm_a));
    fir_run #(.ULTRA_SCALE(ULTRA_SCALE), .BACKPRESSURE(BACKPRESSURE), .MAXN(MAXN), .SEED(23),
              .CFG_FILE("cmp.hex"), .OUT_FILE("cmp.out")) b (
        .clk(clk), .rst(rst), .cfg_valid(cfg_valid), .cfg_idx(cfg_idx),
        .done(done_b), .ocnt(ocnt_b), .alarm(alarm_b));

    initial begin
        if ($value$plusargs("drain=%d", drain)) begin end
        if ($value$plusargs("timeout=%d", timeout)) begin end
        @(posedge clk);
        // the byte index changes away from the clock edge: no race with the filter sampling it
        for (k = 0; k < 1280; k = k + 1) begin
            #1 cfg_idx = k; cfg_valid = 1'b1;
            @(posedge clk);
        end
        #1 cfg_valid = 1'b0;
        #41 rst = 1'b0;
        t = 0;
        while (!(done_a && done_b) && t < timeout) begin @(posedge clk); t = t + 1; end
        for (k = 0; k < drain; k = k + 1) @(posedge clk);
        $display("RESULT timeout=%0d alarm_pad=%0d alarm_cmp=%0d out_pad=%0d out_cmp=%0d clocks=%0d",
                 !(done_a && done_b), alarm_a, alarm_b, ocnt_a, ocnt_b, t);
        $finish;
    end
endmodule
