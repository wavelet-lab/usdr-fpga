// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Random write/read check of ram_sxp against a behavioural reference model.
// Checks the combinational read before and after every write edge, in SDP
// (independent raddr) and single port (read at waddr) modes.
`timescale 1ns / 1ps
`default_nettype none
module tb_ram_sxp;
parameter integer DATA_WIDTH  = 20;
parameter integer ADDR_WIDTH  = 8;
parameter integer ULTRA_SCALE = 0;
parameter integer MODE_SDP    = 1;
parameter integer ITER        = 20000;

localparam integer DEPTH = 1 << ADDR_WIDTH;

reg                   wclk = 1'b0;
reg                   we   = 1'b0;
reg  [ADDR_WIDTH-1:0] waddr = 0, raddr = 0;
reg  [DATA_WIDTH-1:0] wdata = 0;
wire [DATA_WIDTH-1:0] rdata;
reg  [DATA_WIDTH-1:0] model [0:DEPTH-1];
integer i, errors = 0, seed = 1;

ram_sxp #(.DATA_WIDTH(DATA_WIDTH), .ADDR_WIDTH(ADDR_WIDTH),
          .ULTRA_SCALE(ULTRA_SCALE), .MODE_SDP(MODE_SDP)) dut (
    .wclk(wclk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(raddr), .rdata(rdata));

function [DATA_WIDTH-1:0] rnd_data;
    input integer dummy;
    integer k;
    begin
        for (k = 0; k < DATA_WIDTH; k = k + 1) rnd_data[k] = $random(seed);
    end
endfunction

wire [ADDR_WIDTH-1:0] rd_addr = MODE_SDP ? raddr : waddr;

initial begin
    for (i = 0; i < DEPTH; i = i + 1) model[i] = 0;   // primitives use INIT = 0
    for (i = 0; i < ITER; i = i + 1) begin
        // drive new inputs away from the clock edge
        we    = ($random(seed) & 3) != 0;
        waddr = $random(seed);
        raddr = $random(seed);
        wdata = rnd_data(0);
        #1;
        if (rdata !== model[rd_addr]) begin
            errors = errors + 1;
            if (errors < 10) $display("ERROR @%0d: addr %0d expected %h got %h", i, rd_addr, model[rd_addr], rdata);
        end
        #4 wclk = 1'b1;
        if (we) model[waddr] = wdata;
        #1;
        if (rdata !== model[rd_addr]) begin
            errors = errors + 1;
            if (errors < 10) $display("ERROR @%0d (post-write): addr %0d expected %h got %h", i, rd_addr, model[rd_addr], rdata);
        end
        #4 wclk = 1'b0;
    end
    $display("%s DW=%0d AW=%0d US=%0d SDP=%0d errors=%0d", errors ? "FAIL" : "PASS",
             DATA_WIDTH, ADDR_WIDTH, ULTRA_SCALE, MODE_SDP, errors);
    $finish;
end
endmodule
`default_nettype wire
