// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// Behavioural MIPI RFFE slave for simulation, pin level.
//
// Supports Register 0 Write, Register Write, Register Read, Extended Register
// Write and Extended Register Read on a 256 byte register file `mem`.
// SDATA is taken on the SCLK falling edge and driven TD after the SCLK rising
// edge. A frame with wrong parity ends the sequence without a write. Writes to
// SA = 0 (broadcast) are accepted. The net needs a pull-down in the testbench.
//
// Testbench access (hierarchical):
//   mem[]        register file
//   bad_parity   1: read frames are sent with wrong parity
//   mute         1: read commands are decoded but not answered
//   n_ssc        sequence start conditions seen
//   n_seq        sequences for this slave that ran to their last bus park
//   n_abort      sequence start conditions seen in the middle of a sequence
//   n_perr       frames received with wrong parity
//   n_unknown    command frames for this slave with a command not listed above
//   last_cmd     command bits of the last command frame for this slave
`timescale 1ns/1ps
`default_nettype none

module rffe_slave_sym #(
    parameter [3:0] USID = 4'hA,
    parameter       TD   = 1        // SDATA output delay, ns
)(
    input wire sclk,
    inout wire sdata
);

localparam S_IDLE  = 0,    // waiting for a sequence start
           S_CMD   = 1,    // command frame, 13 bits
           S_ADDR  = 2,    // address frame of an extended command
           S_WDATA = 3,    // data frames from the master
           S_PARK  = 4,    // master's bus park that ends a write
           S_TURN  = 5,    // master's bus park before read data
           S_RDATA = 6,    // data frames to the master
           S_BPS   = 7;    // own bus park

reg [7:0] mem [0:255];
reg       bad_parity = 1'b0;
reg       mute       = 1'b0;
integer   n_ssc      = 0;
integer   n_seq      = 0;
integer   n_abort    = 0;
integer   n_perr     = 0;
integer   n_unknown  = 0;
reg [7:0] last_cmd   = 8'h00;

reg drv_en = 1'b0;
reg drv    = 1'b0;
assign #(TD) sdata = drv_en ? drv : 1'bz;

integer    st      = S_IDLE;
integer    nbits   = 0;
integer    left    = 0;
reg [12:0] sr      = 13'd0;
reg [7:0]  addr    = 8'h00;
reg        rd      = 1'b0;
reg [8:0]  tx      = 9'd0;
reg        ssc_arm = 1'b0;
reg        parking = 1'b0;

integer k;
initial begin
    for (k = 0; k < 256; k = k + 1) mem[k] = 8'h00;
end

// Sequence start: SDATA pulse while SCLK is low
always @(sdata) begin
    if (sclk === 1'b0 && !drv_en) begin
        if (sdata === 1'b1) begin
            ssc_arm = 1'b1;
        end else if (sdata === 1'b0 && ssc_arm) begin
            ssc_arm = 1'b0;
            n_ssc   = n_ssc + 1;
            if (st != S_IDLE) n_abort = n_abort + 1;
            st      = S_CMD;
            nbits   = 0;
            parking = 1'b0;
        end
    end
end

always @(posedge sclk) begin
    ssc_arm = 1'b0;
    case (st)
    S_RDATA: begin
        if (nbits == 0) begin
            tx = { mem[addr], ~(^mem[addr]) ^ bad_parity };
        end
        drv_en = !mute;
        drv    = tx[8];
        tx     = { tx[7:0], 1'b0 };
        nbits  = nbits + 1;
        if (nbits == 9) begin
            nbits = 0;
            addr  = addr + 1'b1;
            left  = left - 1;
            if (left == 0) st = S_BPS;
        end
    end
    S_BPS: begin
        drv     = 1'b0;
        parking = 1'b1;
    end
    default: ;
    endcase
end

always @(negedge sclk) begin
    case (st)
    S_CMD, S_ADDR, S_WDATA: begin
        sr    = { sr[11:0], sdata === 1'b1 };
        nbits = nbits + 1;

        if (st == S_CMD && nbits == 13) begin
            nbits = 0;
            if (^sr != 1'b1) begin
                n_perr = n_perr + 1;
                st     = S_IDLE;
            end else if (sr[12:9] != USID && !(sr[12:9] == 4'h0 && cmd_is_write(sr[8:1]))) begin
                st     = S_IDLE;
            end else begin
                last_cmd = sr[8:1];
                rd       = 1'b0;
                if (sr[8]) begin                            // Register 0 Write
                    mem[0] = { 1'b0, sr[7:1] };
                    st     = S_PARK;
                end else if (sr[8:6] == 3'b010) begin       // Register Write
                    addr   = { 3'b000, sr[5:1] };
                    left   = 1;
                    st     = S_WDATA;
                end else if (sr[8:6] == 3'b011) begin       // Register Read
                    addr   = { 3'b000, sr[5:1] };
                    left   = 1;
                    rd     = 1'b1;
                    st     = S_TURN;
                end else if (sr[8:5] == 4'b0000) begin      // Extended Register Write
                    left   = sr[4:1] + 1;
                    st     = S_ADDR;
                end else if (sr[8:5] == 4'b0010) begin      // Extended Register Read
                    left   = sr[4:1] + 1;
                    rd     = 1'b1;
                    st     = S_ADDR;
                end else begin
                    n_unknown = n_unknown + 1;
                    st        = S_IDLE;
                end
            end
        end else if (st != S_CMD && nbits == 9) begin
            nbits = 0;
            if (^sr[8:0] != 1'b1) begin
                n_perr = n_perr + 1;
                st     = S_IDLE;
            end else if (st == S_ADDR) begin
                addr   = sr[8:1];
                st     = rd ? S_TURN : S_WDATA;
            end else begin
                mem[addr] = sr[8:1];
                addr      = addr + 1'b1;
                left      = left - 1;
                if (left == 0) st = S_PARK;
            end
        end
    end
    S_PARK: begin
        n_seq = n_seq + 1;
        st    = S_IDLE;
    end
    S_TURN: begin
        nbits = 0;
        st    = S_RDATA;
    end
    S_BPS: if (parking) begin
        parking = 1'b0;
        drv_en  = 1'b0;
        n_seq   = n_seq + 1;
        st      = S_IDLE;
    end
    default: ;
    endcase
end

function cmd_is_write;
    input [7:0] cmd;
    begin
        cmd_is_write = cmd[7] || (cmd[7:5] == 3'b010) || (cmd[7:4] == 4'b0000);
    end
endfunction

endmodule

`default_nettype wire
