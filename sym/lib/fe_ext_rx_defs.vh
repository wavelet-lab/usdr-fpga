// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// fe_ext_rx command map and reference functions, shared by the simulation
// library (fe_ext_rx_tb_lib.v) and the formal harness. Plain Verilog-2005
// functions: usable by iverilog and yosys.
//
// The including module must define:
//   localparam integer RAW_CHANS       - fe_ext_rx RAW_CHANS (lanes, 16 bit each)
//   localparam integer FE_STAGES       - $clog2(RAW_CHANS)
//
// Command word on s_fifo_burst_cmd_data: { addr[7:0], data[23:0] }

localparam [7:0] FE_CMD_BURST_SAMPLES  = 8'h00; // samples (input words) per burst - 1
localparam [7:0] FE_CMD_BURST_BYTES    = 8'h01; // bytes per burst - 1 (RAM words = (v >> log2(2*RAW_CHANS)) + 1)
localparam [7:0] FE_CMD_BURST_CAPACITY = 8'h02; // bursts that fit in the RAM (saturated by the core)
localparam [7:0] FE_CMD_COMPACTER      = 8'h03; // log2(lanes per input word)
localparam [7:0] FE_CMD_PACKER         = 8'h04; // { mode_3x16, mode_12 }
localparam [7:0] FE_CMD_ENABLE_EXT     = 8'h08; // o_ch_enabled
localparam [7:0] FE_CMD_SHUFFLE_0      = 8'h10; // shuffle stage j at 8'h10 + j, RAW_CHANS bits each
localparam [7:0] FE_CMD_BURST_THROTTLE = 8'h20; // { en[16], send[15:8], skip[7:0] }
localparam [7:0] FE_CMD_RESET          = 8'h30; // { burster_rst[15], stop[14], ~enable[13], tstp[12], stream_cmd[2:0] }

localparam [2:0] FE_SCMD_IDLE      = 3'd0;
localparam [2:0] FE_SCMD_START_AT  = 3'd1;
localparam [2:0] FE_SCMD_START_IMM = 3'd2;
localparam [2:0] FE_SCMD_STOP_AT   = 3'd3;
localparam [2:0] FE_SCMD_STOP_IMM  = 3'd4;

// Raw input lane routed to shuffle output lane l by data_shuffle2 programmed
// with cfg = { stage[FE_STAGES-1], ..., stage[0] } (RAW_CHANS bits per stage):
//   stage 0  : lane p takes input lane p ^ stage0[p]           (in-pair swap / dup)
//   stage j>0: output pair l/2 takes stage-0 pair (l/2) ^ x,
//              x bit j-1 = stage_j[l & ~1]                      (pair crossbar)
function integer fe_shuffle_src;
    input [RAW_CHANS*FE_STAGES-1:0] cfg;
    input integer                   l;
    integer j, x, p;
    begin
        x = 0;
        for (j = 1; j < FE_STAGES; j = j + 1)
            if (cfg[RAW_CHANS * j + (l & ~1)])
                x = x | (1 << (j - 1));
        p = (((l >> 1) ^ x) << 1) | (l & 1);
        fe_shuffle_src = p ^ (cfg[p] ? 1 : 0);
    end
endfunction

// Bytes per burst produced by the packer for burst_sps + 1 input words with
// 2^chcnt lanes kept per word (12-bit and 3x16 modes both keep 12/16 bits).
function integer fe_burst_bytes;
    input integer burst_sps;
    input         mode_12;
    input integer chcnt;
    begin
        if (mode_12)
            fe_burst_bytes = ((1 << chcnt) * (burst_sps + 1) * 12 + 7) / 8;
        else
            fe_burst_bytes = (1 << chcnt) * (burst_sps + 1) * 2;
    end
endfunction

// RAM words (2*RAW_CHANS bytes) per burst
function integer fe_burst_words;
    input integer bytes;
    begin
        fe_burst_words = (bytes + 2 * RAW_CHANS - 1) / (2 * RAW_CHANS);
    end
endfunction
