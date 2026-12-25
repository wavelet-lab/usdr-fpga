// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Simulation library for fe_ext_rx (iverilog -g2012).
//
//   fe_ext_rx_ctl  - command driver: ferx_conf / ferx_start / ferx_stop ...
//                    and the resulting configuration for checkers
//   fe_ext_rx_sb   - scoreboard: reference model of the whole RX path
//                    (burster -> shuffle -> compacter -> packer -> RAM writer)
//                    checking every RAM write, burst commit/skip, the burst
//                    FIFO accounting and RAM contents at DMA release
//   fe_axis_chk    - AXI-Stream stability checker for an internal link
//
// Typical use (see sym/fe_ext_rx/tb_fe_ext_rx.v):
//   fe_ext_rx_ctl #(.RAW_CHANS(CH), .RAM_ADDR_WIDTH(AW)) ctl (...cmd port...);
//   fe_ext_rx_sb  #(.RAW_CHANS(CH), .RAM_ADDR_WIDTH(AW)) sb  (...dut ports, ctl.cfg_*...);
//   ctl.ferx_conf(burst_sps, mode_12, mode_3x16, chcnt, chuse);
//   sb.sb_start;  ctl.ferx_start;
`timescale 1ns / 1ps

// ===========================================================================
// Command driver
// ===========================================================================
module fe_ext_rx_ctl #(
    parameter integer RAW_CHANS      = 16,
    parameter integer RAM_ADDR_WIDTH = 17,
    parameter integer PARAGRAPH_BITS = 6
) (
    input                       clk,

    output reg [31:0]           cmd_data  = 32'h0,
    output reg                  cmd_valid = 1'b0,
    input                       cmd_ready,

    // configuration as programmed (for checkers)
    output reg [31:0]           cfg_burst_sps   = 0,  // input words per burst - 1
    output reg                  cfg_mode_12     = 0,
    output reg                  cfg_mode_3x16   = 0,
    output reg [3:0]            cfg_chcnt       = 0,  // 2^chcnt lanes kept per input word
    output reg [31:0]           cfg_burst_bytes = 0,
    output reg [31:0]           cfg_burst_words = 0,  // RAM words per burst
    output reg [31:0]           cfg_capacity    = 0,  // bursts in RAM (as saturated by the core)
    output reg                  cfg_throttle    = 0,
    output reg [7:0]            cfg_tsend       = 0,
    output reg [7:0]            cfg_tskip       = 0,
    output reg [RAW_CHANS*8-1:0] cfg_src        = 0   // raw lane feeding shuffle output lane l (hardware routing)
);

localparam integer FE_STAGES = $clog2(RAW_CHANS);
`include "fe_ext_rx_defs.vh"

localparam integer DBITS   = $clog2(RAW_CHANS) + 1;            // log2(RAM word bytes)
localparam integer MAX_CAP = (1 << (RAM_ADDR_WIDTH - PARAGRAPH_BITS)) - 1;

integer errors  = 0;
integer verbose = 0;

reg [RAW_CHANS*FE_STAGES-1:0] cfg_shuffle = 0;

task write_fe_reg;
    input [7:0]  addr;
    input [23:0] data;
    begin
        @(posedge clk);
        #1;
        cmd_data  = {addr, data};
        cmd_valid = 1'b1;
        @(posedge clk);
        while (!cmd_ready) @(posedge clk);
        #1;
        cmd_valid = 1'b0;
    end
endtask

// Program the shuffle so that output lane l carries raw lane want[l].
// Errors out when the map is not realisable by data_shuffle2:
//  * both lanes of an output pair must come from the same raw pair
//  * stage 0 swaps per raw lane, so output lanes of equal parity that use the
//    same raw pair must take the same lane of it
task shuffle_from_map;
    input [RAW_CHANS*8-1:0] want;
    integer l, j, src, p, v;
    reg [RAW_CHANS-1:0] set0;
    begin
        cfg_shuffle = 0;
        set0        = 0;
        for (l = 0; l < RAW_CHANS; l = l + 1) begin
            src = want[8 * l +: 8];
            p   = (src & ~1) | (l & 1);
            v   = (src ^ l) & 1;
            if (set0[p] && cfg_shuffle[p] != v) begin
                errors = errors + 1;
                $display("%0t: ferx_conf: lane %0d <= %0d conflicts on stage-0 lane %0d", $time, l, src, p);
            end
            cfg_shuffle[p] = v;
            set0[p]        = 1'b1;
            if ((l & 1) == 0) begin
                for (j = 1; j < FE_STAGES; j = j + 1)
                    cfg_shuffle[RAW_CHANS * j + l] = ((src ^ l) >> j) & 1;
            end else if ((src >> 1) != (want[8 * (l - 1) +: 8] >> 1)) begin
                errors = errors + 1;
                $display("%0t: ferx_conf: lanes %0d/%0d take different raw pairs", $time, l - 1, l);
            end
        end
        for (l = 0; l < RAW_CHANS; l = l + 1) begin
            cfg_src[8 * l +: 8] = fe_shuffle_src(cfg_shuffle, l);
            if (cfg_src[8 * l +: 8] != want[8 * l +: 8]) begin
                errors = errors + 1;
                $display("%0t: ferx_conf: lane %0d routed from %0d, wanted %0d", $time, l, cfg_src[8 * l +: 8], want[8 * l +: 8]);
            end
        end
    end
endtask

// Same interface as test_fe_ext_rx.v:ferx_conf, plus a capacity override
// (0 = as many bursts as fit in the RAM).
//   burst_sps : input words per burst - 1
//   chcnt     : 0 - 1, 1 - 2, 2 - 4, 3 - 8, 4 - 16 lanes per input word
//   chuse     : chuse[8*f +: 8] = raw lane for lane f of every group of
//               2^chcnt output lanes
task ferx_conf_cap;
    input [31:0]  burst_sps;
    input         mode_12;
    input         mode_3x16;
    input [3:0]   chcnt;
    input [255:0] chuse;
    input [31:0]  capacity;
    integer e, l, c, cc, d, j;
    reg [RAW_CHANS*8-1:0] want;
    begin
        e = 1 << chcnt;
        c = fe_burst_bytes(burst_sps, mode_12, chcnt) - 1;
        cc = ((c >> DBITS) + 1) << DBITS;          // burst rounded to RAM words
        d  = (capacity != 0) ? capacity : (1 << RAM_ADDR_WIDTH) / cc;

        cfg_burst_sps   = burst_sps;
        cfg_mode_12     = mode_12;
        cfg_mode_3x16   = mode_3x16;
        cfg_chcnt       = chcnt;
        cfg_burst_bytes = c + 1;
        cfg_burst_words = (c >> DBITS) + 1;
        cfg_capacity    = (d > MAX_CAP) ? MAX_CAP : d;

        for (l = 0; l < RAW_CHANS; l = l + 1)
            want[8 * l +: 8] = chuse[8 * (l % e) +: 8] % RAW_CHANS;
        shuffle_from_map(want);

        if (verbose)
            $display("%0t: CONFIG burst %0d sps, %0d bytes, %0d words; capacity %0d; lanes %0d; mode_12 %0d mode_3x16 %0d",
                     $time, burst_sps + 1, c + 1, cfg_burst_words, cfg_capacity, e, mode_12, mode_3x16);

        write_fe_reg(FE_CMD_BURST_SAMPLES,  burst_sps);
        write_fe_reg(FE_CMD_BURST_BYTES,    c);
        write_fe_reg(FE_CMD_BURST_CAPACITY, d);
        write_fe_reg(FE_CMD_PACKER,         {mode_3x16, mode_12});
        write_fe_reg(FE_CMD_COMPACTER,      chcnt);
        for (j = 0; j < FE_STAGES; j = j + 1)
            write_fe_reg(FE_CMD_SHUFFLE_0 + j, cfg_shuffle[RAW_CHANS * j +: RAW_CHANS]);
        ferx_throttle(1'b0, 8'd0, 8'd0);
    end
endtask

task ferx_conf;
    input [31:0]  burst_sps;
    input         mode_12;
    input         mode_3x16;
    input [3:0]   chcnt;
    input [255:0] chuse;
    begin
        ferx_conf_cap(burst_sps, mode_12, mode_3x16, chcnt, chuse, 0);
    end
endtask

// send (send+1) bursts, skip (skip+1) bursts, ... (the first period sends one)
task ferx_throttle;
    input       en;
    input [7:0] send;
    input [7:0] skip;
    begin
        cfg_throttle = en;
        cfg_tsend    = send;
        cfg_tskip    = skip;
        write_fe_reg(FE_CMD_BURST_THROTTLE, {7'd0, en, send, skip});
    end
endtask

// release the burster and start streaming immediately
task ferx_start;
    begin
        write_fe_reg(FE_CMD_RESET, FE_SCMD_START_IMM);
    end
endtask

task ferx_stop;
    begin
        write_fe_reg(FE_CMD_RESET, FE_SCMD_STOP_IMM);
    end
endtask

// hold the burster (shuffle/compacter/packer) in reset
task ferx_burster_reset;
    begin
        write_fe_reg(FE_CMD_RESET, 24'h008000);
    end
endtask

endmodule


// ===========================================================================
// AXI-Stream stability checker (internal links)
// ===========================================================================
module fe_axis_chk #(
    parameter integer W    = 8,
    parameter         NAME = "axis"
) (
    input         clk,
    input         rst,
    input         valid,
    input         ready,
    input [W-1:0] payload,
    input         allow_drop    // a valid drop is only noted (e.g. stream stop)
);
integer errors = 0;
integer notes  = 0;
reg         stalled = 1'b0;
reg [W-1:0] held;
always @(posedge clk) begin
    if (rst) begin
        stalled <= 1'b0;
    end else begin
        if (stalled && !valid && allow_drop) begin
            notes = notes + 1;
        end else if (stalled && (!valid || payload !== held)) begin
            errors = errors + 1;
            if (errors <= 5)
                $display("%0t: ERROR: %0s: %0s while stalled", $time, NAME,
                         valid ? "payload changed" : "valid dropped");
        end
        stalled <= valid && !ready;
        held    <= payload;
    end
end
endmodule


// ===========================================================================
// Scoreboard / reference model
// ===========================================================================
module fe_ext_rx_sb #(
    parameter integer RAW_CHANS      = 16,
    parameter integer RAM_ADDR_WIDTH = 17,
    parameter integer PARAGRAPH_BITS = 6,
    parameter integer MAX_N          = 1024,   // input words per burst
    parameter integer IMGQ           = 16      // bursts in flight
) (
    input                                     clk,
    input                                     rst,

    // configuration (fe_ext_rx_ctl.cfg_*)
    input [31:0]                              cfg_burst_sps,
    input                                     cfg_mode_12,
    input                                     cfg_mode_3x16,
    input [3:0]                               cfg_chcnt,
    input [31:0]                              cfg_burst_bytes,
    input [31:0]                              cfg_burst_words,
    input                                     cfg_throttle,
    input [7:0]                               cfg_tsend,
    input [7:0]                               cfg_tskip,
    input [RAW_CHANS*8-1:0]                   cfg_src,

    // fe_ext_rx ports
    input [RAW_CHANS*16-1:0]                  s_in_data,
    input                                     s_in_valid,
    input                                     s_in_ready,
    input                                     o_running,

    input                                     m_rxfe_tvalid,
    input [RAM_ADDR_WIDTH-1:$clog2(RAW_CHANS)+1] m_rxfe_taddr,
    input [RAW_CHANS*16-1:0]                  m_rxfe_tdata,
    input [RAW_CHANS*2-1:0]                   m_rxfe_tkeep,
    input                                     m_rxfe_tlast,

    input [RAM_ADDR_WIDTH-PARAGRAPH_BITS:0]   fifo_burst_avail_z,
    input                                     fifo_burst_release,
    input                                     fifo_burst_skip,
    input                                     fifo_burst_fill
);

localparam integer OW    = 16 * RAW_CHANS;              // RAM word bits
localparam integer OB    = 2 * RAW_CHANS;               // RAM word bytes
localparam integer DBITS = $clog2(RAW_CHANS) + 1;
localparam integer RAMW  = 1 << (RAM_ADDR_WIDTH - DBITS); // RAM words
localparam integer CNTW  = RAM_ADDR_WIDTH - PARAGRAPH_BITS + 1;

integer errors   = 0;
integer bursts   = 0;    // bursts sent into the datapath
integer commits  = 0;
integer skips    = 0;    // bursts dropped by the FIFO-full logic
integer releases = 0;
integer words_in = 0;    // input words accepted while running
reg     enabled  = 1'b0;

task err;
    input [8*80-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("%0t: ERROR: sb: %0s (bursts %0d commits %0d skips %0d)", $time, msg, bursts, commits, skips);
    end
endtask

// ---------------------------------------------------------------------------
// input side
// ---------------------------------------------------------------------------
reg [RAW_CHANS*16-1:0] in_buf [0:MAX_N-1];
integer in_n;
reg     t_state;     // throttle: 1 - skipping
integer t_cnt;

// expected burst images (bit mask: bits carrying a kept sample)
reg [OW-1:0] img_d [0:IMGQ*RAMW-1];
reg [OW-1:0] img_m [0:IMGQ*RAMW-1];
reg [OB-1:0] img_k [0:IMGQ*RAMW-1];
integer      img_wr, img_rd;      // queue counters
integer      len_err_reported;

task set_bit;
    input integer slot;
    input integer pos;
    input         v;
    integer w, b;
    begin
        w = pos / OW;
        b = pos % OW;
        if (w >= RAMW) begin
            err("image exceeds RAM");
        end else begin
            img_d[slot * RAMW + w][b]     = v;
            img_m[slot * RAMW + w][b]     = 1'b1;
            img_k[slot * RAMW + w][b / 8] = 1'b1;
        end
    end
endtask

task build_image;
    integer slot, n, k, g, ng, l, w, src, off, b, nbits, words, maxpos, bytes;
    reg [15:0] smp;
    begin
        slot = img_wr % IMGQ;
        n    = cfg_burst_sps + 1;
        k    = 1 << cfg_chcnt;            // lanes per input word
        ng   = RAW_CHANS / k;             // input words per compacter word
        for (w = 0; w < RAMW; w = w + 1) begin
            img_d[slot * RAMW + w] = {OW{1'bx}};
            img_m[slot * RAMW + w] = {OW{1'b0}};
            img_k[slot * RAMW + w] = {OB{1'b0}};
        end
        maxpos = -1;
        for (g = 0; g * ng < n; g = g + 1)
            for (l = 0; l < RAW_CHANS; l = l + 1) begin
                w = g * ng + l / k;       // input word feeding compacter lane l
                if (w < n) begin
                    src = cfg_src[8 * l +: 8];
                    smp = in_buf[w][16 * src +: 16];
                    off = -1;
                    if (!cfg_mode_12) begin
                        off = g * OW + 16 * l;
                        nbits = 16;
                    end else if (cfg_mode_3x16) begin
                        if (l % 8 < 6)
                            off = g * 12 * RAW_CHANS + 16 * ((l / 8) * 6 + l % 8);
                        nbits = 16;
                    end else begin
                        off = g * 12 * RAW_CHANS + 12 * l;
                        nbits = 12;
                        smp   = smp >> 4;     // top 12 bits
                    end
                    if (off >= 0) begin
                        for (b = 0; b < nbits; b = b + 1)
                            set_bit(slot, off + b, smp[b]);
                        if (off + nbits - 1 > maxpos)
                            maxpos = off + nbits - 1;
                    end
                end
            end
        words = maxpos / OW + 1;
        bytes = maxpos / 8 + 1;
        if ((words != cfg_burst_words || bytes != cfg_burst_bytes) && !len_err_reported) begin
            err("configured burst length does not match the packed stream");
            $display("        stream %0d bytes / %0d words, configured %0d bytes / %0d words",
                     bytes, words, cfg_burst_bytes, cfg_burst_words);
            len_err_reported = 1;
        end
        img_wr = img_wr + 1;
        if (img_wr - img_rd > IMGQ)
            err("image queue overflow");
    end
endtask

// ---------------------------------------------------------------------------
// output side
// ---------------------------------------------------------------------------
reg [OW-1:0] ram   [0:RAMW-1];      // what the core wrote
reg [OW-1:0] sh_d  [0:RAMW-1];      // expected content of committed bursts
reg [OW-1:0] sh_m  [0:RAMW-1];
integer out_i;                      // words written of the current burst
integer base;                       // RAM word address of the current burst
integer oldest;                     // base of the oldest unreleased burst
integer outstanding;                // committed, not released
reg     prev_fill, prev_skip;

// writes of the current output burst
reg [RAM_ADDR_WIDTH-1:0] wb_a [0:RAMW-1];
reg [OW-1:0]             wb_d [0:RAMW-1];
reg [OB-1:0]             wb_k [0:RAMW-1];
reg                      wb_l [0:RAMW-1];

task check_writes;
    input integer slot;
    integer i, a;
    begin
        for (i = 0; i < out_i && i < cfg_burst_words; i = i + 1) begin
            a = (base + i) % RAMW;
            if (wb_a[i] != a) begin
                err("RAM write address");
                if (errors <= 20)
                    $display("        got %0d expected %0d (word %0d of burst)", wb_a[i], a, i);
            end
            if (wb_k[i] !== img_k[slot * RAMW + i]) begin
                err("tkeep mismatch");
                if (errors <= 20)
                    $display("        word %0d: got %b expected %b", i, wb_k[i], img_k[slot * RAMW + i]);
            end
            if (((wb_d[i] ^ img_d[slot * RAMW + i]) & img_m[slot * RAMW + i]) !== {OW{1'b0}}) begin
                err("tdata mismatch");
                if (errors <= 20)
                    $display("        word %0d: got %h\n        expected %h\n        mask     %h", i,
                             wb_d[i], img_d[slot * RAMW + i], img_m[slot * RAMW + i]);
            end
            if (wb_l[i] !== (i == cfg_burst_words - 1))
                err("tlast mismatch");
        end
    end
endtask

task sb_start;     // call while the core is in reset, before ferx_start
    begin
        in_n = 0; t_state = 0; t_cnt = 0;
        img_wr = 0; img_rd = 0; len_err_reported = 0;
        out_i = 0; base = 0; oldest = 0; outstanding = 0;
        prev_fill = 0; prev_skip = 0;
        bursts = 0; commits = 0; skips = 0; releases = 0; words_in = 0;
        enabled = 1'b1;
    end
endtask

task sb_stop;
    begin
        enabled = 1'b0;
    end
endtask

function integer pending;   // bursts sent into the datapath, not yet resolved
    input dummy;
    begin
        pending = img_wr - img_rd;
    end
endfunction

integer s, w, a, slot;
reg     fill_ev, skip_ev;
always @(posedge clk) begin
    if (rst || !enabled) begin
        prev_fill <= 1'b0;
        prev_skip <= 1'b0;
    end else begin
        // ---- input words (sampled before the edge) ----
        if (s_in_valid && s_in_ready && o_running) begin
            words_in = words_in + 1;
            if (!t_state)
                in_buf[in_n] = s_in_data;
            if (in_n == cfg_burst_sps) begin
                if (!t_state) begin
                    build_image;
                    bursts = bursts + 1;
                end
                if (cfg_throttle) begin
                    if (t_cnt == 0) begin
                        t_cnt   = t_state ? cfg_tsend : cfg_tskip;
                        t_state = !t_state;
                    end else begin
                        t_cnt = t_cnt - 1;
                    end
                end
                in_n = 0;
            end else begin
                in_n = in_n + 1;
            end
        end

        // ---- RAM writes (checked when the burst resolves: writes start
        //      before the input side has completed the burst) ----
        if (m_rxfe_tvalid) begin
            if (out_i >= RAMW) begin
                err("RAM write past the end of the burst");
            end else begin
                wb_a[out_i] = m_rxfe_taddr;
                wb_d[out_i] = m_rxfe_tdata;
                wb_k[out_i] = m_rxfe_tkeep;
                wb_l[out_i] = m_rxfe_tlast;
            end
            // never overwrite a committed, unreleased burst
            if (outstanding > 0 && ((m_rxfe_taddr - oldest + RAMW) % RAMW) < outstanding * cfg_burst_words)
                err("write into an unreleased burst");
            for (s = 0; s < OB; s = s + 1)
                if (m_rxfe_tkeep[s])
                    ram[m_rxfe_taddr][8 * s +: 8] = m_rxfe_tdata[8 * s +: 8];
            out_i = out_i + 1;
        end

        // ---- burst resolution (visible together with the last write) ----
        fill_ev = (fifo_burst_fill !== prev_fill);
        skip_ev = (fifo_burst_skip !== prev_skip);
        if (fill_ev && skip_ev)
            err("commit and skip in the same cycle");
        if (fill_ev || skip_ev) begin
            slot = img_rd % IMGQ;
            if (img_rd == img_wr) begin
                err("burst resolved without a pending burst");
            end else if (fill_ev) begin
                if (out_i != cfg_burst_words)
                    err("burst committed with a wrong number of RAM writes");
                check_writes(slot);
                for (w = 0; w < cfg_burst_words; w = w + 1) begin
                    a = (base + w) % RAMW;
                    sh_d[a] = img_d[slot * RAMW + w];
                    sh_m[a] = img_m[slot * RAMW + w];
                end
                if (outstanding == 0)
                    oldest = base;
                base        = (base + cfg_burst_words) % RAMW;
                outstanding = outstanding + 1;
                commits     = commits + 1;
                img_rd      = img_rd + 1;
            end else begin
                if (out_i != 0)
                    err("skipped burst wrote to RAM");
                skips  = skips + 1;
                img_rd = img_rd + 1;
            end
            out_i = 0;
        end
        prev_fill <= fifo_burst_fill;
        prev_skip <= fifo_burst_skip;

        // ---- burst FIFO accounting: avail_z = filled - 1 ----
        if (fifo_burst_avail_z !== ((outstanding - 1) & ((1 << CNTW) - 1)))
            err("fifo_burst_avail_z mismatch");

        // ---- DMA release: the burst must still hold its data ----
        if (fifo_burst_release) begin
            if (outstanding == 0) begin
                err("release without a committed burst (testbench)");
            end else begin
                for (w = 0; w < cfg_burst_words; w = w + 1) begin
                    a = (oldest + w) % RAMW;
                    if (((ram[a] ^ sh_d[a]) & sh_m[a]) !== {OW{1'b0}})
                        err("burst content changed before release");
                end
                oldest      = (oldest + cfg_burst_words) % RAMW;
                outstanding = outstanding - 1;
                releases    = releases + 1;
            end
        end
    end
end

endmodule
