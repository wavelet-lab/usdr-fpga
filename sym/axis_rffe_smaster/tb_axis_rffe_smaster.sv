// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// Testbench for axis_rffe_smaster. Every bus has a behavioural slave
// (sym/lib/rffe_slave_sym.v) with its own USID and register file.
//
// Checked for every command:
//   - the register files of all slaves against a reference model (writes land
//     on the addressed slave only, frames past DATA_WR_COUNT are 0xFF);
//   - the response: present only when expected, data, order, valid/data held
//     until ready, no command accepted while a response waits;
//   - the number of SCLK pulses of the sequence, none for a dropped command;
//   - on the pins: SCLK high and low times, SDATA changes only with the SCLK
//     rising edge, release only with the falling edge and from 0 (bus park),
//     sequence start level and its distance to the last SCLK pulse, one bus
//     driven at a time, no contention with the slave;
//   - the slaves: one sequence start on the selected bus and none on the
//     others, no parity error, no unknown command, no broken sequence.
//
// Tests: every command on every bus, every extended byte count, the not
// supported commands, wrong and broadcast slave address, slave parity error,
// absent slave, stalled response, reset in mid-sequence, random commands with
// and without a gap between them.
`timescale 1ns/1ps
`default_nettype none

module tb_axis_rffe_smaster #(
    parameter BUS_COUNT     = 4,
    parameter CLOCK_DIV     = 2,
    parameter DATA_WR_COUNT = 4,
    parameter DATA_RD_COUNT = 4,
    parameter NOTIFY_ALL    = 0,
    parameter ERROR_SET     = 1,
    parameter SEED          = 1,
    parameter RANDOM_CMDS   = 600
);

localparam BUS_BITS = (BUS_COUNT == 1) ? 1 : $clog2(BUS_COUNT);
localparam WR_BITS  = DATA_WR_COUNT * 8;
localparam RD_BITS  = DATA_RD_COUNT * 8;
localparam [31:0] ERROR_VALUE = 32'hdeadbeef;

localparam K_REG0 = 0, K_REGW = 1, K_REGR = 2, K_EXTW = 3, K_EXTR = 4, K_UNSUP = 5;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

wire                 sclk_o;
wire [BUS_COUNT-1:0] sdata_o;
wire [BUS_COUNT-1:0] sdata_t;
wire [BUS_COUNT-1:0] sdata;

reg  [BUS_BITS-1:0]  s_busno = 0;
reg  [3:0]           s_sa    = 0;
reg  [7:0]           s_cmd   = 0;
reg  [WR_BITS-1:0]   s_data  = 0;
reg                  s_valid = 1'b0;
wire                 s_ready;

wire [RD_BITS-1:0]   m_rx_data;
wire                 m_rx_valid;
reg                  m_rx_ready = 1'b1;

axis_rffe_smaster #(
    .BUS_COUNT(BUS_COUNT),
    .CLOCK_DIV(CLOCK_DIV),
    .ERROR_SET(ERROR_SET),
    .ERROR_VALUE(ERROR_VALUE),
    .DATA_WR_COUNT(DATA_WR_COUNT),
    .DATA_RD_COUNT(DATA_RD_COUNT),
    .NOTIFY_ALL(NOTIFY_ALL)
) dut (
    .clk(clk),
    .rst(rst),
    .sclk_o(sclk_o),
    .sdata_o(sdata_o),
    .sdata_t(sdata_t),
    .sdata_i(sdata),
    .s_busno(s_busno),
    .s_sa(s_sa),
    .s_cmd(s_cmd),
    .s_data(s_data),
    .s_valid(s_valid),
    .s_ready(s_ready),
    .m_rx_data(m_rx_data),
    .m_rx_valid(m_rx_valid),
    .m_rx_ready(m_rx_ready)
);

integer errors = 0;
task fail;
    input string msg;
    begin
        $display("ERROR @%0t: %0s", $time, msg);
        errors = errors + 1;
        if (errors >= 20) begin
            $display("FAIL: too many errors");
            $finish;
        end
    end
endtask

function [3:0] usid;
    input integer bus;
    begin
        usid = 4'hA ^ bus[3:0];
    end
endfunction

////////////////////////////////////////////////////////////////////////////
// Slaves and reference register files

reg [7:0]            ref_mem [0:BUS_COUNT * 256 - 1];
reg [BUS_COUNT-1:0]  cfg_bad  = 0;      // slave sends wrong parity
reg [BUS_COUNT-1:0]  cfg_mute = 0;      // slave does not answer
event                ev_check;

wire [32 * BUS_COUNT - 1:0] w_ssc, w_seq, w_abort, w_perr, w_unknown;
integer x_ssc   [0:BUS_COUNT-1];
integer x_seq   [0:BUS_COUNT-1];
integer x_abort [0:BUS_COUNT-1];

genvar g;
generate
for (g = 0; g < BUS_COUNT; g = g + 1) begin: g_slave
    assign sdata[g] = sdata_t[g] ? 1'bz : sdata_o[g];
    pulldown (sdata[g]);

    rffe_slave_sym #(.USID(4'hA ^ g)) slave (.sclk(sclk_o), .sdata(sdata[g]));

    assign w_ssc    [32 * g +: 32] = slave.n_ssc;
    assign w_seq    [32 * g +: 32] = slave.n_seq;
    assign w_abort  [32 * g +: 32] = slave.n_abort;
    assign w_perr   [32 * g +: 32] = slave.n_perr;
    assign w_unknown[32 * g +: 32] = slave.n_unknown;

    always @(cfg_bad[g] or cfg_mute[g]) begin
        slave.bad_parity = cfg_bad[g];
        slave.mute       = cfg_mute[g];
    end

    integer a, seed;
    initial begin
        seed = SEED * 131 + g * 7919 + 17;
        x_ssc[g]   = 0;
        x_seq[g]   = 0;
        x_abort[g] = 0;
        #1;                 // after the slave cleared its register file
        for (a = 0; a < 256; a = a + 1) begin
            slave.mem[a]         = $random(seed);
            ref_mem[g * 256 + a] = slave.mem[a];
        end
    end

    always @(ev_check) begin: check_mem
        integer n;
        for (n = 0; n < 256; n = n + 1) begin
            if (slave.mem[n] !== ref_mem[g * 256 + n]) begin
                $display("ERROR @%0t: bus %0d reg 0x%02x is 0x%02x, expected 0x%02x",
                         $time, g, n, slave.mem[n], ref_mem[g * 256 + n]);
                errors = errors + 1;
                slave.mem[n] = ref_mem[g * 256 + n];
            end
        end
        if (w_ssc[32 * g +: 32] !== x_ssc[g]) begin
            $display("ERROR @%0t: bus %0d saw %0d sequence starts, expected %0d",
                     $time, g, w_ssc[32 * g +: 32], x_ssc[g]);
            errors = errors + 1;
            x_ssc[g] = w_ssc[32 * g +: 32];
        end
        if (w_seq[32 * g +: 32] !== x_seq[g]) begin
            $display("ERROR @%0t: bus %0d completed %0d sequences, expected %0d",
                     $time, g, w_seq[32 * g +: 32], x_seq[g]);
            errors = errors + 1;
            x_seq[g] = w_seq[32 * g +: 32];
        end
        if (w_abort[32 * g +: 32] !== x_abort[g]) begin
            $display("ERROR @%0t: bus %0d: sequence start in mid-sequence", $time, g);
            errors = errors + 1;
            x_abort[g] = w_abort[32 * g +: 32];
        end
        if (w_perr[32 * g +: 32] !== 0 || w_unknown[32 * g +: 32] !== 0) begin
            $display("ERROR @%0t: bus %0d: %0d parity errors, %0d unknown commands",
                     $time, g, w_perr[32 * g +: 32], w_unknown[32 * g +: 32]);
            errors = errors + 1;
        end
    end
end
endgenerate

////////////////////////////////////////////////////////////////////////////
// Pin monitor

reg                  mon_sclk    = 1'b0;
reg [BUS_COUNT-1:0]  mon_o       = 0;
reg [BUS_COUNT-1:0]  mon_t       = {BUS_COUNT{1'b1}};
integer              mon_hi      = 0;
integer              mon_lo      = 0;
integer              mon_pulses  = 0;      // SCLK pulses since the command was accepted
reg                  mon_seen    = 1'b0;   // an SCLK pulse since reset
integer              b;

always @(posedge clk) begin
    if (rst) begin
        mon_hi     = 0;
        mon_lo     = 0;
        mon_pulses = 0;
        mon_seen   = 1'b0;
    end else begin
        for (b = 0; b < BUS_COUNT; b = b + 1) begin
            if (sdata[b] !== 1'b0 && sdata[b] !== 1'b1) fail("SDATA is not 0 or 1");
        end
        if ($countones(~sdata_t) > 1) fail("more than one bus is driven");

        if (sclk_o && !mon_sclk) begin
            if (mon_pulses != 0 && mon_lo != CLOCK_DIV) fail("SCLK low time");
            mon_pulses = mon_pulses + 1;
            mon_hi     = 0;
        end
        if (!sclk_o && mon_sclk) begin
            if (mon_hi != CLOCK_DIV) fail("SCLK high time");
            mon_lo     = 0;
            mon_seen   = 1'b1;
        end
        if (sclk_o) mon_hi = mon_hi + 1; else mon_lo = mon_lo + 1;

        // Once the clock runs, the master changes SDATA only with the rising
        // edge and releases only with the falling edge
        if (mon_pulses != 0) begin
            if (!(sclk_o && !mon_sclk) && ((sdata_o ^ mon_o) & ~sdata_t & ~mon_t) != 0)
                fail("SDATA changed away from the SCLK rising edge");
            if (sdata_t != mon_t && !(!sclk_o && mon_sclk))
                fail("SDATA drive changed away from the SCLK falling edge");
            // Bus park: 0 before the release
            if ((sdata_t & ~mon_t & mon_o) != 0)
                fail("SDATA released from 1");
        end

        // Sequence start: SDATA goes high from a released bus, no earlier
        // than 1.5 bit periods after the last SCLK falling edge
        if (mon_t == {BUS_COUNT{1'b1}} && sdata_t != mon_t) begin
            if ((sdata_t | sdata_o) != {BUS_COUNT{1'b1}})
                fail("sequence start is not SDATA high");
            if (mon_seen && mon_lo < 3 * CLOCK_DIV)
                fail("sequence start too close to the last SCLK pulse");
        end
    end
    mon_sclk <= sclk_o;
    mon_o    <= sdata_o;
    mon_t    <= sdata_t;
end

////////////////////////////////////////////////////////////////////////////
// Response checker

reg [RD_BITS-1:0] resp_fifo [0:1023];
integer           resp_wr = 0;
integer           resp_rd = 0;
integer           rdy_mode = 0;     // 0: always ready, 1: 1/2, 2: 1/8
integer           rdy_hold = 0;     // keep ready low for this many cycles of valid
integer           rdy_seed = SEED + 99;
reg               p_valid = 1'b0;
reg               p_ready = 1'b0;
reg [RD_BITS-1:0] p_data  = 0;
integer           n_resp  = 0;

always @(posedge clk) begin
    if (rst) begin
        p_valid <= 1'b0;
    end else begin
        if (m_rx_valid && s_ready) fail("s_ready while a response waits");
        if (p_valid && !p_ready) begin
            if (!m_rx_valid)           fail("m_rx_valid dropped before m_rx_ready");
            if (m_rx_data !== p_data)  fail("m_rx_data changed before m_rx_ready");
        end
        if (m_rx_valid && m_rx_ready) begin
            n_resp = n_resp + 1;
            if (resp_rd == resp_wr) begin
                fail("unexpected response");
            end else begin
                if (m_rx_data !== resp_fifo[resp_rd % 1024]) begin
                    $display("ERROR @%0t: response 0x%0x, expected 0x%0x",
                             $time, m_rx_data, resp_fifo[resp_rd % 1024]);
                    errors = errors + 1;
                end
                resp_rd = resp_rd + 1;
            end
        end
        p_valid <= m_rx_valid;
        p_ready <= m_rx_ready;
        p_data  <= m_rx_data;
    end

    if (rdy_hold > 0) begin
        m_rx_ready <= 1'b0;
        if (m_rx_valid) rdy_hold = rdy_hold - 1;
    end else begin
        case (rdy_mode)
        1:       m_rx_ready <= $random(rdy_seed);
        2:       m_rx_ready <= ($random(rdy_seed) & 7) == 0;
        default: m_rx_ready <= 1'b1;
        endcase
    end
end

////////////////////////////////////////////////////////////////////////////
// Reference model of one command

integer           e_pulses = 0;
integer           n_kind [0:5];
integer           n_ovf_wr = 0;
integer           n_ovf_rd = 0;
integer           n_err    = 0;

function integer cmd_kind;
    input [7:0] cmd;
    begin
        casez (cmd)
        8'b1???????: cmd_kind = K_REG0;
        8'b010?????: cmd_kind = K_REGW;
        8'b011?????: cmd_kind = K_REGR;
        8'b0000????: cmd_kind = K_EXTW;
        8'b0010????: cmd_kind = K_EXTR;
        default:     cmd_kind = K_UNSUP;
        endcase
    end
endfunction

function [7:0] wr_byte;         // frame n after the command frame
    input [WR_BITS-1:0] data;
    input integer       n;
    begin
        wr_byte = (n < DATA_WR_COUNT) ? data[n * 8 +: 8] : 8'hFF;
    end
endfunction

task push_resp;
    input [RD_BITS-1:0] data;
    begin
        resp_fifo[resp_wr % 1024] = data;
        resp_wr = resp_wr + 1;
    end
endtask

// Called on the clock edge that accepts the command
task expect_cmd;
    input integer       bus;
    input [3:0]         sa;
    input [7:0]         cmd;
    input [WR_BITS-1:0] data;
    integer             kind, wr, rdn, n;
    reg                 hit, bcast, perr;
    reg [7:0]           addr;
    reg [RD_BITS-1:0]   rdval;
    begin
        kind  = cmd_kind(cmd);
        hit   = (sa == usid(bus));
        bcast = (sa == 4'h0);
        wr    = (kind == K_EXTW) ? cmd[3:0] + 2 : (kind == K_EXTR || kind == K_REGW) ? 1 : 0;
        rdn   = (kind == K_EXTR) ? cmd[3:0] + 1 : (kind == K_REGR) ? 1 : 0;
        n_kind[kind] = n_kind[kind] + 1;
        mon_pulses   = 0;

        if (kind == K_UNSUP) begin
            e_pulses = 0;
            if (NOTIFY_ALL) push_resp(ERROR_SET ? ERROR_VALUE : 0);
        end else begin
            e_pulses   = 13 + 9 * wr + 1 + ((rdn != 0) ? 9 * rdn + 1 : 0);
            x_ssc[bus] = x_ssc[bus] + 1;
            if (wr > DATA_WR_COUNT)  n_ovf_wr = n_ovf_wr + 1;
            if (rdn > DATA_RD_COUNT) n_ovf_rd = n_ovf_rd + 1;

            case (kind)
            K_REG0: if (hit || bcast) begin
                ref_mem[bus * 256] = { 1'b0, cmd[6:0] };
                x_seq[bus] = x_seq[bus] + 1;
            end
            K_REGW: if (hit || bcast) begin
                ref_mem[bus * 256 + cmd[4:0]] = wr_byte(data, 0);
                x_seq[bus] = x_seq[bus] + 1;
            end
            K_EXTW: if (hit || bcast) begin
                addr = wr_byte(data, 0);
                for (n = 0; n <= cmd[3:0]; n = n + 1) begin
                    ref_mem[bus * 256 + addr] = wr_byte(data, n + 1);
                    addr = addr + 1'b1;
                end
                x_seq[bus] = x_seq[bus] + 1;
            end
            default: ;
            endcase

            if (rdn != 0) begin
                rdval = 0;
                perr  = 1'b1;       // nobody drives: zeros, which is wrong parity
                if (hit) x_seq[bus] = x_seq[bus] + 1;
                if (hit && !cfg_mute[bus]) begin
                    addr = (kind == K_EXTR) ? wr_byte(data, 0) : { 3'b000, cmd[4:0] };
                    for (n = 0; n < rdn; n = n + 1) begin
                        rdval = { rdval, ref_mem[bus * 256 + addr] };
                        addr  = addr + 1'b1;
                    end
                    perr = cfg_bad[bus];
                end
                if (perr) n_err = n_err + 1;
                push_resp((perr && ERROR_SET) ? ERROR_VALUE : rdval);
            end else if (NOTIFY_ALL) begin
                push_resp(0);
            end
        end
    end
endtask

////////////////////////////////////////////////////////////////////////////
// Command driver

integer seed = SEED;

task drive;
    input integer       bus;
    input [3:0]         sa;
    input [7:0]         cmd;
    input [WR_BITS-1:0] data;
    begin
        s_busno <= bus;
        s_sa    <= sa;
        s_cmd   <= cmd;
        s_data  <= data;
        s_valid <= 1'b1;
    end
endtask

task undrive;                   // the request port may hold anything now
    integer n;
    begin
        s_valid <= 1'b0;
        s_busno <= $random(seed);
        s_sa    <= $random(seed);
        s_cmd   <= $random(seed);
        for (n = 0; n < DATA_WR_COUNT; n = n + 1) s_data[n * 8 +: 8] <= $random(seed);
    end
endtask

task wait_accept;
    begin
        @(posedge clk);
        while (!s_ready) @(posedge clk);
    end
endtask

task wait_done;                 // sequence over: idle again or response out
    begin
        @(posedge clk);
        while (!(s_ready || m_rx_valid)) @(posedge clk);
    end
endtask

task check_done;
    begin
        if (mon_pulses != e_pulses) begin
            $display("ERROR @%0t: %0d SCLK pulses, expected %0d", $time, mon_pulses, e_pulses);
            errors = errors + 1;
        end
        if (sclk_o !== 1'b0)                fail("SCLK is not low after the sequence");
        if (sdata_t !== {BUS_COUNT{1'b1}})  fail("SDATA is not released after the sequence");
        -> ev_check;
        #0;
    end
endtask

// One command, checked when its sequence is over
task run1;
    input integer       bus;
    input [3:0]         sa;
    input [7:0]         cmd;
    input [WR_BITS-1:0] data;
    begin
        drive(bus, sa, cmd, data);
        wait_accept;
        expect_cmd(bus, sa, cmd, data);
        undrive;
        wait_done;
        check_done;
    end
endtask

function [WR_BITS-1:0] rnd_data;
    input integer dummy;
    integer n;
    begin
        for (n = 0; n < DATA_WR_COUNT; n = n + 1) rnd_data[n * 8 +: 8] = $random(seed);
    end
endfunction

// Random command in g_*
integer           g_bus;
reg [3:0]         g_sa;
reg [7:0]         g_cmd;
reg [WR_BITS-1:0] g_data;

task gen_cmd;
    integer r;
    begin
        g_bus  = $unsigned($random(seed)) % BUS_COUNT;
        r      = $unsigned($random(seed)) % 16;
        g_sa   = (r == 0) ? 4'h0 : (r == 1) ? $random(seed) : usid(g_bus);
        g_data = rnd_data(0);
        r      = $unsigned($random(seed)) % 16;
        g_cmd  = $random(seed);
        case (r)
        0, 1:          g_cmd[7]   = 1'b1;
        2, 3, 4:       g_cmd[7:5] = 3'b010;
        5, 6, 7:       g_cmd[7:5] = 3'b011;
        8, 9, 10:      g_cmd[7:4] = 4'b0000;
        11, 12, 13:    g_cmd[7:4] = 4'b0010;
        14:            g_cmd[7:4] = 4'b0001;
        default:       g_cmd[7:4] = 4'b0011;
        endcase
    end
endtask

integer t, n, bus, presented, open;
reg [WR_BITS-1:0] d;

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_rffe_smaster.vcd");
        $dumpvars(0, tb_axis_rffe_smaster);
    end
    for (n = 0; n < 6; n = n + 1) n_kind[n] = 0;

    repeat (4) @(posedge clk);
    rst <= 1'b0;
    repeat (2) @(posedge clk);
    if (sclk_o !== 1'b0 || sdata_t !== {BUS_COUNT{1'b1}} || m_rx_valid !== 1'b0)
        fail("outputs after reset");

    $display("@%0t: every command on every bus", $time);
    // Every command on every bus
    for (bus = 0; bus < BUS_COUNT; bus = bus + 1) begin
        run1(bus, usid(bus), 8'h80 | (8'h55 + bus), rnd_data(0));       // Register 0 Write
        run1(bus, usid(bus), 8'h40 | (5'h11 + bus), rnd_data(0));       // Register Write
        run1(bus, usid(bus), 8'h60 | (5'h11 + bus), rnd_data(0));       // Register Read
        run1(bus, usid(bus), 8'h60, rnd_data(0));                       // Register Read, reg 0
        d = rnd_data(0); d[7:0] = 8'h40 + bus;
        run1(bus, usid(bus), 8'h01, d);                                 // Extended Register Write, 2
        run1(bus, usid(bus), 8'h21, d);                                 // Extended Register Read, 2
    end

    $display("@%0t: extended byte counts", $time);
    // Every extended byte count; addresses wrap at 0xFF
    for (n = 0; n < 16; n = n + 1) begin
        d = rnd_data(0); d[7:0] = 8'hF8 + n;
        run1(0, usid(0), 8'h00 | n, d);
        run1(0, usid(0), 8'h20 | n, d);
    end

    $display("@%0t: not supported commands", $time);
    // Not supported commands are dropped
    for (n = 0; n < 16; n = n + 1) begin
        run1(n % BUS_COUNT, usid(n % BUS_COUNT), 8'h10 | n, rnd_data(0));
        run1(n % BUS_COUNT, usid(n % BUS_COUNT), 8'h30 | n, rnd_data(0));
    end

    $display("@%0t: wrong slave address", $time);
    // Wrong slave address: nothing written, reads see an idle bus
    for (bus = 0; bus < BUS_COUNT; bus = bus + 1) begin
        run1(bus, usid(bus) ^ 4'h4, 8'hAA, rnd_data(0));
        run1(bus, usid(bus) ^ 4'h4, 8'h45, rnd_data(0));
        run1(bus, usid(bus) ^ 4'h4, 8'h65, rnd_data(0));
        run1(bus, usid(bus) ^ 4'h4, 8'h03, rnd_data(0));
        run1(bus, usid(bus) ^ 4'h4, 8'h23, rnd_data(0));
    end

    $display("@%0t: broadcast address", $time);
    // Broadcast address: writes only
    run1(0, 4'h0, 8'h93, rnd_data(0));
    run1(0, 4'h0, 8'h47, rnd_data(0));
    run1(0, 4'h0, 8'h02, rnd_data(0));
    run1(0, 4'h0, 8'h67, rnd_data(0));
    run1(0, 4'h0, 8'h22, rnd_data(0));

    $display("@%0t: slave parity error, absent slave", $time);
    // Slave answers with wrong parity, then not at all
    cfg_bad[0] = 1'b1;
    run1(0, usid(0), 8'h63, rnd_data(0));
    run1(0, usid(0), 8'h23, rnd_data(0));
    cfg_bad[0] = 1'b0;
    cfg_mute[0] = 1'b1;
    run1(0, usid(0), 8'h63, rnd_data(0));
    run1(0, usid(0), 8'h2F, rnd_data(0));
    cfg_mute[0] = 1'b0;
    run1(0, usid(0), 8'h63, rnd_data(0));

    $display("@%0t: stalled response", $time);
    // Stalled response: the next command waits for it
    rdy_hold = 200;
    run1(0, usid(0), 8'h7F, rnd_data(0));
    t = resp_rd;
    drive(0, usid(0), 8'h5F, rnd_data(0));
    repeat (100) begin
        @(posedge clk);
        if (s_ready) fail("command accepted over a waiting response");
    end
    if (!m_rx_valid || resp_rd != t) fail("stalled response lost");
    run1(0, usid(0), 8'h5F, s_data);
    if (resp_rd < t + 1) fail("stalled response not delivered");

    $display("@%0t: reset in mid-sequence", $time);
    // Reset in the middle of a sequence releases the bus; the slave drops
    // the broken sequence at the next sequence start
    d = rnd_data(0);
    drive(0, usid(0), 8'h03, d);
    wait_accept;
    mon_pulses = 0;
    undrive;
    x_ssc[0] = x_ssc[0] + 1;
    repeat (2 * CLOCK_DIV * 30 + 3) @(posedge clk);
    rst <= 1'b1;
    repeat (3) @(posedge clk);
    if (sclk_o !== 1'b0 || sdata_t !== {BUS_COUNT{1'b1}}) fail("bus not released by reset");
    rst <= 1'b0;
    @(posedge clk);
    x_abort[0] = x_abort[0] + 1;
    run1(0, usid(0), 8'h03, d);

    $display("@%0t: random commands", $time);
    // Random commands, with and without a gap between them
    presented = 0;
    open      = 0;
    gen_cmd;
    for (n = 0; n < RANDOM_CMDS; n = n + 1) begin
        if (n % 32 == 0) rdy_mode = $unsigned($random(seed)) % 3;
        if (!presented) begin
            t = $unsigned($random(seed)) % 8;
            repeat (t) @(posedge clk);
            if (!open && (($unsigned($random(seed)) % 32) == 0)) begin
                bus = $unsigned($random(seed)) % BUS_COUNT;
                cfg_bad[bus]  = $random(seed);
                cfg_mute[bus] = (($unsigned($random(seed)) % 4) == 0);
            end
            drive(g_bus, g_sa, g_cmd, g_data);
        end
        wait_accept;
        if (open) check_done;
        expect_cmd(g_bus, g_sa, g_cmd, g_data);
        gen_cmd;
        if (n + 1 < RANDOM_CMDS && (($unsigned($random(seed)) % 2) == 0)) begin
            // the next command waits at the port during this sequence
            drive(g_bus, g_sa, g_cmd, g_data);
            presented = 1;
            open      = 1;
        end else begin
            undrive;
            wait_done;
            check_done;
            presented = 0;
            open      = 0;
        end
    end

    rdy_mode = 0;
    repeat (20) @(posedge clk);
    if (resp_rd != resp_wr) fail("missing response");
    if (!s_ready)           fail("not idle at the end");
    -> ev_check;
    #0;

    $display("commands: reg0 %0d, reg write %0d, reg read %0d, ext write %0d, ext read %0d, dropped %0d",
             n_kind[K_REG0], n_kind[K_REGW], n_kind[K_REGR], n_kind[K_EXTW], n_kind[K_EXTR], n_kind[K_UNSUP]);
    $display("responses %0d, read errors %0d, write overflow %0d, read overflow %0d",
             n_resp, n_err, n_ovf_wr, n_ovf_rd);
    if (errors == 0) $display("PASS");
    else             $display("FAIL: %0d errors", errors);
    $finish;
end

initial begin
    #(64'd2_000_000_000);
    $display("FAIL: timeout");
    $finish;
end

endmodule

`default_nettype wire
