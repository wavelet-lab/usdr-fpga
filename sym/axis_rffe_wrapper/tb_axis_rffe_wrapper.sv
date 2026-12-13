// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// Testbench for axis_rffe_wrapper. Every bus has a behavioural slave
// (sym/lib/rffe_slave_sym.v) with its own USID and register file. The pin
// level protocol is checked by the axis_rffe_smaster testbench and formal
// harness; this one checks what the wrapper adds:
//   - the fields of the command word: bus, slave address, command, byte0
//     and byte1 (register files of all slaves against a reference model);
//   - the readback register: value, zero upper half, unchanged by writes and
//     held until it is read;
//   - one interrupt beat per read sequence, none for a write or a dropped
//     command;
//   - a bus number of BUS_COUNT or above: no SDATA driven, no sequence start
//     on any bus, error value for a read;
//   - two unread results stop the command port until the first is read;
//   - SCLK high and low time for the given BUS_SPEED and RFFE_SPEED.
`timescale 1ns/1ps
`default_nettype none

module tb_axis_rffe_wrapper #(
    parameter BUS_COUNT    = 4,
    parameter BUS_SPEED    = 100000000,
    parameter RFFE_SPEED   = 12500000,
    parameter REPORT_ERROR = 1,
    parameter EXP_DIV      = 4,         // expected clk periods in half an SCLK period
    parameter SEED         = 1,
    parameter RANDOM_CMDS  = 400
);

localparam [15:0] ERROR_VALUE = 16'hbaad;
localparam [15:0] NO_ANSWER   = REPORT_ERROR ? ERROR_VALUE : 16'h0000;

// clk periods that cover the longest sequence used in the directed tests
// (Extended Register Read of 2 bytes, 46 bit periods)
localparam SEQ_WAIT = 64 * 2 * EXP_DIV + 20;

localparam K_REG0 = 0, K_REGW = 1, K_REGR = 2, K_EXTW = 3, K_EXTR = 4, K_UNSUP = 5;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

wire                 sclk;
wire [BUS_COUNT-1:0] sdata;
wire [BUS_COUNT-1:0] sdata_out;
wire [BUS_COUNT-1:0] sdata_out_eo;

reg         s_cmd_valid = 1'b0;
reg  [31:0] s_cmd_data  = 32'h0;
wire        s_cmd_ready;

wire        m_rb_valid;
wire [31:0] m_rb_data;
reg         m_rb_ready = 1'b0;

reg         m_int_ready = 1'b0;
wire        m_int_valid;

axis_rffe_wrapper #(
    .BUS_COUNT(BUS_COUNT),
    .RFFE_SPEED(RFFE_SPEED),
    .BUS_SPEED(BUS_SPEED),
    .REPORT_ERROR(REPORT_ERROR),
    .ERROR_VALUE(ERROR_VALUE)
) dut (
    .clk(clk),
    .rst(rst),
    .sclk_out(sclk),
    .sdata_in(sdata),
    .sdata_out(sdata_out),
    .sdata_out_eo(sdata_out_eo),
    .s_cmd_valid(s_cmd_valid),
    .s_cmd_data(s_cmd_data),
    .s_cmd_ready(s_cmd_ready),
    .m_rb_valid(m_rb_valid),
    .m_rb_data(m_rb_data),
    .m_rb_ready(m_rb_ready),
    .m_int_ready(m_int_ready),
    .m_int_valid(m_int_valid)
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

reg [7:0] ref_mem [0:BUS_COUNT * 256 - 1];
integer   x_ssc   [0:BUS_COUNT-1];
event     ev_check;

genvar g;
generate
for (g = 0; g < BUS_COUNT; g = g + 1) begin: g_slave
    assign sdata[g] = sdata_out_eo[g] ? sdata_out[g] : 1'bz;
    pulldown (sdata[g]);

    rffe_slave_sym #(.USID(4'hA ^ g)) slave (.sclk(sclk), .sdata(sdata[g]));

    integer a, seed;
    initial begin
        seed = SEED * 131 + g * 7919 + 17;
        x_ssc[g] = 0;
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
        if (slave.n_ssc !== x_ssc[g]) begin
            $display("ERROR @%0t: bus %0d saw %0d sequence starts, expected %0d",
                     $time, g, slave.n_ssc, x_ssc[g]);
            errors = errors + 1;
            x_ssc[g] = slave.n_ssc;
        end
        if (slave.n_abort !== 0 || slave.n_perr !== 0 || slave.n_unknown !== 0) begin
            $display("ERROR @%0t: bus %0d: %0d aborted sequences, %0d parity errors, %0d unknown commands",
                     $time, g, slave.n_abort, slave.n_perr, slave.n_unknown);
            errors = errors + 1;
        end
    end
end
endgenerate

////////////////////////////////////////////////////////////////////////////
// Monitors

reg     mon_sclk   = 1'b0;
integer mon_hi     = 0;
integer mon_lo     = 0;
integer mon_pulses = 0;         // SCLK pulses since reset
integer mon_drive  = 0;         // clk periods with an SDATA driven since reset
integer n_int      = 0;         // interrupt beats since reset
integer int_seed   = SEED + 99;
integer int_mode   = 0;         // 0: always ready, 1: ready 1/4 of the time
reg        p_int   = 1'b0;
reg        p_intr  = 1'b0;
reg        p_rbr   = 1'b0;
reg [31:0] p_rb    = 32'h0;
reg        p_load  = 1'b0;

always @(posedge clk) begin
    if (!rst) begin
        if (sclk && !mon_sclk) begin
            if (mon_pulses != 0 && mon_lo < EXP_DIV) fail("SCLK low time");
            mon_pulses = mon_pulses + 1;
            mon_hi     = 0;
        end
        if (!sclk && mon_sclk) begin
            if (mon_hi != EXP_DIV) fail("SCLK high time");
            mon_lo = 0;
        end
        if (sclk) mon_hi = mon_hi + 1; else mon_lo = mon_lo + 1;

        if ($countones(sdata_out_eo) > 1) fail("more than one bus is driven");
        if (sdata_out_eo != 0) mon_drive = mon_drive + 1;

        if (m_rb_valid !== 1'b1)       fail("m_rb_valid is not 1");
        if (m_rb_data[31:16] !== 16'h0) fail("m_rb_data[31:16] is not 0");

        if (m_int_valid && m_int_ready) n_int = n_int + 1;
        if (p_int && !p_intr && !m_int_valid) fail("m_int_valid dropped before m_int_ready");

        // The readback register changes only together with a new interrupt
        p_load = m_int_valid && !(p_int && !p_intr);
        if (m_rb_data !== p_rb && !p_load) fail("m_rb_data changed without a new result");
    end
    mon_sclk <= sclk;
    p_int    <= m_int_valid && !rst;
    p_intr   <= m_int_ready;
    p_rbr    <= m_rb_ready;
    p_rb     <= m_rb_data;

    m_int_ready <= (int_mode == 0) || (($random(int_seed) & 3) == 0);
end

////////////////////////////////////////////////////////////////////////////
// Reference model of one command

integer    n_kind [0:5];
integer    n_reads   = 0;
integer    n_noans   = 0;
integer    n_nobus   = 0;
integer    x_int     = 0;       // interrupt beats expected
reg        e_read;              // the command is a read sequence
reg [15:0] e_data;              // and its result
reg [15:0] x_rb      = 16'h0;   // result expected in the readback register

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

task model;
    input [31:0] w;
    reg [3:0]  bus, sa;
    reg [7:0]  cmd, b0, b1, adr;
    integer    kind, n, k;
    reg        on_bus, hit;
    begin
        bus  = w[31:28];
        sa   = w[27:24];
        cmd  = w[23:16];
        b0   = w[15:8];
        b1   = w[7:0];
        kind = cmd_kind(cmd);
        n_kind[kind] = n_kind[kind] + 1;

        on_bus = (bus < BUS_COUNT) && (kind != K_UNSUP);
        hit    = on_bus && (sa == usid(bus));
        e_read = (kind == K_REGR) || (kind == K_EXTR);
        e_data = NO_ANSWER;

        if (on_bus) x_ssc[bus] = x_ssc[bus] + 1;
        if (kind != K_UNSUP && bus >= BUS_COUNT) n_nobus = n_nobus + 1;

        // Writes are also taken with the broadcast address
        if (on_bus && (hit || sa == 4'h0)) begin
            case (kind)
            K_REG0: ref_mem[bus * 256] = { 1'b0, cmd[6:0] };
            K_REGW: ref_mem[bus * 256 + cmd[4:0]] = b0;
            K_EXTW: begin
                adr = b0;
                for (k = 0; k <= cmd[3:0]; k = k + 1) begin
                    ref_mem[bus * 256 + adr] = (k == 0) ? b1 : 8'hFF;
                    adr = adr + 1'b1;
                end
            end
            default: ;
            endcase
        end

        if (hit && kind == K_REGR) begin
            e_data = { 8'h00, ref_mem[bus * 256 + cmd[4:0]] };
        end
        if (hit && kind == K_EXTR) begin
            n      = cmd[3:0] + 1;
            adr    = b0 + n - 1;
            e_data = { 8'h00, ref_mem[bus * 256 + adr] };
            if (n > 1) begin
                adr          = adr - 1'b1;
                e_data[15:8] = ref_mem[bus * 256 + adr];
            end
        end

        if (e_read) begin
            n_reads = n_reads + 1;
            x_int   = x_int + 1;
            if (!hit) n_noans = n_noans + 1;
        end
    end
endtask

////////////////////////////////////////////////////////////////////////////
// Stimulus

integer seed = SEED;

function [31:0] word;
    input integer bus;
    input [3:0]   sa;
    input [7:0]   cmd;
    input [7:0]   b0;
    input [7:0]   b1;
    begin
        word = { bus[3:0], sa, cmd, b0, b1 };
    end
endfunction

// Send the command and wait until it is taken
task send;
    input [31:0] w;
    integer t;
    begin
        s_cmd_data  <= w;
        s_cmd_valid <= 1'b1;
        t = 0;
        @(posedge clk);
        while (!s_cmd_ready) begin
            t = t + 1;
            if (t > 200000) begin
                fail("command is not accepted");
                $finish;
            end
            @(posedge clk);
        end
        s_cmd_valid <= 1'b0;
        s_cmd_data  <= $random(seed);
        model(w);
    end
endtask

// Wait for the end of the sequence and for the interrupt of a read
task finish;
    integer t;
    begin
        t = 0;
        @(posedge clk);
        @(posedge clk);
        while (!s_cmd_ready || n_int != x_int) begin
            t = t + 1;
            if (t > 200000) begin
                fail(e_read ? "no interrupt after a read" : "sequence does not end");
                $finish;
            end
            @(posedge clk);
        end
        repeat (3) @(posedge clk);
        if (n_int != x_int) fail("unexpected interrupt");
        -> ev_check;
    end
endtask

// Read the readback register
task read_rb;
    input [15:0] expected;
    begin
        repeat ($random(seed) & 3) @(posedge clk);
        m_rb_ready <= 1'b1;
        @(posedge clk);
        if (m_rb_data !== { 16'h0, expected }) begin
            $display("ERROR @%0t: readback 0x%08x, expected 0x%08x",
                     $time, m_rb_data, { 16'h0, expected });
            errors = errors + 1;
        end
        m_rb_ready <= 1'b0;
        @(posedge clk);
    end
endtask

// One command from start to end; the result of a read is read back
task run;
    input [31:0] w;
    integer drive0, pulses0;
    begin
        drive0  = mon_drive;
        pulses0 = mon_pulses;
        send(w);
        finish;
        if (e_read) begin
            x_rb = e_data;
            read_rb(x_rb);
        end else if (m_rb_data !== { 16'h0, x_rb }) begin
            fail("a write changed the readback register");
        end
        if (cmd_kind(w[23:16]) == K_UNSUP) begin
            if (mon_pulses != pulses0) fail("SCLK ran for a dropped command");
            if (mon_drive != drive0)   fail("SDATA driven for a dropped command");
        end else if (w[31:28] >= BUS_COUNT) begin
            if (mon_pulses == pulses0) fail("no SCLK for a bus without pins");
            if (mon_drive != drive0)   fail("SDATA driven for a bus without pins");
        end else begin
            if (mon_drive == drive0)   fail("SDATA not driven");
        end
    end
endtask

function [31:0] random_word;
    input integer dummy;
    integer   r, bus;
    reg [3:0] sa;
    reg [7:0] cmd;
    begin
        r   = $random(seed) & 31;
        bus = (r == 0) ? ($random(seed) & 15) : ($unsigned($random(seed)) % BUS_COUNT);
        r   = $random(seed) & 31;
        sa  = (r == 0) ? 4'h0 : (r == 1) ? $random(seed) : usid(bus);
        case ($unsigned($random(seed)) % 11)
        0, 1:    cmd = { 1'b1,   7'($random(seed)) };
        2, 3:    cmd = { 3'b010, 5'($random(seed)) };
        4, 5:    cmd = { 3'b011, 5'($random(seed)) };
        6:       cmd = 8'h00;
        7:       cmd = { 4'b0000, 4'($random(seed)) };
        8:       cmd = { 4'b0010, 3'b000, 1'($random(seed)) };
        9:       cmd = { 4'b0010, 4'($random(seed)) };
        default: cmd = { 2'b00, 1'($random(seed)), 1'b1, 4'($random(seed)) };
        endcase
        random_word = { bus[3:0], sa, cmd, 8'($random(seed)), 8'($random(seed)) };
    end
endfunction

integer i, bus, c;
reg [31:0] w1, w2;
reg [15:0] d1, d2;

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_rffe_wrapper.vcd");
        $dumpvars(0, tb_axis_rffe_wrapper);
    end
    for (i = 0; i < 6; i = i + 1) n_kind[i] = 0;

    repeat (8) @(posedge clk);
    rst <= 1'b0;
    repeat (4) @(posedge clk);
    if (m_rb_data !== 32'h0) fail("readback register is not 0 after reset");
    if (m_int_valid !== 1'b0) fail("interrupt after reset");

    // Every sequence on every bus, fields with distinct values
    for (bus = 0; bus < BUS_COUNT; bus = bus + 1) begin
        run(word(bus, usid(bus), 8'h80 | 7'h35 ^ bus, 8'hEE, 8'hDD));     // Register 0 Write
        run(word(bus, usid(bus), 8'h60, 8'h11, 8'h22));                   // Register Read 0
        run(word(bus, usid(bus), 8'h40 | 5'h1C, 8'hA5 ^ bus, 8'h77));     // Register Write
        run(word(bus, usid(bus), 8'h60 | 5'h1C, 8'h00, 8'h00));           // Register Read
        run(word(bus, usid(bus), 8'h00, 8'hC3, 8'h5A ^ bus));             // Extended Write, 1 byte
        run(word(bus, usid(bus), 8'h20, 8'hC3, 8'hFF));                   // Extended Read, 1 byte
        run(word(bus, usid(bus), 8'h00, 8'hC4, 8'h96 ^ bus));
        run(word(bus, usid(bus), 8'h21, 8'hC3, 8'h00));                   // Extended Read, 2 bytes
        for (c = 0; c < 16; c = c + 1) begin
            run(word(bus, usid(bus), 8'h20 | c, 8'hF8 + bus, 8'h00));     // Extended Read, wraps
        end
        run(word(bus, usid(bus), 8'h02, 8'h40, 8'h3C));                   // Extended Write, 3 bytes
        run(word(bus, usid(bus), 8'h21, 8'h40, 8'h00));
        run(word(bus, usid(bus), 8'h21, 8'h41, 8'h00));
        run(word(bus, 4'h0, 8'h40 | 5'h03, 8'h69, 8'h00));                // broadcast write
        run(word(bus, usid(bus), 8'h60 | 5'h03, 8'h00, 8'h00));
        run(word(bus, usid(bus) ^ 4'h5, 8'h40 | 5'h04, 8'h12, 8'h00));    // other slave address
        run(word(bus, usid(bus) ^ 4'h5, 8'h60 | 5'h04, 8'h00, 8'h00));
        run(word(bus, usid(bus), 8'h10, 8'h00, 8'h00));                   // not supported
        run(word(bus, usid(bus), 8'h3F, 8'h00, 8'h00));
    end

    // Bus numbers without pins
    for (bus = BUS_COUNT; bus < 16; bus = bus + 1) begin
        run(word(bus, usid(bus), 8'h40 | 5'h02, 8'h55, 8'h00));
        run(word(bus, usid(bus), 8'h60 | 5'h02, 8'h00, 8'h00));
        run(word(bus, usid(bus), 8'h00, 8'h10, 8'hAA));
        run(word(bus, usid(bus), 8'h21, 8'h10, 8'h00));
    end

    // Results that are not read: the first stays in the readback register,
    // the second waits in the master and stops the command port
    w1 = word(0, usid(0), 8'h60 | 5'h1C, 8'h00, 8'h00);
    w2 = word(BUS_COUNT - 1, usid(BUS_COUNT - 1), 8'h21, 8'hC3, 8'h00);
    send(w1);
    d1 = e_data;
    finish;
    send(w2);
    d2 = e_data;
    x_int = x_int - 1;              // no interrupt until the first result is read
    repeat (SEQ_WAIT) @(posedge clk);
    if (s_cmd_ready) fail("command port is open with two unread results");
    if (n_int != x_int) fail("interrupt for a result that is not in the readback register");
    s_cmd_data  <= word(0, usid(0), 8'h40 | 5'h05, 8'h99, 8'h00);
    s_cmd_valid <= 1'b1;
    repeat (SEQ_WAIT) @(posedge clk);
    if (s_cmd_ready) fail("command taken with two unread results");
    if (mon_sclk)    fail("SCLK runs with two unread results");
    s_cmd_valid <= 1'b0;
    @(posedge clk);
    x_int = x_int + 1;
    read_rb(d1);
    x_rb = d2;
    finish;
    read_rb(d2);
    run(word(0, usid(0), 8'h60 | 5'h05, 8'h00, 8'h00));                   // the write was not taken

    // Interrupt that is not taken: the next result waits in the master even
    // when the readback register was read, and gets its own interrupt
    @(posedge clk);
    force m_int_ready = 1'b0;
    send(w1);
    d1 = e_data;
    i = 0;
    while (!m_int_valid && i < 200000) begin
        @(posedge clk);
        i = i + 1;
    end
    read_rb(d1);
    send(w2);
    d2 = e_data;
    repeat (SEQ_WAIT) @(posedge clk);
    if (m_rb_data !== { 16'h0, d1 }) fail("readback register changed under a waiting interrupt");
    if (n_int != x_int - 2)          fail("interrupt taken without m_int_ready");
    release m_int_ready;
    x_rb = d2;
    finish;
    read_rb(d2);

    // Random commands, slow interrupt acknowledge in the second half
    for (i = 0; i < RANDOM_CMDS; i = i + 1) begin
        int_mode = (i >= RANDOM_CMDS / 2);
        run(random_word(0));
        repeat ($random(seed) & 3) @(posedge clk);
    end

    // Reset clears the readback register and a waiting interrupt
    int_mode = 0;
    @(posedge clk);
    m_int_ready <= 1'b0;
    force m_int_ready = 1'b0;
    send(word(0, usid(0), 8'h60, 8'h00, 8'h00));
    x_int = x_int - 1;
    i = 0;
    while (!m_int_valid && i < 200000) begin
        @(posedge clk);
        i = i + 1;
    end
    if (!m_int_valid) fail("no interrupt before the reset test");
    rst <= 1'b1;
    repeat (4) @(posedge clk);
    rst <= 1'b0;
    release m_int_ready;
    repeat (4) @(posedge clk);
    if (m_int_valid !== 1'b0) fail("interrupt after reset");
    if (m_rb_data !== 32'h0)  fail("readback register is not 0 after reset");
    if (!s_cmd_ready)         fail("command port closed after reset");
    x_rb = 16'h0;
    run(word(0, usid(0), 8'h60 | 5'h1C, 8'h00, 8'h00));

    $display("commands: reg0 %0d regw %0d regr %0d extw %0d extr %0d dropped %0d; reads %0d (no answer %0d), no pins %0d, interrupts %0d",
             n_kind[K_REG0], n_kind[K_REGW], n_kind[K_REGR], n_kind[K_EXTW], n_kind[K_EXTR],
             n_kind[K_UNSUP], n_reads, n_noans, n_nobus, n_int);
    if (errors == 0) $display("PASS");
    else             $display("FAIL: %0d errors", errors);
    $finish;
end

initial begin
    #2000000000;
    $display("FAIL: timeout");
    $finish;
end

endmodule

`default_nettype wire
