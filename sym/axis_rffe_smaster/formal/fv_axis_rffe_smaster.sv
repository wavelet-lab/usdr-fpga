// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_rffe_smaster (2 buses).
//
// The harness is a pin-level reference of the RFFE command sequences,
// written from the bus side: it counts the SCLK pulses of a sequence and
// derives from the pulse number alone who drives SDATA and with which bit.
// It does not look at the state of the DUT. (The probe ports pr_* are used
// only by the HELPERS invariants that make the properties inductive.)
//
// Environment: s_valid, s_busno, s_sa, s_cmd, s_data and m_rx_ready are free
// in every cycle (no stream rules are assumed on the request port). sdata_i
// is free in every cycle on both buses, so the result does not depend on
// what the slave or the idle bus does away from the sampling point.
// CMD restricts the commands sent, MAX_BC the byte count of the extended
// commands.
//
// Properties, for the sequence of the accepted command on the selected bus:
//   a_ssc_*      sequence start: SDATA driven high for one bit period, low
//                for one bit period, SCLK low, then the first SCLK pulse
//   a_sclk_*     SCLK high for DIV cycles, low for DIV cycles; exactly
//                13 + 9 W + 1 pulses for a write, + 9 R + 1 for a read
//                (W, R: frames sent and read, from the command bits)
//   a_tx_*       command frame = SA, command, odd parity; then W frames =
//                s_data bytes (0xFF past DATA_WR_COUNT) with odd parity; each
//                bit driven for its whole bit period
//   a_park_*     bus park: 0 while SCLK is high, released when it falls
//   a_rx_release SDATA released for the read frames and the slave's bus park
//   a_idle_*     SCLK low and SDATA released outside a sequence
//   a_other_bus  the bus not selected is never driven
//   a_ready      s_ready exactly when no sequence runs and no response waits
//                (a sequence ends 1.5 bit periods after the last SCLK fall)
//   a_resp_valid one response per read, per command when NOTIFY_ALL, at the
//                end of the sequence, held until m_rx_ready; none otherwise
//   a_resp_data  the bits taken from sdata_i of the selected bus at the SCLK
//                falling edges, last DATA_RD_COUNT bytes, zero extended;
//                ERROR_VALUE on a parity error (ERROR_SET) or dropped command
//   a_drop_*     a not supported command starts no sequence
//
// The cover properties are listed at the end of the file.
`default_nettype none

module fv_axis_rffe_smaster #(
    // Commands sent: 0 any, 1 Register 0 Write, 2 Register Write,
    // 3 Register Read, 4 Extended Register Write, 5 Extended Register Read,
    // 6 not supported ones
    parameter integer CMD        = 0,
    parameter integer MAX_BC     = 15,
    parameter integer DIV        = 1,
    parameter integer WR_COUNT   = 2,
    parameter integer RD_COUNT   = 2,
    parameter         NOTIFY_ALL = 1'b0,
    parameter         ERROR_SET  = 1'b1,
    parameter         HELPERS    = 1'b0
)(
    input wire clk
);

// DUT internals, connected by probes.ys
localparam DIVB = (DIV <= 2) ? 1 : $clog2(DIV);
(* keep *) wire [3:0]      pr_state;
(* keep *) wire [3:0]      pr_bit_cnt;
(* keep *) wire [4:0]      pr_wr_left;
(* keep *) wire [4:0]      pr_rd_left;
(* keep *) wire [DIVB-1:0] pr_div;
(* keep *) wire            pr_phase;
(* keep *) wire [1:0]      pr_bus_sel;
(* keep *) wire [12 + WR_COUNT * 8 - 1:0] pr_tx_sr;
(* keep *) wire            pr_tx_par;
(* keep *) wire            pr_rx_par;
(* keep *) wire            pr_rx_err;
(* keep *) wire            pr_rx_d_stb;
(* keep *) wire            pr_rx_p_stb;
(* keep *) wire [1:0]      pr_sdata_s;
(* keep *) wire            pr_notify;

localparam WRB = WR_COUNT * 8;
localparam RDB = RD_COUNT * 8;
localparam [31:0] ERROR_VALUE = 32'hdeadbeef;

localparam [2:0] K_REG0 = 3'd1, K_REGW = 3'd2, K_REGR = 3'd3,
                 K_EXTW = 3'd4, K_EXTR = 3'd5, K_UNSUP = 3'd6;

function [2:0] kind_of;
    input [7:0] cmd;
    begin
        casez (cmd)
        8'b1???????: kind_of = K_REG0;
        8'b010?????: kind_of = K_REGW;
        8'b011?????: kind_of = K_REGR;
        8'b0000????: kind_of = K_EXTW;
        8'b0010????: kind_of = K_EXTR;
        default:     kind_of = K_UNSUP;
        endcase
    end
endfunction

reg rst = 1'b1;
always @(posedge clk) rst <= 1'b0;

////////////////////////////////////////////////////////////////////////////
// Environment

(* anyseq *) reg           s_valid;
(* anyseq *) reg           s_busno;
(* anyseq *) reg [3:0]     s_sa;
(* anyseq *) reg [7:0]     s_cmd;
(* anyseq *) reg [WRB-1:0] s_data;
(* anyseq *) reg           m_rx_ready;
(* anyseq *) reg [1:0]     sdata_i;

wire             s_ready;
wire             m_rx_valid;
wire [RDB-1:0]   m_rx_data;
wire             sclk;
wire [1:0]       sdata_o;
wire [1:0]       sdata_t;

wire [2:0] s_kind = kind_of(s_cmd);
always @(*) begin
    if (s_valid) begin
        assume (CMD == 0 || s_kind == CMD);
        if (s_kind == K_EXTW || s_kind == K_EXTR) assume (s_cmd[3:0] <= MAX_BC);
    end
end

axis_rffe_smaster #(
    .BUS_COUNT(2),
    .CLOCK_DIV(DIV),
    .ERROR_SET(ERROR_SET),
    .ERROR_VALUE(ERROR_VALUE),
    .DATA_WR_COUNT(WR_COUNT),
    .DATA_RD_COUNT(RD_COUNT),
    .NOTIFY_ALL(NOTIFY_ALL)
) dut (
    .clk(clk),
    .rst(rst),
    .sclk_o(sclk),
    .sdata_o(sdata_o),
    .sdata_t(sdata_t),
    .sdata_i(sdata_i),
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

////////////////////////////////////////////////////////////////////////////
// Reference: the command in flight

wire accept = !rst && s_valid && s_ready;

reg             busy     = 1'b0;    // a sequence runs
reg             resp_due = 1'b0;    // a response waits
reg [RDB-1:0]   exp_resp;

reg             sh_bus;
reg [3:0]       sh_sa;
reg [7:0]       sh_cmd;
reg [WRB-1:0]   sh_data;
wire [2:0]      sh_kind = kind_of(sh_cmd);

// Frames after the command frame, from the command bits
wire [4:0] sh_w = (sh_kind == K_EXTW) ? sh_cmd[3:0] + 5'd2 :
                  (sh_kind == K_EXTR || sh_kind == K_REGW) ? 5'd1 : 5'd0;
wire [4:0] sh_r = (sh_kind == K_EXTR) ? sh_cmd[3:0] + 5'd1 :
                  (sh_kind == K_REGR) ? 5'd1 : 5'd0;

// SCLK pulses: 1 .. n_mst carry a bit from the master, n_mst + 1 is its bus
// park, then 9 per read frame and the slave's bus park
wire [7:0] n_mst = 8'd13 + 8'd9 * sh_w;
wire [7:0] n_slv = 8'd9 * sh_r;
wire [7:0] n_all = n_mst + 8'd1 + ((sh_r != 0) ? n_slv + 8'd1 : 8'd0);

localparam CW = $clog2(4 * DIV + 2);

reg          prev_sclk = 1'b0;
reg [7:0]    pulse     = 8'd0;      // SCLK rising edges of the sequence so far
reg [CW-1:0] tc        = 0;         // cycles since the command was accepted
reg [CW-1:0] hi_run    = 0;         // length of the SCLK high / low time
reg [CW-1:0] lo_run    = 0;         //  up to the previous cycle
reg [4:0]    fr        = 5'd0;      // frame and bit of the current pulse
reg [3:0]    bi        = 4'd0;
reg [3:0]    sbi       = 4'd0;      // bit of the current read frame pulse

wire rise = sclk && !prev_sclk;
wire fall = !sclk && prev_sclk;

wire [7:0]    pulse_now = pulse + rise;
wire [CW-1:0] hi_now    = sclk ? hi_run + 1'b1 : 0;
wire [CW-1:0] lo_now    = sclk ? 0 : (lo_run == 3 * DIV + 1) ? lo_run : lo_run + 1'b1;

wire       fr_last = (bi == ((fr == 0) ? 4'd12 : 4'd8));
wire [4:0] fr_now  = !rise ? fr : (pulse == 0) ? 5'd0 : fr_last ? fr + 1'b1 : fr;
wire [3:0] bi_now  = !rise ? bi : (pulse == 0 || fr_last) ? 4'd0 : bi + 1'b1;
wire [3:0] sbi_now = !rise ? sbi : (pulse == n_mst + 8'd1 || sbi == 4'd8) ? 4'd0 : sbi + 1'b1;

wire in_ssc  = busy && pulse_now == 0;
wire in_mst  = busy && pulse_now != 0 && pulse_now <= n_mst;
wire in_park = busy && pulse_now == n_mst + 8'd1;
wire in_slv  = busy && pulse_now >  n_mst + 8'd1;

// The sequence is over 3 half bit periods after its last SCLK falling edge
wire done = busy && pulse == n_all && !sclk && lo_now == 3 * DIV;

// Expected bit from the master
wire [11:0] sh_frame = { sh_sa, sh_cmd };
reg  [7:0]  sh_byte;
integer k;
always @(*) begin
    sh_byte = 8'hFF;
    for (k = 0; k < WR_COUNT; k = k + 1) begin
        if (fr_now == k + 1) sh_byte = sh_data[k * 8 +: 8];
    end
end
wire [11:0] sh_frame_sh = sh_frame << bi_now;
wire [7:0]  sh_byte_sh  = sh_byte << bi_now[2:0];
wire exp_bit = (fr_now == 0) ? ((bi_now < 12) ? sh_frame_sh[11] : ~^sh_frame) :
                               ((bi_now < 8)  ? sh_byte_sh[7]   : ~^sh_byte);

// Read data as a slave gives it: the level of SDATA when SCLK falls
wire            sd_sel = sh_bus ? sdata_i[1] : sdata_i[0];
reg             prev_sd;
reg [RDB-1:0]   exp_rd;
reg             exp_acc;
reg             exp_err;

wire rd_fall = busy && fall && pulse > n_mst + 8'd1 && pulse <= n_mst + 8'd1 + n_slv;

always @(posedge clk) begin
    prev_sclk <= !rst && sclk;
    prev_sd   <= sd_sel;

    if (rst) begin
        busy     <= 1'b0;
        resp_due <= 1'b0;
        pulse    <= 8'd0;
        hi_run   <= 0;
        lo_run   <= 0;
    end else begin
        hi_run <= hi_now;
        lo_run <= lo_now;
        if (tc != 4 * DIV + 1) tc <= tc + 1'b1;

        if (rise) begin
            pulse <= pulse_now;
            fr    <= fr_now;
            bi    <= bi_now;
            sbi   <= sbi_now;
        end

        if (rd_fall) begin
            if (sbi < 8) begin
                exp_rd  <= { exp_rd[RDB-2:0], prev_sd };
                exp_acc <= exp_acc ^ prev_sd;
            end else begin
                exp_err <= exp_err || (prev_sd == exp_acc);     // odd parity
                exp_acc <= 1'b0;
            end
        end

        if (done) begin
            busy     <= 1'b0;
            resp_due <= (sh_r != 0) || NOTIFY_ALL;
            exp_resp <= (ERROR_SET && exp_err) ? ERROR_VALUE : exp_rd;
        end

        if (m_rx_valid && m_rx_ready) begin
            resp_due <= 1'b0;
        end

        if (accept) begin
            if (s_kind == K_UNSUP) begin
                resp_due <= NOTIFY_ALL;
                exp_resp <= ERROR_SET ? ERROR_VALUE : 0;
            end else begin
                busy    <= 1'b1;
                pulse   <= 8'd0;
                tc      <= 1;
                sh_bus  <= s_busno;
                sh_sa   <= s_sa;
                sh_cmd  <= s_cmd;
                sh_data <= s_data;
                exp_rd  <= 0;
                exp_acc <= 1'b0;
                exp_err <= 1'b0;
            end
        end
    end
end

////////////////////////////////////////////////////////////////////////////
// Properties

wire sel_t = sh_bus ? sdata_t[1] : sdata_t[0];
wire sel_o = sh_bus ? sdata_o[1] : sdata_o[0];
wire oth_t = sh_bus ? sdata_t[0] : sdata_t[1];

always @(posedge clk) begin
    if (!rst) begin
        // Request and response ports
        a_ready:      assert (s_ready == (!busy && !resp_due));
        a_resp_valid: assert (m_rx_valid == resp_due);
        if (m_rx_valid)
            a_resp_data: assert (m_rx_data == exp_resp);

        // Outside a sequence
        if (!busy) begin
            a_idle_sclk:  assert (!sclk);
            a_idle_sdata: assert (sdata_t == 2'b11);
        end
        if (busy)
            a_other_bus:  assert (oth_t);

        // Sequence start
        if (in_ssc) begin
            a_ssc_sclk:   assert (sclk == (tc == 4 * DIV + 1));
            a_ssc_drive:  assert (!sel_t);
            a_ssc_level:  assert (sel_o == (tc <= 2 * DIV));
        end
        if (busy && rise && pulse == 0)
            a_ssc_first:  assert (tc == 4 * DIV + 1);

        // SCLK
        if (busy) begin
            a_sclk_high:  assert (hi_now <= DIV);
            if (fall)
                a_sclk_high_min: assert (hi_run == DIV);
            if (rise && pulse != 0)
                a_sclk_low_min:  assert (lo_run == DIV);
            if (pulse != 0 && pulse != n_all)
                a_sclk_low:      assert (lo_now <= DIV);
            a_sclk_pulses: assert (pulse_now <= n_all);
        end

        // Frames from the master
        if (in_mst) begin
            a_tx_drive:   assert (!sel_t);
            a_tx_bit:     assert (sel_o == exp_bit);
        end

        // Bus park by the master
        if (in_park) begin
            if (sclk) begin
                a_park_drive:   assert (!sel_t);
                a_park_level:   assert (!sel_o);
            end else begin
                a_park_release: assert (sel_t);
            end
        end

        // Read frames and bus park of the slave
        if (in_slv)
            a_rx_release: assert (sel_t);

        // A dropped command leaves the bus alone
        if ($past(accept) && $past(s_kind) == K_UNSUP) begin
            a_drop_idle:  assert (!busy && !sclk && sdata_t == 2'b11);
        end
    end
end

////////////////////////////////////////////////////////////////////////////
// Helper invariants: DUT state against the reference, for the unbounded
// proof. The DUT registers change with the SCLK rising edge, one cycle before
// the reference counters, hence the *_now values.

localparam [3:0]
    ST_IDLE = 4'd0, ST_SSC1 = 4'd1, ST_SSC0 = 4'd2, ST_TXD = 4'd3, ST_TXP = 4'd4,
    ST_BPM  = 4'd5, ST_RXD  = 4'd6, ST_RXP  = 4'd7, ST_BPS = 4'd8, ST_END = 4'd9;

generate if (HELPERS) begin: g_helpers
    // Reversed frame and data, as the DUT loads them
    wire [12 + WRB - 1:0] sh_tx;
    genvar i, j;
    for (i = 0; i < 12; i = i + 1) begin: g_cmd
        assign sh_tx[11 - i] = sh_frame[i];
    end
    for (j = 0; j < WR_COUNT; j = j + 1) begin: g_byte
        for (i = 0; i < 8; i = i + 1) begin: g_bit
            assign sh_tx[12 + j * 8 + (7 - i)] = sh_data[j * 8 + i];
        end
    end

    // Bits already started: 12 + 8 per data frame
    wire [7:0] sent = (pulse_now == 0) ? 8'd0 :
                      (fr_now == 0)    ? ((bi_now < 12) ? bi_now + 8'd1 : 8'd12) :
                                     8'd12 + 8'd8 * (fr_now - 5'd1) + ((bi_now < 8) ? bi_now + 8'd1 : 8'd8);
    wire [12 + WRB - 1:0] ones   = {(12 + WRB){1'b1}};
    wire [12 + WRB - 1:0] tx_exp = (sent >= 12 + WRB) ? ones : ((sh_tx >> sent) | ~(ones >> sent));

    // Parity of the bits of the current frame already started
    wire [11:0] fr_mask  = ~(12'hFFF >> ((bi_now < 12) ? bi_now + 4'd1 : 4'd12));
    wire [7:0]  by_mask  = ~(8'hFF >> ((bi_now < 8) ? bi_now + 4'd1 : 4'd8));
    reg  [7:0]  cur_byte;
    integer n;
    always @(*) begin
        cur_byte = 8'hFF;
        for (n = 0; n < WR_COUNT; n = n + 1) begin
            if (fr_now == n + 1) cur_byte = sh_data[n * 8 +: 8];
        end
    end
    wire par_exp = (fr_now == 0) ? ~^(sh_frame & fr_mask) : ~^(cur_byte & by_mask);

    wire [7:0] slv_pulse = pulse_now - n_mst - 8'd1;     // 1 .. 9 R, then the bus park
    wire       hi        = (pr_phase == 1'b0);

    always @(posedge clk) begin
        if (!rst) begin
            h_state_range: assert (pr_state <= ST_END);
            h_busy:        assert (busy == (pr_state != ST_IDLE));
            h_div:         assert (pr_div < DIV);
            h_one_at_once: assert (!(busy && resp_due));
            h_notify:      assert (!busy || pr_notify == ((sh_r != 0) || NOTIFY_ALL));
            h_prev_sclk:   assert (prev_sclk == (pr_state >= ST_TXD && pr_state <= ST_BPS &&
                                                 (hi ? pr_div != 0 : pr_div == 0)));

            if (busy) begin
                h_bus_sel: assert (pr_bus_sel == (sh_bus ? 2'b10 : 2'b01));

                // Bit period timer against the run lengths seen on the pins
                if (pr_state == ST_SSC1)
                    h_ssc1: assert (pulse_now == 0 && tc == pr_div + (pr_phase ? DIV : 0) + 1);
                if (pr_state == ST_SSC0)
                    h_ssc0: assert (pulse_now == 0 && tc == 2 * DIV + pr_div + (pr_phase ? DIV : 0) + 1);
                if (pr_state >= ST_TXD && pr_state <= ST_BPS) begin
                    h_clk_phase: assert (sclk == hi && pulse_now != 0);
                    h_clk_run:   assert (hi ? (hi_now == pr_div + 1) : (lo_now == pr_div + 1));
                end
                if (pr_state == ST_END)
                    h_end: assert (pulse_now == n_all && !sclk && lo_now == DIV + pr_div + (pr_phase ? DIV : 0) + 1);

                // Position in the sequence
                if (pr_state == ST_SSC1 || pr_state == ST_SSC0)
                    h_pos_ssc: assert (pr_bit_cnt == 12 && pr_wr_left == sh_w && pr_rd_left == sh_r);
                if (pr_state == ST_TXD)
                    h_pos_txd: assert (pulse_now <= n_mst && fr_now <= sh_w && pr_wr_left == sh_w - fr_now &&
                                       pr_rd_left == sh_r &&
                                       bi_now < ((fr_now == 0) ? 12 : 8) &&
                                       pr_bit_cnt == ((fr_now == 0) ? 11 : 7) - bi_now);
                if (pr_state == ST_TXP)
                    h_pos_txp: assert (pulse_now <= n_mst && fr_now <= sh_w && pr_wr_left == sh_w - fr_now &&
                                       pr_rd_left == sh_r &&
                                       bi_now == ((fr_now == 0) ? 12 : 8) && pr_bit_cnt == 0);
                if (pr_state == ST_BPM)
                    h_pos_bpm: assert (pulse_now == n_mst + 1 && pr_wr_left == 0 && pr_rd_left == sh_r);
                if (pr_state == ST_RXD)
                    h_pos_rxd: assert (pulse_now > n_mst + 1 && pulse_now <= n_mst + 1 + n_slv &&
                                       sbi_now < 8 && pr_bit_cnt == 7 - sbi_now &&
                                       slv_pulse == 9 * (sh_r - pr_rd_left - 1) + sbi_now + 1 &&
                                       pr_rd_left < sh_r);
                if (pr_state == ST_RXP)
                    h_pos_rxp: assert (pulse_now > n_mst + 1 && pulse_now <= n_mst + 1 + n_slv &&
                                       sbi_now == 8 && pr_bit_cnt == 0 &&
                                       slv_pulse == 9 * (sh_r - pr_rd_left) &&
                                       pr_rd_left < sh_r);
                if (pr_state == ST_BPS)
                    h_pos_bps: assert (sh_r != 0 && pulse_now == n_all && pr_rd_left == 0);
                if (pr_state >= ST_RXD)
                    h_pos_rx:  assert (pr_wr_left == 0);
                if (pr_state == ST_END)
                    h_pos_end: assert (pr_wr_left == 0 && pr_rd_left == 0);

                // Frame and bit counters of the reference while the master sends
                if (pulse_now != 0 && pulse_now <= n_mst)
                    h_pulse: assert (pulse_now == ((fr_now == 0) ? bi_now + 8'd1 : 8'd13 + 8'd9 * (fr_now - 5'd1) + bi_now + 8'd1) &&
                                     (pr_state == ST_TXD || pr_state == ST_TXP));

                // Data still to send and running parity
                if (pr_state == ST_SSC1 || pr_state == ST_SSC0 ||
                    pr_state == ST_TXD  || pr_state == ST_TXP)
                    h_tx_sr:  assert (pr_tx_sr == tx_exp);
                if (pr_state == ST_SSC1 || pr_state == ST_SSC0)
                    h_tx_par0: assert (pr_tx_par);
                if (pr_state == ST_TXD)
                    h_tx_par: assert (pr_tx_par == par_exp);
                if (pr_state == ST_TXP)
                    h_tx_par1: assert (pr_tx_par);

                // Drive
                if (pr_state >= ST_SSC1 && pr_state <= ST_TXP)
                    h_drive:   assert (sdata_t == ~pr_bus_sel);
                if (pr_state >= ST_RXD)
                    h_release: assert (sdata_t == 2'b11);
            end

            // Read path: sdata_s holds the level at the last SCLK fall and
            // is used one cycle later
            h_stb_excl: assert (!(pr_rx_d_stb && pr_rx_p_stb));
            if (pr_rx_d_stb || pr_rx_p_stb)
                h_stb_when: assert (busy && fall && pulse > n_mst + 1 &&
                                    pulse <= n_mst + 1 + n_slv &&
                                    pr_rx_d_stb == (sbi < 8) &&
                                    prev_sd == (sh_bus ? pr_sdata_s[1] : pr_sdata_s[0]));
            if (rd_fall)
                h_stb_fall: assert (pr_rx_d_stb || pr_rx_p_stb);

            // What was read so far
            if (busy) begin
                h_rd_data: assert (m_rx_data == exp_rd);
                h_rd_err:  assert (pr_rx_err == exp_err);
                h_rd_par:  assert (pr_rx_par == !exp_acc);
            end
            if (busy && pr_state <= ST_BPM) begin
                h_rd_none: assert (exp_rd == 0 && !exp_err && !exp_acc && pr_rx_par &&
                                   !pr_rx_d_stb && !pr_rx_p_stb);
            end
        end
    end
end endgenerate

////////////////////////////////////////////////////////////////////////////
// Cover: every command runs to its end; the corner cases are reachable

reg       seen_done   = 1'b0;
reg       seen_bus    = 1'b0;
reg       done_prev   = 1'b0;
reg [2:0] accepted    = 3'd0;

always @(posedge clk) begin
    done_prev <= !rst && done;
    if (!rst && done) begin
        seen_done <= 1'b1;
        seen_bus  <= sh_bus;
    end
    if (accept && accepted != 3'd7) accepted <= accepted + 1'b1;

    if (!rst) begin
        c_reg0_write:       cover (done && sh_kind == K_REG0);
        c_reg_write:        cover (done && sh_kind == K_REGW);
        c_reg_read:         cover (done && sh_kind == K_REGR && !exp_err);
        c_reg_read_parity:  cover (done && sh_kind == K_REGR && exp_err && exp_rd != 0);
        c_ext_write_1:      cover (done && sh_kind == K_EXTW && sh_cmd[3:0] == 0);
        c_ext_write_fill:   cover (done && sh_kind == K_EXTW && sh_w > WR_COUNT);
        c_ext_write_max:    cover (done && sh_kind == K_EXTW && sh_cmd[3:0] == MAX_BC);
        c_ext_read_1:       cover (done && sh_kind == K_EXTR && sh_cmd[3:0] == 0 && !exp_err);
        c_ext_read_more:    cover (done && sh_kind == K_EXTR && sh_r > RD_COUNT && !exp_err);
        c_ext_read_max:     cover (done && sh_kind == K_EXTR && sh_cmd[3:0] == MAX_BC && !exp_err);
        c_ext_read_parity:  cover (done && sh_kind == K_EXTR && exp_err);
        c_drop_reserved:    cover (accept && s_cmd[7:4] == 4'b0001);
        c_drop_long:        cover (accept && s_cmd[7:4] == 4'b0011);
        c_bus1:             cover (done && sh_bus);
        c_other_bus_next:   cover (done && seen_done && sh_bus != seen_bus);
        c_back_to_back:     cover (accept && done_prev);
        c_resp:             cover (m_rx_valid && m_rx_ready);
        c_resp_data:        cover (m_rx_valid && !exp_err && m_rx_data[7:0] == 8'hA5 &&
                                   sh_kind == K_REGR);
        c_resp_error:       cover (m_rx_valid && m_rx_data == ERROR_VALUE[RDB-1:0]);
        c_resp_stalled:     cover (m_rx_valid && !m_rx_ready && $past(m_rx_valid && !m_rx_ready) && s_valid);
        c_resp_then_cmd:    cover (accept && accepted != 0 && $past(m_rx_valid && m_rx_ready));
        c_three_commands:   cover (done && accepted == 3'd3);
    end
end

endmodule

`default_nettype wire
