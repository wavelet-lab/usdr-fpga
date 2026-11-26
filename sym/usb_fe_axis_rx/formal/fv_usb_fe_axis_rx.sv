// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for usb_fe_axis_rx (SymbiYosys).
//
// usb_fe_axis_rx moves AXI-S streams (one per IN endpoint, index k -> EP k+1
// with the default AUX_BUS_IDX_TO_EP / AUX_BUS_EP_TO_IDX maps) into the IN
// rings of usb2_tran_if (mmfifo write port) and talks to usb2_tran_if over
// updfifo / cnffifo (see the usb2_tran_if header):
//   ring packet  = header DW + payload DW, wrapping in the ring of the EP;
//                  header bytes 2,3 = {setup=0, 4'b0, len[10:8]}, len[7:0],
//                  len = payload bytes - 1 (0x7ff: zero length packet)
//   cnffifo      {DW written - 1 (header included), ep}: packet queued
//                {2'b10, s, 6'bx, ep}: halt (s = 1) / un-halt the endpoint
//   updfifo      {len[10:2] of the header, ep}: packet ACKed by the host,
//                  its ring space (len[10:2] + 2 DW, sign extended) is free
//                {2'b10, 7'h7f, ep}: endpoint reset (empty ring, pointer 0)
//
// Environment
//   * reset in cycle 0 only (RAMs not reset: arbitrary content).
//   * Endpoint configuration (cfg_ep_*): for EP k+1 (k < N) constant,
//     symbolic: ring base / size, max packet <= MAXDW DW, ring >= max packet
//     + 2 DW (the margin the DUT waits for), ring inside the RAM. Other
//     endpoints: arbitrary each cycle.
//   * Streams k: AXI-S (valid / data / last / keep held until ready),
//     keep = 4'hf on non-last beats; last beat keep 1, 3, 7, f, and 0 when
//     KEEP0 = 1 and PUSH_ZERO_DP = 1 (no bytes in this beat: frame end only;
//     a frame that is just such a beat is a zero length packet).
//   * mmfifo_ready, cnffifo_ready free (LIVE: low <= 2 cycles in a row).
//   * updfifo (usb2_tran_if + host): AXI-S; reset messages for any IN EP
//     1..15 at any time (RST_ANY = 0: only for EP 1..N); ACK messages for
//     EP k+1 free 1..(max packet + 1) DW, never more than usb2_tran_if knows
//     to be queued (cnffifo minus earlier ACKs). The ACK length is not tied
//     to packet boundaries (the DUT only adds it), so the env is a superset.
//   * stall inputs free (STALLS = 0: 0).
//
// Reference model, per EP k: configured (reset message seen), write pointer
// (next header slot), DW written and not ACKed (outst), DW usb2_tran_if knows
// (tavail), halt state last reported. Packetizer: a packet is the beats of
// one stream up to `last` or max packet DW, whichever comes first.
//
// Property groups (CHECK bit mask)
//   A (0x01) interface protocol
//     A1 sn_axis_endpoint_rx_ready: at most one, only for a configured EP;
//        a stream handshake happens only together with the mmfifo write of
//        that beat (empty beat: no write), no write without one except the
//        header
//     A2 mmfifo AXI: valid held, address / data stable (header bytes)
//     A3 cnffifo AXI: valid held, data stable
//   B (0x02) data path
//     B1 one packet at a time: beats of one stream, no beat while the
//        header of the closed packet is pending
//     B2 beat data == stream data, address = ring base + (wptr + 1 + i) mod
//        ring size (no beat lost / duplicated / misplaced, ring wrap)
//     B3 header after the last beat: address = ring base + wptr, length =
//        bytes - 1 from keep, packet cut at `last` or max packet size;
//        zero length packet = header only (PUSH_ZERO_DP = 1)
//     B4 no write outside the free ring space (unACKed data never
//        overwritten)
//   C (0x04) usb2_tran_if messages
//     C1 one cnffifo {DW - 1, ep} per header, after it
//     C2 stall messages for mapped EPs only, alternating halt / un-halt,
//        none without a change of the stall input
//     C3 an endpoint reset is not taken in the middle of a packet of the
//        same EP
//   D (0x08) liveness (LIVE = 1, bounded, fair environment: mmfifo / cnffifo
//      ready low <= 2 cycles, stream gaps inside a packet <= 2 cycles, each
//      halt input changes at most once)
//     D1 a stream with valid and room in the ring (by the model) gets a
//        handshake within TL cycles, whatever the other streams do
//        (RR_PRIO = 1 only: fixed priority starves the lower indexes)
//     D2 a stall input change is reported within TL cycles
//     D3 a pending updfifo message is taken within TL cycles
//   H (0x10) helper invariants (white-box, probes.ys), for k-induction
//   E (0x80) covers
`default_nettype none

module fv_usb_fe_axis_rx #(
    parameter N       = 2,      // AUX_BUS_RX
    parameter RW      = 8,      // RAM_WIDTH
    parameter PW      = 4,      // RAM_PARAGRAPH_WIDTH
    parameter PZ      = 1,      // PUSH_ZERO_DP
    parameter RR      = 0,      // RR_PRIO
    parameter MAXDW   = 4,      // max packet size limit of the symbolic config
    parameter KEEP0   = 1,
    parameter RST_ANY = 1,
    parameter STALLS  = 1,
    parameter LIVE    = 0,
    parameter EASY    = 0,      // LIVE: mmfifo / cnffifo always ready, no gaps in a packet
    parameter TL      = 40,
    parameter [15:0] CHECK = 16'h00ff
) (
    input  wire            clk,

    input  wire [N-1:0]    s_valid,
    input  wire [N-1:0]    s_last,
    input  wire [N*32-1:0] s_data,
    input  wire [N*4-1:0]  s_keep,
    input  wire [N-1:0]    s_stall,

    input  wire            mm_ready,
    input  wire            cnf_ready,

    input  wire            u_valid,
    input  wire            u_rst,
    input  wire [3:0]      u_ep,
    input  wire [8:0]      u_n,

    input  wire [RW-1:PW]  x_off,
    input  wire [RW-2:PW]  x_fz,
    input  wire [8:0]      x_sz,
    input  wire [8:0]      x_sz2
);

localparam AW   = RW - 2;           // DW address bits
localparam BW   = RW - PW;          // base (paragraph) bits
localparam ZW   = RW - 1 - PW;      // fifozsz bits
localparam PSH  = PW - 2;           // DW per paragraph = 1 << PSH
localparam UW   = 14;               // updfifo / cnffifo width

wire A_ON = CHECK[0];
wire B_ON = CHECK[1];
wire C_ON = CHECK[2];
wire D_ON = CHECK[3] && LIVE;
wire E_ON = CHECK[7];

reg init = 1'b1;
always @(posedge clk) init <= 1'b0;

// ---------------------------------------------------------------- config
(* anyconst *) reg [N*BW-1:0] c_base;
(* anyconst *) reg [N*ZW-1:0] c_fz;
(* anyconst *) reg [N*9-1:0]  c_msz;

wire [N*AW-1:0]   r_base;   // ring base, DW
wire [N*AW-1:0]   r_size;   // ring size, DW (fits AW bits: <= 2^(RW-3))
wire [N*9-1:0]    r_msz;

genvar g;
generate for (g = 0; g < N; g = g + 1) begin: cfg
    wire [BW-1:0] base = c_base[g*BW +: BW];
    wire [ZW-1:0] fz   = c_fz[g*ZW +: ZW];
    wire [8:0]    msz  = c_msz[g*9 +: 9];
    wire [AW-1:0] bdw  = base << PSH;
    wire [AW-1:0] rsz  = (fz + 1) << PSH;
    assign r_base[g*AW +: AW] = bdw;
    assign r_size[g*AW +: AW] = rsz;
    assign r_msz[g*9 +: 9]    = msz;
    always @* begin
        assume(msz + 1 <= MAXDW);
        assume(msz + 3 <= rsz);
        assume({1'b0, bdw} + rsz <= (1 << AW));
    end
end endgenerate

// ---------------------------------------------------------------- DUT
wire [AW-1:0]   mmfifo_addr;
wire [31:0]     mmfifo_data;
wire            mmfifo_valid;
wire            mmfifo_ready = mm_ready;

reg             updfifo_valid;
reg  [UW-1:0]   updfifo_data;
wire            updfifo_ready;

wire            cnffifo_valid;
wire [UW-1:0]   cnffifo_data;
wire            cnffifo_ready = cnf_ready;

wire [4:0]      ep_addr, ep_addr2;
wire [N-1:0]    s_ready;

function automatic is_map(input [4:0] ep);
    is_map = ep[4] && ep[3:0] != 0 && ep[3:0] <= N;
endfunction

wire [3:0] ka  = ep_addr[3:0]  - 1'b1;
wire [3:0] ka2 = ep_addr2[3:0] - 1'b1;

wire [RW-1:PW] cfg_ep_ramoffset = is_map(ep_addr)  ? c_base[ka*BW +: BW] : x_off;
wire [RW-2:PW] cfg_ep_fifozsz   = is_map(ep_addr)  ? c_fz[ka*ZW +: ZW]   : x_fz;
wire [10:2]    cfg_ep_size      = is_map(ep_addr)  ? c_msz[ka*9 +: 9]    : x_sz;
wire [10:2]    cfg_ep_size2     = is_map(ep_addr2) ? c_msz[ka2*9 +: 9]   : x_sz2;

usb_fe_axis_rx #(
    .RAM_WIDTH(RW),
    .RAM_PARAGRAPH_WIDTH(PW),
    .AUX_BUS_RX(N),
    .PUSH_ZERO_DP(PZ),
    .RR_PRIO(RR)
) dut (
    .clk(clk),
    .reset(init),

    .mmfifo_addr(mmfifo_addr),
    .mmfifo_data(mmfifo_data),
    .mmfifo_valid(mmfifo_valid),
    .mmfifo_ready(mmfifo_ready),

    .updfifo_valid(updfifo_valid),
    .updfifo_data(updfifo_data),
    .updfifo_ready(updfifo_ready),

    .cnffifo_valid(cnffifo_valid),
    .cnffifo_data(cnffifo_data),
    .cnffifo_ready(cnffifo_ready),

    .ep_addr(ep_addr),
    .cfg_ep_ramoffset(cfg_ep_ramoffset),
    .cfg_ep_fifozsz(cfg_ep_fifozsz),
    .cfg_ep_size(cfg_ep_size),

    .ep_addr2(ep_addr2),
    .cfg_ep_size2(cfg_ep_size2),

    .sn_axis_endpoint_rx_valid(s_valid),
    .sn_axis_endpoint_rx_ready(s_ready),
    .sn_axis_endpoint_rx_last(s_last),
    .sn_axis_endpoint_rx_data(s_data),
    .sn_axis_endpoint_rx_keep(s_keep),
    .sn_axis_endpoint_rx_stall(STALLS ? s_stall : {N{1'b0}})
);

// ---------------------------------------------------------------- model state
reg  [N-1:0]    cfgd;
reg  [N*AW-1:0] wptr;      // next header slot (ring offset)
reg  [N*AW-1:0] outst;     // DW written (committed) and not ACKed
reg  [N*AW-1:0] tavail;    // DW usb2_tran_if knows and not ACKed
reg  [N-1:0]    rep_stall;

reg             p_act;     // packet started (>= 1 beat), header not written yet
reg             p_closed;  // all beats in, header pending
reg  [3:0]      p_k;
reg  [8:0]      p_dw;      // data DW written
reg  [10:0]     p_bytes;

reg             c_pend;    // cnffifo length message expected
reg  [8:0]      c_len;
reg  [3:0]      c_k;
reg             c_stale;   // EP reset after the packet: usb2_tran_if drops it

// ---------------------------------------------------------------- stream handshake
wire [N-1:0] s_fire = s_valid & s_ready;
wire         any_fire = |s_fire;
reg  [3:0]   fk;
integer i;
always @* begin
    fk = 0;
    for (i = 0; i < N; i = i + 1)
        if (s_fire[i]) fk = i;
end

wire [3:0]  f_keep = s_keep[fk*4 +: 4];
wire        f_last = s_last[fk];
wire [31:0] f_data = s_data[fk*32 +: 32];
wire [2:0]  f_nb   = (f_keep == 4'hf) ? 3'd4 : (f_keep == 4'h7) ? 3'd3 :
                     (f_keep == 4'h3) ? 3'd2 : (f_keep == 4'h1) ? 3'd1 : 3'd0;

wire [3:0]     ck      = any_fire ? fk : p_k;       // EP of the current packet
wire [AW-1:0]  k_base  = r_base[ck*AW +: AW];
wire [AW-1:0]  k_size  = r_size[ck*AW +: AW];
wire [8:0]     k_msz   = r_msz[ck*9 +: 9];
wire [AW-1:0]  k_wptr  = wptr[ck*AW +: AW];
wire [AW-1:0]  k_outst = outst[ck*AW +: AW];
wire [AW-1:0]  k_free  = k_size - k_outst;

wire [8:0]     cur_dw  = p_act ? p_dw : 9'd0;
wire [10:0]    cur_by  = p_act ? p_bytes : 11'd0;

function automatic [AW-1:0] ring_addr(input [AW-1:0] base, input [AW-1:0] size,
                                      input [AW-1:0] ptr,  input [AW:0]   off);
    reg [AW:0] s;
    begin
        s = ptr + off;
        if (s >= size) s = s - size;
        ring_addr = base + s[AW-1:0];
    end
endfunction

wire          mm_fire  = mmfifo_valid && mmfifo_ready;
wire          beat_wr  = any_fire && f_nb != 0;              // beat to be written
wire [AW-1:0] exp_daddr = ring_addr(k_base, k_size, k_wptr, cur_dw + 1'b1);
wire [AW-1:0] exp_haddr = ring_addr(k_base, k_size, k_wptr, 0);

wire [8:0]    n_dw     = cur_dw + (f_nb != 0);
wire [10:0]   n_bytes  = cur_by + f_nb;
wire          n_close  = f_last || (n_dw == k_msz + 1'b1);

wire [10:0]   hdr_len  = p_bytes - 1'b1;
wire          hdr_wr   = mm_fire && !any_fire;

// ---------------------------------------------------------------- updfifo env
wire [3:0] uk    = u_ep - 1'b1;
wire       u_map = u_ep != 0 && u_ep <= N;
wire [AW-1:0] u_tavail = tavail[uk*AW +: AW];
wire [8:0] u_len = u_n - 2'd2;

always @* begin
    updfifo_valid = u_valid;
    updfifo_data  = u_rst ? {2'b10, 7'h7f, 1'b1, u_ep} : {u_len, 1'b1, u_ep};
end
wire u_fire = updfifo_valid && updfifo_ready;

always @* begin
    if (init) assume(!u_valid);
    if (u_valid) begin
        assume(u_ep != 0);
        if (!RST_ANY) assume(u_map);
        if (!u_rst) begin
            assume(u_map);
            assume(u_n >= 1 && u_n <= u_tavail);
            assume(u_n <= r_msz[uk*9 +: 9] + 2);
        end
    end
end

// ---------------------------------------------------------------- stream env
reg [N-1:0]    s_valid_q, s_last_q, s_hold;
reg [N*32-1:0] s_data_q;
reg [N*4-1:0]  s_keep_q;
reg            u_hold;
reg            u_rst_q;
reg [3:0]      u_ep_q;
reg [8:0]      u_n_q;

always @(posedge clk) begin
    s_hold    <= s_valid & ~s_ready;
    s_valid_q <= s_valid;
    s_last_q  <= s_last;
    s_data_q  <= s_data;
    s_keep_q  <= s_keep;
    u_hold    <= u_valid && !updfifo_ready;
    u_rst_q   <= u_rst;
    u_ep_q    <= u_ep;
    u_n_q     <= u_n;
end

generate for (g = 0; g < N; g = g + 1) begin: senv
    wire [3:0] kp = s_keep[g*4 +: 4];
    always @* begin
        if (init) assume(!s_valid[g]);
        if (!init && s_hold[g]) begin
            assume(s_valid[g]);
            assume(s_last[g] == s_last_q[g]);
            assume(s_data[g*32 +: 32] == s_data_q[g*32 +: 32]);
            assume(s_keep[g*4 +: 4] == s_keep_q[g*4 +: 4]);
        end
        if (s_valid[g]) begin
            if (!s_last[g]) assume(kp == 4'hf);
            else assume(kp == 4'hf || kp == 4'h7 || kp == 4'h3 || kp == 4'h1 ||
                        (KEEP0 && PZ && kp == 4'h0));
        end
    end
end endgenerate

always @* begin
    if (!init && u_hold) begin
        assume(u_valid);
        assume(u_rst == u_rst_q);
        assume(u_ep == u_ep_q);
        assume(u_n == u_n_q);
    end
end

// fair environment for the liveness checks
reg [1:0] mm_lo, cnf_lo;
reg [N*2-1:0] gap;
always @(posedge clk) begin
    mm_lo  <= (mmfifo_valid && !mm_ready) ? mm_lo + 1'b1 : 2'd0;
    cnf_lo <= (cnffifo_valid && !cnf_ready) ? cnf_lo + 1'b1 : 2'd0;
end
generate for (g = 0; g < N; g = g + 1) begin: genv
    always @(posedge clk)
        gap[g*2 +: 2] <= (p_act && !p_closed && p_k == g && !s_valid[g]) ? gap[g*2 +: 2] + 1'b1 : 2'd0;
    always @* if (LIVE) assume(gap[g*2 +: 2] < 2 || s_valid[g] || !(p_act && !p_closed && p_k == g));
end endgenerate
always @* if (LIVE) begin
    assume(mm_lo  < 2 || mm_ready  || !mmfifo_valid);
    assume(cnf_lo < 2 || cnf_ready || !cnffifo_valid);
    if (EASY) begin
        assume(mm_ready && cnf_ready);
        for (je = 0; je < N; je = je + 1)
            if (p_act && !p_closed && p_k == je) assume(s_valid[je]);
    end
end
// each halt input changes at most once (a source toggling it all the time
// could keep the DUT busy with halt messages)
reg [N-1:0] st_q, st_chg;
always @(posedge clk) begin
    st_q   <= s_stall;
    st_chg <= init ? {N{1'b0}} : st_chg | (s_stall ^ st_q);
end
always @* if (LIVE && !init) assume((st_chg & (s_stall ^ st_q)) == 0);

// ---------------------------------------------------------------- model update
wire          cnf_fire  = cnffifo_valid && cnffifo_ready;
wire          cnf_stall = cnffifo_data[13:12] == 2'b10;
wire [4:0]    cnf_ep    = cnffifo_data[4:0];
wire [3:0]    cnf_k     = cnf_ep[3:0] - 1'b1;

integer j, jc, je;
always @(posedge clk) begin
    if (init) begin
        cfgd      <= 0;
        rep_stall <= 0;
        wptr      <= 0;
        outst     <= 0;
        tavail    <= 0;
        p_act     <= 1'b0;
        p_closed  <= 1'b0;
        c_pend    <= 1'b0;
        c_stale   <= 1'b0;
    end else begin
        // beats
        if (any_fire) begin
            p_act    <= 1'b1;
            p_k      <= fk;
            p_dw     <= n_dw;
            p_bytes  <= n_bytes;
            p_closed <= n_close;
        end
        // header written: commit
        if (hdr_wr) begin
            p_act    <= 1'b0;
            p_closed <= 1'b0;
            wptr[p_k*AW +: AW]  <= ring_addr(0, k_size, k_wptr, p_dw + 1'b1);
            outst[p_k*AW +: AW] <= k_outst + p_dw + 1'b1;
            c_pend   <= 1'b1;
            c_len    <= p_dw;
            c_k      <= p_k;
            c_stale  <= 1'b0;
        end
        // cnffifo
        if (cnf_fire) begin
            if (cnf_stall) begin
                rep_stall[cnf_k] <= cnffifo_data[11];
            end else begin
                c_pend <= 1'b0;
                if (!c_stale)
                    tavail[c_k*AW +: AW] <= tavail[c_k*AW +: AW] + c_len + 1'b1;
            end
        end
        // updfifo
        if (u_fire && u_map) begin
            if (u_rst) begin
                cfgd[uk]              <= 1'b1;
                wptr[uk*AW +: AW]     <= 0;
                outst[uk*AW +: AW]    <= 0;
                tavail[uk*AW +: AW]   <= 0;
                if (c_pend && c_k == uk && !(cnf_fire && !cnf_stall))
                    c_stale <= 1'b1;
            end else begin
                outst[uk*AW +: AW]    <= outst[uk*AW +: AW] - u_n;
                tavail[uk*AW +: AW]   <= tavail[uk*AW +: AW] - u_n
                                         + ((cnf_fire && !cnf_stall && !c_stale && c_k == uk) ? c_len + 1'b1 : 0);
            end
        end
    end
end

// ---------------------------------------------------------------- A: protocol
reg         mm_hold, cnf_hold;
reg [AW-1:0] mm_addr_q;
reg [31:0]  mm_data_q;
reg [UW-1:0] cnf_data_q;
reg          mm_hdr_q;
always @(posedge clk) begin
    mm_hold    <= !init && mmfifo_valid && !mmfifo_ready;
    mm_addr_q  <= mmfifo_addr;
    mm_data_q  <= mmfifo_data;
    mm_hdr_q   <= !any_fire;
    cnf_hold   <= !init && cnffifo_valid && !cnffifo_ready;
    cnf_data_q <= cnffifo_data;
end

always @* if (!init && A_ON) begin
    // A1
    assert((s_ready & (s_ready - 1'b1)) == 0);
    for (j = 0; j < N; j = j + 1)
        if (s_ready[j] && s_valid[j]) assert(cfgd[j]);
    if (beat_wr) assert(mm_fire);
    if (any_fire && f_nb == 0) assert(!mm_fire);
    if (mm_fire && !any_fire) assert(p_closed);
    // A2
    if (mm_hold) begin
        assert(mmfifo_valid);
        assert(mmfifo_addr == mm_addr_q);
        assert(mmfifo_data[31:16] == mm_data_q[31:16]);
    end
    // A3
    if (cnf_hold) begin
        assert(cnffifo_valid);
        assert(cnffifo_data == cnf_data_q);
    end
end

// ---------------------------------------------------------------- B: data path
always @* if (!init && B_ON) begin
    // B1
    if (any_fire) begin
        assert(!(p_act && p_closed));
        if (p_act) assert(fk == p_k);
    end
    // B2 + B4
    if (beat_wr) begin
        assert(mmfifo_data == f_data);
        assert(mmfifo_addr == exp_daddr);
        assert(cur_dw + 2 <= k_free);
    end
    // B3 + B4
    if (hdr_wr && p_closed) begin
        assert(mmfifo_addr == exp_haddr);
        assert(mmfifo_data[31:24] == hdr_len[7:0]);
        assert(mmfifo_data[23:16] == {5'b0, hdr_len[10:8]});
        assert(p_dw + 1 <= k_free);
        assert(PZ || p_bytes != 0);
    end
end

// ---------------------------------------------------------------- C: messages
always @* if (!init && C_ON) begin
    if (cnffifo_valid && !cnf_stall) begin
        assert(c_pend);
        assert(cnffifo_data == {c_len, 1'b1, c_k + 1'b1});
    end
    if (hdr_wr) assert(!c_pend);
    if (cnffifo_valid && cnf_stall) begin
        assert(STALLS);
        assert(cnf_ep[4] && cnf_ep[3:0] != 0 && cnf_ep[3:0] <= N);
        assert(cnffifo_data[11] != rep_stall[cnf_k]);
    end
    // C3
    if (u_fire && u_rst && u_map)
        assert(!(p_act && p_k == uk));
end

// halt change reported only after an input change (C2): the DUT state copy
// of the halt input equals rep_stall except while the message is pending
// (checked through D2 / covers; the alternation above is the safety part)

// ---------------------------------------------------------------- D: liveness
wire [N-1:0] elig;
generate for (g = 0; g < N; g = g + 1) begin: live
    wire [AW-1:0] fr   = r_size[g*AW +: AW] - outst[g*AW +: AW];
    assign elig[g] = cfgd[g] && (fr >= r_msz[g*9 +: 9] + 3);
    reg  [7:0]    w = 0, ws = 0;
    always @(posedge clk) begin
        w  <= (!init && s_valid[g] && elig[g] && !s_fire[g]) ? w + 1'b1 : 8'd0;
        ws <= (!init && STALLS && s_stall[g] != rep_stall[g] &&
               !(cnffifo_valid && cnf_stall && cnf_k == g)) ? ws + 1'b1 : 8'd0;
    end
    always @* if (!init && D_ON) begin
        assert(w  < TL);
        assert(ws < TL);
    end
end endgenerate
reg [7:0] wu = 0;
always @(posedge clk) wu <= (!init && updfifo_valid && !updfifo_ready) ? wu + 1'b1 : 8'd0;
always @* if (!init && D_ON) assert(wu < TL);

// ---------------------------------------------------------------- H: helper invariants
// White-box: DUT state (probes.ys) against the model. They make the safety
// properties k-inductive (prove tasks); not part of the spec.
(* keep *) wire [RW-4:0]  pr_off0, pr_off1, pr_off2;          // ep_off_stat[0x11 + k]
(* keep *) wire [AW-1:0]  pr_len0, pr_len1, pr_len2;          // ep_fifo_stat[0x11 + k]
(* keep *) wire [1:0]     pr_srx_state;
(* keep *) wire [8:0]     pr_transferred;
(* keep *) wire [1:0]     pr_transferred_low;
(* keep *) wire [N-1:0]   pr_rx_fifo_avil;
(* keep *) wire           pr_ep_stat_idata_upd;
(* keep *) wire [4:0]     pr_ep_stat_idata_ep;
(* keep *) wire [AW-1:0]  pr_ep_stat_idata_reg;
(* keep *) wire [8:0]     pr_cached_cfg_ep_size2;
(* keep *) wire [3:0]     pr_idx_selected_latch;
(* keep *) wire [4:0]     pr_rx_active_ep;
(* keep *) wire [AW-1:0]  pr_ep_rampos_pktlen;
(* keep *) wire [N-1:0]   pr_ep_stall_state;

wire H_ON = CHECK[4];
wire [3*(RW-3)-1:0] pr_off_all = {pr_off2, pr_off1, pr_off0};
wire [3*AW-1:0]     pr_len_all = {pr_len2, pr_len1, pr_len0};

wire [3:0]     dk      = pr_idx_selected_latch;
wire [1:0]     dst     = pr_srx_state;
wire [AW-1:0]  d_base  = r_base[dk*AW +: AW];
wire [AW-1:0]  d_size  = r_size[dk*AW +: AW];
wire [8:0]     d_msz   = r_msz[dk*9 +: 9];
wire [AW-1:0]  d_wptr  = wptr[dk*AW +: AW];
wire [AW-1:0]  d_free  = d_size - outst[dk*AW +: AW];
wire [8:0]     ck_msz  = r_msz[c_k*9 +: 9];
wire [10:0]    p_bm1   = p_bytes - 1'b1;

always @* if (!init && H_ON) begin
    if (dst != 0) begin
        assert(dk < N);
        assert(pr_rx_active_ep == {1'b1, dk + 1'b1});
        assert(cfgd[dk]);
        assert(d_free >= d_msz + 3);
    end
    if (dst == 0 || dst == 1) assert(!p_act);
    if (dst == 2) begin
        assert(!p_closed);
        if (p_act) begin
            assert(p_k == dk);
            assert(p_dw >= 1 && p_dw <= d_msz);
            assert(p_bytes == {p_dw, 2'b00});
        end
        assert(pr_transferred == cur_dw - 1'b1);
        assert(pr_ep_rampos_pktlen == d_base + d_wptr);
    end
    if (dst == 3) begin
        assert(p_act && p_closed && p_k == dk);
        assert(p_dw <= d_msz + 1);
        assert(pr_transferred == p_dw - 1'b1);
        assert({pr_transferred, pr_transferred_low} == p_bm1);
        assert(pr_ep_rampos_pktlen == d_base + d_wptr);
        assert(PZ || p_bytes != 0);
    end
    if (p_act && !p_closed) assert(dst == 2);
    if (p_closed) assert(dst == 3);
    if (cnffifo_valid) assert(dst == 0);
    if (c_pend) begin
        assert(cnffifo_valid);
        assert(c_k < N);
        assert(pr_transferred == c_len - 1'b1);
        assert(pr_rx_active_ep == {1'b1, c_k + 1'b1});
        assert(c_len <= ck_msz + 1);
    end
    if (cnffifo_valid && !c_pend) begin
        assert(pr_transferred[8:7] == 2'b10 && pr_transferred[5:0] == 6'b111110);
        assert(pr_rx_active_ep[4] && pr_rx_active_ep[3:0] != 0 && pr_rx_active_ep[3:0] <= N);
    end
    if (pr_ep_stat_idata_upd) assert(pr_ep_stat_idata_ep[4]);
end

generate for (g = 0; g < N; g = g + 1) begin: hk
    wire [AW-1:0]   size  = r_size[g*AW +: AW];
    wire [8:0]      msz   = r_msz[g*9 +: 9];
    wire [AW-1:0]   wp    = wptr[g*AW +: AW];
    wire [AW-1:0]   os    = outst[g*AW +: AW];
    wire [AW-1:0]   ta    = tavail[g*AW +: AW];
    wire [AW-1:0]   fr    = size - os;
    wire [RW-4:0]   off   = pr_off_all[g*(RW-3) +: RW-3];
    wire [AW-1:0]   len   = pr_len_all[g*AW +: AW];
    wire            mine  = (dst == 2 || dst == 3) && dk == g;
    wire [AW:0]     adv   = 1 + ((dst == 3) ? p_dw : cur_dw);
    wire [AW:0]     sum   = wp + adv;
    wire [AW-1:0]   eoff  = !mine ? wp : (sum >= size) ? sum - size : sum;
    wire            pend  = c_pend && c_k == g && !c_stale;
    wire            upd_k = pr_ep_stat_idata_upd && pr_ep_stat_idata_ep[3:0] == g + 1;
    wire            smsg  = cnffifo_valid && !c_pend && pr_rx_active_ep[3:0] == g + 1;
    always @* if (!init && H_ON) begin
        assert(wp < size);
        assert(os <= size);
        assert(os == ta + (pend ? c_len + 1'b1 : 0));
        if (!cfgd[g]) begin
            assert(os == 0 && wp == 0);
            assert(!pr_rx_fifo_avil[g]);
            assert(!upd_k);
        end else begin
            assert(len == fr - 1'b1);
            assert(off == eoff[RW-4:0]);
            if (upd_k) begin
                assert(pr_ep_stat_idata_reg == fr - 1'b1);
                assert(pr_cached_cfg_ep_size2 == msz);
            end else begin
                assert(pr_rx_fifo_avil[g] == elig[g]);
            end
        end
        if (smsg) begin
            assert(pr_transferred[6] == pr_ep_stall_state[g]);
            assert(rep_stall[g] != pr_ep_stall_state[g]);
        end else begin
            assert(rep_stall[g] == pr_ep_stall_state[g]);
        end
    end
end endgenerate

// ---------------------------------------------------------------- E: covers
reg seen_zlp, seen_split, seen_wrap, seen_part, seen_full_other, seen_rel;
reg [N-1:0] blocked;
always @(posedge clk) begin
    if (init) begin
        seen_zlp <= 0; seen_split <= 0; seen_wrap <= 0; seen_part <= 0;
        seen_full_other <= 0; seen_rel <= 0; blocked <= 0;
    end else begin
        if (hdr_wr && p_bytes == 0) seen_zlp <= 1'b1;
        if (hdr_wr && k_msz != 0 && p_dw == k_msz + 1'b1 && p_bytes[1:0] == 0) seen_split <= 1'b1;
        if (beat_wr && exp_daddr < k_base + k_wptr) seen_wrap <= 1'b1;
        if (hdr_wr && p_bytes[1:0] != 0) seen_part <= 1'b1;
        for (jc = 0; jc < N; jc = jc + 1) begin
            if (cfgd[jc] && s_valid[jc] && !elig[jc]) blocked[jc] <= 1'b1;
            if (blocked[jc] && elig[jc] && s_fire[jc]) seen_rel <= 1'b1;
        end
        if (beat_wr && N > 1 && cfgd[0] && s_valid[0] && !elig[0] && fk != 0)
            seen_full_other <= 1'b1;
    end
end

always @* if (!init && E_ON) begin
    cover(seen_zlp);
    cover(seen_split);
    cover(seen_wrap);
    cover(seen_part);
    cover(seen_full_other);
    cover(seen_rel);
    cover(cnf_fire && cnf_stall);
    cover(cnf_fire && !cnf_stall && cnffifo_data[13:5] == 0);   // ZLP queued
end

endmodule
