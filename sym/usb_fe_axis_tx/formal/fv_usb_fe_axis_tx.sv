// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for usb_fe_axis_tx (SymbiYosys).
//
// usb_fe_axis_tx reads OUT packets from the rings of usb2_tran_if (mmfifo
// read port of the shared BRAM, alrdwr_to_bram) and sends them out as AXI-S
// streams (one per OUT endpoint, index k <- EP k+1 with the default
// AUX_BUS_IDX_TO_EP / AUX_BUS_EP_TO_IDX maps). It talks to usb2_tran_if over
// updfifo / cnffifo (see the usb2_tran_if header):
//   ring packet  = header DW + payload DW, wrapping in the ring of the EP;
//                  header bytes 2,3 = {setup, 4'b0, len[10:8]}, len[7:0],
//                  len = payload bytes - 1 (0x7ff: zero length packet)
//   updfifo      {len[10:2] of the header, ep}: new packet in the ring
//                  (ZLP: 9'h1ff), {2'b10, 7'h7f, ep}: endpoint reset (empty
//                  ring, pointer 0)
//   cnffifo      {DW freed - 1 (header included), ep}: packet consumed
//
// Environment
//   * reset in cycle 0 only (RAMs not reset: arbitrary content).
//   * Endpoint configuration (cfg_ep_* for ep_addr): EP k+1 (k < N) constant,
//     symbolic: ring base / size, max packet <= MAXDW DW, ring >= max packet
//     + 1 DW (header), rings inside the RAM and disjoint. Other endpoints:
//     arbitrary each cycle.
//   * usb2_tran_if (updfifo): AXI-S; reset messages for any OUT EP 0..15 at
//     any time (RST_ANY = 0: EP 1..N only); packet messages for configured
//     EP k+1 only with room in the ring (by the tran_if free count, cnffifo
//     credits) and at most Q packets queued per EP; payload 1..max packet DW,
//     any byte count in the last DW, or a ZLP (ZLP = 1). U_ANY = 1: packet
//     messages for unmapped OUT EPs too (no stream: never read).
//   * BRAM read port: in-order, up to MQ requests in flight, arready / rvalid
//     free (rvalid held until rready, data stable). Read data: the header of
//     a queued packet at its slot (bytes 0,1 arbitrary), anything else
//     arbitrary.
//   * AXI-S consumers: ready / busy free.
//   * cnffifo_ready free.
//
// Reference model, per EP k: configured (reset message seen), tran_if count
// of DW in the ring (tout, freed by cnffifo), queue of packet lengths, read
// pointer (next header slot). Packet tracker: header request, payload
// requests / beats of the packet in progress.
//
// Property groups (CHECK bit mask)
//   A (0x01) interface protocol
//     A1 mmfifo read request: valid held, address / tag stable
//     A2 AXI-S out: at most one valid, valid / data / last / keep held
//        until ready
//     A3 cnffifo AXI: valid held, data stable
//     A4 a packet is started (header request) only for a stream not busy in
//        the cycle before
//   B (0x02) data path
//     B1 header request: mapped, configured EP with a queued packet, address =
//        ring base + read pointer; one packet at a time
//     B2 payload requests: address = ring base + (rptr + 1 + i) mod ring size,
//        i < payload DW (never past the packet), tag on the last one
//     B3 every payload response is one AXI-S beat of that EP (data, last on
//        the last DW, keep from len[1:0], 4'hf otherwise), the header is not;
//        ZLP: one beat last, keep 0 (PUSH_ZERO_DP = 1) or nothing
//   C (0x04) usb2_tran_if messages
//     C1 one cnffifo {DW - 1, ep} per packet, after its last beat
//     C2 an endpoint reset is not taken in the middle of a packet
//   D (0x08) liveness (LIVE = 1, bounded, fair environment: ready / rvalid
//      low <= 2 cycles in a row, one reset message per mapped EP)
//     D1 a queued packet of a not busy stream is delivered within TL cycles
//        (RR_PRIO = 1 only: fixed priority starves the lower indexes)
//     D2 a pending updfifo message is taken within TL cycles
//   H (0x10) helper invariants (white-box, probes.ys), for k-induction
//   E (0x80) covers
`default_nettype none

module fv_usb_fe_axis_tx #(
    parameter N       = 2,      // AUX_BUS_TX
    parameter RW      = 8,      // RAM_WIDTH
    parameter PW      = 4,      // RAM_PARAGRAPH_WIDTH
    parameter PZ      = 1,      // PUSH_ZERO_DP
    parameter RR      = 0,      // RR_PRIO
    parameter MAXDW   = 4,      // max packet size limit of the symbolic config
    parameter Q       = 2,      // packets queued per EP (env limit)
    parameter MQ      = 2,      // BRAM reads in flight
    parameter ZLP     = 1,
    parameter RST_ANY = 1,
    parameter U_ANY   = 1,
    parameter LIVE    = 0,
    parameter EASY    = 0,      // LIVE: memory / consumers / cnffifo always ready, no busy
    parameter TL      = 40,
    parameter [15:0] CHECK = 16'h00ff
) (
    input  wire            clk,

    // BRAM read port
    input  wire            ar_ready,
    input  wire            r_valid,
    input  wire [31:0]     r_data,

    // AXI-S consumers
    input  wire [N-1:0]    m_ready,
    input  wire [N-1:0]    m_busy,

    input  wire            cnf_ready,

    // usb2_tran_if updfifo
    input  wire            u_valid,
    input  wire            u_rst,
    input  wire            u_zlp,
    input  wire [3:0]      u_ep,
    input  wire [8:0]      u_n,      // payload DW - 1
    input  wire [1:0]      u_lo,     // bytes in the last DW - 1

    input  wire [RW-1:PW]  x_off,
    input  wire [RW-2:PW]  x_fz,
    input  wire [8:0]      x_sz
);

localparam AW   = RW - 2;           // DW address bits
localparam BW   = RW - PW;          // base (paragraph) bits
localparam ZW   = RW - 1 - PW;      // fifozsz bits
localparam PSH  = PW - 2;           // DW per paragraph = 1 << PSH
localparam UW   = 14;               // updfifo / cnffifo width
localparam QB   = $clog2(Q + 1);
localparam MB   = $clog2(MQ + 1);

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
wire [N*9-1:0]    r_msz;    // max payload DW - 1

genvar g, h;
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
        assume(msz + 2 <= rsz);
        assume({1'b0, bdw} + rsz <= (1 << AW));
    end
    for (h = 0; h < g; h = h + 1) begin: dj
        always @* assume({1'b0, bdw} + rsz <= r_base[h*AW +: AW] ||
                         {1'b0, r_base[h*AW +: AW]} + r_size[h*AW +: AW] <= bdw);
    end
end endgenerate

// ---------------------------------------------------------------- DUT
wire [AW-1:0]   mmfifo_addr;
wire            mmfifo_valid;
wire            mmfifo_tag;
wire            mmfifo_ready;

wire            mmfifo_rb_ready;
wire            mmfifo_rb_valid;
wire [31:0]     mmfifo_rb_data;
wire            mmfifo_rb_tag;

reg             updfifo_valid;
reg  [UW-1:0]   updfifo_data;
wire            updfifo_ready;

wire            cnffifo_valid;
wire [UW-1:0]   cnffifo_data;
wire            cnffifo_ready = cnf_ready;

wire [4:0]      ep_addr;
wire [N-1:0]    m_valid;
wire            m_last;
wire [31:0]     m_data;
wire [3:0]      m_keep;

function automatic is_map(input [4:0] ep);
    is_map = !ep[4] && ep[3:0] != 0 && ep[3:0] <= N;
endfunction

wire [3:0] ka  = ep_addr[3:0] - 1'b1;

wire [RW-1:PW] cfg_ep_ramoffset = is_map(ep_addr) ? c_base[ka*BW +: BW] : x_off;
wire [RW-2:PW] cfg_ep_fifozsz   = is_map(ep_addr) ? c_fz[ka*ZW +: ZW]   : x_fz;
wire [10:2]    cfg_ep_size      = is_map(ep_addr) ? c_msz[ka*9 +: 9]    : x_sz;

usb_fe_axis_tx #(
    .RAM_WIDTH(RW),
    .RAM_PARAGRAPH_WIDTH(PW),
    .AUX_BUS_TX(N),
`ifndef ORIG_RTL
    .RR_PRIO(RR),
`endif
    .PUSH_ZERO_DP(PZ)
) dut (
    .clk(clk),
    .reset(init),

    .mmfifo_addr(mmfifo_addr),
    .mmfifo_valid(mmfifo_valid),
    .mmfifo_tag(mmfifo_tag),
    .mmfifo_ready(mmfifo_ready),

    .mmfifo_rb_ready(mmfifo_rb_ready),
    .mmfifo_rb_valid(mmfifo_rb_valid),
    .mmfifo_rb_data(mmfifo_rb_data),
    .mmfifo_rb_tag(mmfifo_rb_tag),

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

    .mn_axis_endpoint_tx_busy(m_busy),
    .mn_axis_endpoint_tx_valid(m_valid),
    .mn_axis_endpoint_tx_ready(m_ready),
    .m_axis_endpoint_tx_last(m_last),
    .m_axis_endpoint_tx_data(m_data),
    .m_axis_endpoint_tx_keep(m_keep)
);

function automatic [AW-1:0] ring_off(input [AW-1:0] size, input [AW-1:0] ptr, input [AW:0] off);
    reg [AW+1:0] s;
    begin
        s = ptr + off;
        if (s >= size) s = s - size;
        ring_off = s[AW-1:0];
    end
endfunction

// ---------------------------------------------------------------- model state
reg  [N-1:0]      cfgd;
reg  [N*(AW+1)-1:0] tout;  // DW in the ring by the tran_if count
reg  [N*QB-1:0]   qcnt;
reg  [N*Q*11-1:0] qlen;    // header len of the queued packets, [0] = head
reg  [N*AW-1:0]   rptr;    // next header slot (ring offset)

// packet in progress
reg             f_act;     // header requested
reg  [3:0]      f_k;
reg  [10:0]     f_len;
reg             f_hdr;     // header response consumed
reg  [8:0]      f_nreq;    // payload requests issued
reg  [8:0]      f_nbeat;   // payload beats delivered

wire            f_zlp  = f_len[10];
wire [8:0]      f_P    = f_zlp ? 9'd0 : f_len[10:2] + 1'b1;

// cnffifo expected
reg             c_pend;
reg  [8:0]      c_len;
reg  [3:0]      c_k;
reg             c_stale;   // EP reset after the packet: usb2_tran_if drops it

// BRAM read queue: {hdr, k, len / idx, tag, addr}
reg  [MB-1:0]   mq_cnt;
reg  [MQ-1:0]   mq_hdr;
reg  [MQ*4-1:0] mq_k;
reg  [MQ*11-1:0] mq_len;   // header: packet len, payload: index
reg  [MQ-1:0]   mq_tag;
reg  [MQ*AW-1:0] mq_addr;

// ---------------------------------------------------------------- BRAM read port env
wire        ar_fire = mmfifo_valid && mmfifo_ready;
assign      mmfifo_ready = ar_ready && (mq_cnt < MQ);

wire        h_hdr  = mq_hdr[0];
wire [3:0]  h_k    = mq_k[3:0];
wire [10:0] h_len  = mq_len[10:0];
wire        h_zlp  = h_hdr && h_len[10];

assign mmfifo_rb_valid = r_valid && mq_cnt != 0;
assign mmfifo_rb_tag   = mq_tag[0];
assign mmfifo_rb_data  = h_hdr ? {h_len[7:0], 5'b0, h_len[10:8], r_data[15:0]} : r_data;
wire        rb_fire = mmfifo_rb_valid && mmfifo_rb_ready;

reg         rb_hold;
reg  [31:0] r_data_q;
always @(posedge clk) begin
    rb_hold  <= !init && mmfifo_rb_valid && !mmfifo_rb_ready;
    r_data_q <= r_data;
end
always @* if (!init && rb_hold) begin
    assume(r_valid);
    assume(r_data == r_data_q);
end

// ---------------------------------------------------------------- updfifo env
wire [3:0]  uk     = u_ep - 1'b1;
wire        u_map  = u_ep != 0 && u_ep <= N;
wire [8:0]  u_len9 = u_zlp ? 9'h1ff : u_n;
wire [8:0]  u_P    = u_zlp ? 9'd0 : u_n + 1'b1;
wire [10:0] u_hlen = u_zlp ? 11'h7ff : {u_n, u_lo};

always @* begin
    updfifo_valid = u_valid;
    updfifo_data  = u_rst ? {2'b10, 7'h7f, 1'b0, u_ep} : {u_len9, 1'b0, u_ep};
end
wire u_fire = updfifo_valid && updfifo_ready;

wire [AW:0]   u_tout = tout[uk*(AW+1) +: AW+1];
wire [QB-1:0] u_qcnt = qcnt[uk*QB +: QB];

always @* begin
    if (init) assume(!u_valid);
    if (u_valid) begin
        if (!RST_ANY && u_rst) assume(u_map);
        // LIVE: each mapped EP is configured once (a reset message is taken in
        // IDLE instead of a packet start: back to back resets would starve it)
        if (LIVE && u_rst) assume(u_map && !cfgd[uk]);
        if (!u_rst) begin
            if (!U_ANY) assume(u_map);
            if (!ZLP) assume(!u_zlp);
            if (u_map) begin
                assume(cfgd[uk]);
                assume(u_qcnt < Q);
                assume(u_zlp || u_n <= r_msz[uk*9 +: 9]);
                assume(u_tout + u_P + 1 <= r_size[uk*AW +: AW]);
            end else begin
                assume(u_zlp || u_n < MAXDW);
            end
        end
    end
end

reg            u_hold, u_rst_q, u_zlp_q;
reg  [3:0]     u_ep_q;
reg  [8:0]     u_n_q;
reg  [1:0]     u_lo_q;
always @(posedge clk) begin
    u_hold  <= u_valid && !updfifo_ready;
    u_rst_q <= u_rst;
    u_zlp_q <= u_zlp;
    u_ep_q  <= u_ep;
    u_n_q   <= u_n;
    u_lo_q  <= u_lo;
end
always @* if (!init && u_hold) begin
    assume(u_valid);
    assume(u_rst == u_rst_q);
    assume(u_ep == u_ep_q);
    if (!u_rst) begin
        assume(u_zlp == u_zlp_q);
        assume(u_n == u_n_q);
        assume(u_lo == u_lo_q);
    end
end

// ---------------------------------------------------------------- fair environment
reg [1:0] ar_lo, rv_lo, cnf_lo;
reg [N*2-1:0] mr_lo;
always @(posedge clk) begin
    ar_lo  <= (mmfifo_valid && !ar_ready) ? ar_lo + 1'b1 : 2'd0;
    rv_lo  <= (mq_cnt != 0 && !r_valid)   ? rv_lo + 1'b1 : 2'd0;
    cnf_lo <= (cnffifo_valid && !cnf_ready) ? cnf_lo + 1'b1 : 2'd0;
end
generate for (g = 0; g < N; g = g + 1) begin: fenv
    always @(posedge clk)
        mr_lo[g*2 +: 2] <= (m_valid[g] && !m_ready[g]) ? mr_lo[g*2 +: 2] + 1'b1 : 2'd0;
    always @* if (LIVE) assume(mr_lo[g*2 +: 2] < 2 || m_ready[g] || !m_valid[g]);
end endgenerate
always @* if (LIVE) begin
    assume(ar_lo  < 2 || ar_ready  || !mmfifo_valid);
    assume(rv_lo  < 2 || r_valid   || mq_cnt == 0);
    assume(cnf_lo < 2 || cnf_ready || !cnffifo_valid);
    if (EASY) begin
        assume(ar_ready && cnf_ready && m_busy == 0 && &m_ready);
        assume(r_valid || mq_cnt == 0);
    end
end

// ---------------------------------------------------------------- packet tracker
wire [3:0]     rk     = f_act ? f_k : ka;                // EP of the request
wire [AW-1:0]  rk_base = r_base[rk*AW +: AW];
wire [AW-1:0]  rk_size = r_size[rk*AW +: AW];
wire [AW-1:0]  rk_rptr = rptr[rk*AW +: AW];
wire [QB-1:0]  rk_qcnt = qcnt[rk*QB +: QB];
wire [10:0]    rk_head = qlen[rk*Q*11 +: 11];

wire [AW-1:0]  exp_haddr = rk_base + rk_rptr;
wire [AW-1:0]  exp_daddr = rk_base + ring_off(rk_size, rk_rptr, f_nreq + 1'b1);

// response side: the beat expected on the AXI-S output
wire           h_data = !h_hdr;
wire           h_out  = mmfifo_rb_valid && (h_data || (PZ && h_zlp));
wire [8:0]     h_idx  = h_len[8:0];
wire           h_lastdw = h_hdr || (h_idx + 1'b1 == f_P);
wire [3:0]     exp_keep = (h_hdr)              ? 4'h0 :
                          (!h_lastdw)          ? 4'hf :
                          (f_len[1:0] == 2'd3) ? 4'hf :
                          (f_len[1:0] == 2'd2) ? 4'h7 :
                          (f_len[1:0] == 2'd1) ? 4'h3 : 4'h1;

wire           f_done = rb_fire && (h_hdr ? h_zlp : h_lastdw);   // packet completed
wire [AW-1:0]  done_rptr = ring_off(r_size[f_k*AW +: AW], rptr[f_k*AW +: AW], f_P + 1'b1);

wire           cnf_fire = cnffifo_valid && cnffifo_ready;

integer i;
always @(posedge clk) begin
    if (init) begin
        mq_cnt <= 0;
        f_act  <= 1'b0;
        c_pend <= 1'b0;
        c_stale <= 1'b0;
    end else begin
        // read queue
        case ({ar_fire, rb_fire})
        2'b10: mq_cnt <= mq_cnt + 1'b1;
        2'b01: mq_cnt <= mq_cnt - 1'b1;
        default: ;
        endcase
        if (rb_fire) begin
            mq_hdr  <= mq_hdr >> 1;
            mq_k    <= mq_k >> 4;
            mq_len  <= mq_len >> 11;
            mq_tag  <= mq_tag >> 1;
            mq_addr <= mq_addr >> AW;
        end
        if (ar_fire) begin
            for (i = 0; i < MQ; i = i + 1)
                if (i == mq_cnt - rb_fire) begin
                    mq_hdr[i]          <= !f_act;
                    mq_k[i*4 +: 4]     <= rk;
                    mq_len[i*11 +: 11] <= f_act ? {2'b0, f_nreq} : rk_head;
                    mq_tag[i]          <= mmfifo_tag;
                    mq_addr[i*AW +: AW] <= mmfifo_addr;
                end
        end
        // packet
        if (ar_fire) begin
            if (!f_act) begin
                f_act   <= 1'b1;
                f_k     <= rk;
                f_len   <= rk_head;
                f_hdr   <= 1'b0;
                f_nreq  <= 0;
                f_nbeat <= 0;
            end else begin
                f_nreq  <= f_nreq + 1'b1;
            end
        end
        if (rb_fire) begin
            if (h_hdr) f_hdr <= 1'b1;
            else       f_nbeat <= f_nbeat + 1'b1;
        end
        if (f_done) begin
            f_act   <= 1'b0;
            c_pend  <= 1'b1;
            c_len   <= f_P;
            c_k     <= f_k;
            c_stale <= 1'b0;
        end
        if (cnf_fire && !f_done) begin
            c_pend  <= 1'b0;
            c_stale <= 1'b0;
        end
        if (u_fire && u_rst && u_map && c_pend && c_k == uk && !cnf_fire)
            c_stale <= 1'b1;
    end
end

// per EP model
generate for (g = 0; g < N; g = g + 1) begin: mep
    wire          me_rst  = u_fire && u_rst && u_map && uk == g;
    wire          me_push = u_fire && !u_rst && u_map && uk == g;
    wire          me_pop  = f_done && f_k == g;
    wire          me_cnf  = cnf_fire && c_k == g && !c_stale;
    wire [QB-1:0] qc      = qcnt[g*QB +: QB];
    wire [QB-1:0] qc_pop  = qc - me_pop;
    wire [Q*11-1:0] ql    = qlen[g*Q*11 +: Q*11];
    wire [Q*11-1:0] ql_pop = me_pop ? ql >> 11 : ql;
    integer qi;
    always @(posedge clk) begin
        if (init) begin
            cfgd[g]               <= 1'b0;
            tout[g*(AW+1) +: AW+1] <= 0;
            qcnt[g*QB +: QB]      <= 0;
            rptr[g*AW +: AW]      <= 0;
        end else if (me_rst) begin
            cfgd[g]               <= 1'b1;
            tout[g*(AW+1) +: AW+1] <= 0;
            qcnt[g*QB +: QB]      <= 0;
            rptr[g*AW +: AW]      <= 0;
        end else begin
            tout[g*(AW+1) +: AW+1] <= tout[g*(AW+1) +: AW+1]
                                      + (me_push ? u_P + 1'b1 : 0)
                                      - (me_cnf  ? c_len + 1'b1 : 0);
            qcnt[g*QB +: QB] <= qc_pop + me_push;
            for (qi = 0; qi < Q; qi = qi + 1)
                qlen[(g*Q + qi)*11 +: 11] <= (me_push && qi == qc_pop) ? u_hlen : ql_pop[qi*11 +: 11];
            if (me_pop)
                rptr[g*AW +: AW] <= done_rptr;
        end
    end
end endgenerate

// ---------------------------------------------------------------- A: protocol
reg          mm_hold, cnf_hold;
reg [AW-1:0] mm_addr_q;
reg          mm_tag_q, mm_first;
reg [UW-1:0] cnf_data_q;
reg [N-1:0]  m_hold, m_busy_q;
reg [31:0]   m_data_q;
reg          m_last_q;
reg [3:0]    m_keep_q;
always @(posedge clk) begin
    mm_hold    <= !init && mmfifo_valid && !mmfifo_ready;
    mm_addr_q  <= mmfifo_addr;
    mm_tag_q   <= mmfifo_tag;
    cnf_hold   <= !init && cnffifo_valid && !cnffifo_ready;
    cnf_data_q <= cnffifo_data;
    m_hold     <= init ? {N{1'b0}} : m_valid & ~m_ready;
    m_data_q   <= m_data;
    m_last_q   <= m_last;
    m_keep_q   <= m_keep;
    m_busy_q   <= m_busy;
end

integer j;
always @* if (!init && A_ON) begin
    // A1
    if (mm_hold) begin
        assert(mmfifo_valid);
        assert(mmfifo_addr == mm_addr_q);
        if (f_act) assert(mmfifo_tag == mm_tag_q);
    end
    // A2
    assert((m_valid & (m_valid - 1'b1)) == 0);
    if (m_hold != 0) begin
        assert(m_valid == m_hold);
        assert(m_data == m_data_q);
        assert(m_last == m_last_q);
        assert(m_keep == m_keep_q);
    end
    // A3
    if (cnf_hold) begin
        assert(cnffifo_valid);
        assert(cnffifo_data == cnf_data_q);
    end
    // A4
    if (mmfifo_valid && !mm_hold && !f_act && is_map(ep_addr))
        assert(!m_busy_q[ka]);
end

// ---------------------------------------------------------------- B: data path
always @* if (!init && B_ON) begin
    // B1
    if (mmfifo_valid && !f_act) begin
        assert(is_map(ep_addr));
        assert(cfgd[ka]);
        assert(rk_qcnt != 0);
        assert(mmfifo_addr == exp_haddr);
    end
    // B2
    if (mmfifo_valid && f_act) begin
        assert(ep_addr == {1'b0, f_k + 1'b1});
        assert(f_nreq < f_P);
        assert(mmfifo_addr == exp_daddr);
        assert(mmfifo_tag == (f_nreq + 1'b1 == f_P));
    end
    // B3
    if (h_out) begin
        assert(m_valid == (1 << h_k));
        assert(mmfifo_rb_ready == m_ready[h_k]);
        assert(m_last == h_lastdw);
        assert(m_keep == exp_keep);
        if (h_data) assert(m_data == mmfifo_rb_data);
    end else begin
        assert(m_valid == 0);
    end
end

// ---------------------------------------------------------------- C: messages
always @* if (!init && C_ON) begin
    if (cnffifo_valid) begin
        assert(c_pend);
        assert(cnffifo_data == {c_len, 1'b0, c_k + 1'b1});
    end
    if (f_done) assert(!c_pend || cnf_fire);
    // C2
    if (u_fire && u_rst) assert(!f_act);
end

// ---------------------------------------------------------------- D: liveness
generate for (g = 0; g < N; g = g + 1) begin: live
    reg  [7:0] w = 0;
    always @(posedge clk)
        w <= (!init && cfgd[g] && qcnt[g*QB +: QB] != 0 && !m_busy[g] && !(f_done && f_k == g)) ? w + 1'b1 : 8'd0;
    always @* if (!init && D_ON) assert(w < TL);
end endgenerate
reg [7:0] wu = 0;
always @(posedge clk) wu <= (!init && updfifo_valid && !updfifo_ready) ? wu + 1'b1 : 8'd0;
always @* if (!init && D_ON) assert(wu < TL);

// ---------------------------------------------------------------- H: helper invariants
// White-box: DUT state (probes.ys) against the model. They make the safety
// properties k-inductive (kind tasks); not part of the spec.
(* keep *) wire [RW-4:0]  pr_off0, pr_off1, pr_off2;      // ep_off_stat[k + 1]
(* keep *) wire [AW-1:0]  pr_len0, pr_len1, pr_len2;      // ep_fifo_stat[k + 1]
(* keep *) wire [1:0]     pr_stx_state;
(* keep *) wire [10:0]    pr_stx_length;
(* keep *) wire [8:0]     pr_transferred;
(* keep *) wire           pr_transferred_upd;
(* keep *) wire [N-1:0]   pr_tx_fifo_avil;
(* keep *) wire [3:0]     pr_idx_selected_latch;
(* keep *) wire [4:0]     pr_tx_active_ep;
(* keep *) wire           pr_mmfifo_req_nstop;

wire H_ON = CHECK[4];
wire [3*(RW-3)-1:0] pr_off_all = {pr_off2, pr_off1, pr_off0};
wire [3*AW-1:0]     pr_len_all = {pr_len2, pr_len1, pr_len0};

localparam [1:0] S_IDLE = 0, S_LENGTH = 1, S_LEN_DATA = 2, S_DATA = 3;
wire [3:0] dk  = pr_idx_selected_latch;
wire [1:0] dst = pr_stx_state;

function automatic [8:0] len_p(input [10:0] len);
    len_p = len[10] ? 9'd0 : len[10:2] + 1'b1;
endfunction

integer hm;
always @* if (!init && H_ON) begin
    assert(mq_cnt <= MQ);
    if (dst != S_IDLE) begin
        assert(dk < N);
        assert(pr_tx_active_ep == {1'b0, dk + 1'b1});
        assert(cfgd[dk]);
        assert(qcnt[dk*QB +: QB] != 0);
        assert(!c_pend);
        assert(!pr_transferred_upd);
    end
    if (dst == S_IDLE || dst == S_LENGTH) begin
        assert(!f_act);
        assert(mq_cnt == 0);
    end else begin
        assert(f_act && f_k == dk);
        assert(f_len == qlen[dk*Q*11 +: 11]);
    end
    if (dst == S_LEN_DATA) begin
        assert(!f_hdr && f_nreq == 0 && f_nbeat == 0);
        assert(mq_cnt == 1 && mq_hdr[0] && mq_k[3:0] == f_k && mq_len[10:0] == f_len);
        assert(!pr_mmfifo_req_nstop);
        assert(pr_transferred == 0);
    end
    if (dst == S_DATA) begin
        assert(f_hdr && !f_zlp);
        assert(f_nreq <= f_P && f_nbeat < f_P);
        assert(mq_cnt == f_nreq - f_nbeat);
        assert(pr_mmfifo_req_nstop == (f_nreq < f_P));
        assert(pr_transferred == f_nreq);
        assert(pr_stx_length[1:0] == f_len[1:0]);
        assert(pr_stx_length[10:2] == f_len[10:2] - f_nreq);
        for (hm = 0; hm < MQ; hm = hm + 1)
            if (hm < mq_cnt) begin
                assert(!mq_hdr[hm]);
                assert(mq_k[hm*4 +: 4] == f_k);
                assert(mq_len[hm*11 +: 11] == f_nbeat + hm);
                assert(mq_tag[hm] == (f_nbeat + hm + 1 == f_P));
            end
    end
    assert(cnffifo_valid == c_pend);
    if (c_pend) begin
        assert(c_k < N);
        assert(pr_transferred == c_len);
        assert(pr_tx_active_ep == {1'b0, c_k + 1'b1});
        assert(c_len <= r_msz[c_k*9 +: 9] + 1);
    end
    if (c_stale) assert(c_pend && !pr_transferred_upd);
    if (pr_transferred_upd) begin
        assert(c_pend && dk == c_k);
        assert(dst == S_IDLE);
    end
end

generate for (g = 0; g < N; g = g + 1) begin: hk
    wire [AW-1:0]   size  = r_size[g*AW +: AW];
    wire [8:0]      msz   = r_msz[g*9 +: 9];
    wire [AW-1:0]   rp    = rptr[g*AW +: AW];
    wire [AW:0]     to    = tout[g*(AW+1) +: AW+1];
    wire [QB-1:0]   qc    = qcnt[g*QB +: QB];
    wire [RW-4:0]   off   = pr_off_all[g*(RW-3) +: RW-3];
    wire [AW-1:0]   len   = pr_len_all[g*AW +: AW];
    wire            mine  = f_act && f_k == g;
    wire            upd   = pr_transferred_upd && c_k == g;
    wire            pend  = c_pend && c_k == g && !c_stale;
    reg  [AW+1:0]   qdw;
    integer qi;
    always @* begin
        qdw = 0;
        for (qi = 0; qi < Q; qi = qi + 1)
            if (qi < qc) qdw = qdw + len_p(qlen[(g*Q + qi)*11 +: 11]) + 1'b1;
    end
    wire [AW-1:0]   eoff  = mine ? ring_off(size, rp, f_nreq + 1'b1) : rp;
    wire [AW-1:0]   elen  = qdw + (upd ? c_len + 1'b1 : 0) - 1'b1;
    always @* if (!init && H_ON) begin
        assert(rp < size);
        assert(qc <= Q);
        assert(to == qdw + (pend ? c_len + 1'b1 : 0));
        assert(to <= size);
        for (qi = 0; qi < Q; qi = qi + 1)
            if (qi < qc) assert(qlen[(g*Q + qi)*11 + 10] ? qlen[(g*Q + qi)*11 +: 11] == 11'h7ff
                                                       : qlen[(g*Q + qi)*11 + 2 +: 9] <= msz);
        if (!cfgd[g]) begin
            assert(to == 0 && qc == 0 && rp == 0);
            assert(!pr_tx_fifo_avil[g]);
        end else begin
            assert(len == elen);
            assert(off == eoff[RW-4:0]);
            assert(pr_tx_fifo_avil[g] == (upd || qc != 0));
        end
    end
end endgenerate

// ---------------------------------------------------------------- E: covers
reg seen_zlp, seen_wrap, seen_two, seen_both, seen_part, seen_bp;
always @(posedge clk) begin
    if (init) begin
        seen_zlp <= 0; seen_wrap <= 0; seen_two <= 0; seen_both <= 0; seen_part <= 0; seen_bp <= 0;
    end else begin
        if (f_done && f_zlp) seen_zlp <= 1'b1;
        if (ar_fire && f_act && exp_daddr < rk_base + rk_rptr) seen_wrap <= 1'b1;
        if (f_done && qcnt[f_k*QB +: QB] > 1) seen_two <= 1'b1;
        if (f_done && f_k == 0 && N > 1 && qcnt[QB +: QB] != 0) seen_both <= 1'b1;
        if (f_done && !f_zlp && f_len[1:0] != 3) seen_part <= 1'b1;
        if (h_out && !m_ready[h_k] && h_data) seen_bp <= 1'b1;
    end
end

always @* if (!init && E_ON) begin
    cover(seen_zlp);
    cover(seen_wrap);
    cover(seen_two);
    cover(seen_both);
    cover(seen_part);
    cover(seen_bp);
    cover(cnf_fire && cnffifo_data[13:5] == 0);   // ZLP consumed
end

endmodule
