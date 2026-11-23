// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for alrdwr_to_bram (SymbiYosys).
//
// Environment:
//   * rst asserted in the first cycle (state has no power-up value).
//   * w- and a-channel sources follow AXI-Stream: valid/payload held until
//     accepted, valid low while in reset. r-channel sink (rready) is free.
//   * BRAM model, single port, write lands on the clock edge after bram_en &&
//     bram_we (as in BRAM / LUT RAM):
//       BRAM_STAGES=0  asynchronous read: bram_data_rd = mem[bram_addr]
//       BRAM_STAGES=1  registered read:   if (bram_en) q1 <= mem[bram_addr]
//       BRAM_STAGES=2  + output register:  if (bram_le) q2 <= q1
//     The read register value of a write cycle is left unspecified (covers
//     READ_FIRST / WRITE_FIRST / NO_CHANGE BRAM modes).
//   * Memory is abstracted to one cell at an arbitrary constant address
//     f_addr; reads of any other address return arbitrary data. Since f_addr
//     is free, the proof holds for every address.
//
// Properties:
//   P1  r-channel is AXI-S compliant: rvalid/rdata/rid held until rready,
//       rvalid low right after reset.
//   P2  no unexpected responses: a response is only delivered for an accepted
//       read request (count of responses never exceeds count of requests),
//       at most BRAM_STAGES requests in flight.
//   P3  data integrity: the response to a read of f_addr (picked
//       non-deterministically, any position in the stream) carries rid ==
//       arid of that request and rdata == the last value written to f_addr
//       through the w-channel before the read was accepted (in-order).
//   P4  BRAM port: bram_we only with bram_en; one handshake per cycle.
// Covers: write then read-back of f_addr, pipeline full, back-pressure.
`default_nettype none

module fv_alrdwr_to_bram #(
    // data/address path is pure wiring (no data-dependent control), so narrow
    // widths keep the proof fast without loss of generality
    parameter integer ADDR_WIDTH  = 8,
    parameter integer DATA_BITS   = 0,
    parameter integer BRAM_STAGES = 1,
    parameter integer ID_WIDTH    = 2,
    parameter integer RD_PRIO     = 1
) (
    input  wire                            clk,
    input  wire                            rst,

    input  wire [ADDR_WIDTH-1:DATA_BITS]   s_al_waddr,
    input  wire                            s_al_wvalid,
    input  wire [(8<<DATA_BITS)-1:0]       s_al_wdata,

    input  wire [ADDR_WIDTH-1:DATA_BITS]   s_al_araddr,
    input  wire                            s_al_arvalid,
    input  wire [ID_WIDTH-1:0]             s_al_arid,

    input  wire                            s_al_rready
);

localparam integer DATA_WIDTH = 8 << DATA_BITS;
localparam integer AW         = ADDR_WIDTH - DATA_BITS;
localparam integer CW         = 3;               // in-flight counter width

wire                    s_al_wready;
wire                    s_al_arready;
wire [DATA_WIDTH-1:0]   s_al_rdata;
wire                    s_al_rvalid;
wire [ID_WIDTH-1:0]     s_al_rid;

wire [AW-1:0]           bram_addr;
wire                    bram_en;
wire                    bram_we;
wire                    bram_le;
wire [DATA_WIDTH-1:0]   bram_data_wr;
wire [DATA_WIDTH-1:0]   bram_data_rd;

alrdwr_to_bram #(
    .ADDR_WIDTH(ADDR_WIDTH), .DATA_BITS(DATA_BITS), .BRAM_STAGES(BRAM_STAGES),
    .ID_WIDTH(ID_WIDTH), .RD_PRIO(RD_PRIO)
) dut (
    .clk(clk), .rst(rst),
    .s_al_waddr(s_al_waddr), .s_al_wvalid(s_al_wvalid), .s_al_wdata(s_al_wdata), .s_al_wready(s_al_wready),
    .s_al_araddr(s_al_araddr), .s_al_arvalid(s_al_arvalid), .s_al_arid(s_al_arid), .s_al_arready(s_al_arready),
    .s_al_rdata(s_al_rdata), .s_al_rvalid(s_al_rvalid), .s_al_rid(s_al_rid), .s_al_rready(s_al_rready),
    .bram_addr(bram_addr), .bram_en(bram_en), .bram_we(bram_we), .bram_le(bram_le),
    .bram_data_wr(bram_data_wr), .bram_data_rd(bram_data_rd)
);

`ifdef FORMAL
(* anyconst *) reg  [AW-1:0]         f_addr;     // tracked memory address
(* anyseq   *) wire                  f_pick;     // pick a read to track
(* anyseq   *) wire [DATA_WIDTH-1:0] f_junk;     // data of untracked addresses
(* anyseq   *) wire [DATA_WIDTH-1:0] f_junk_we;  // read reg on a write cycle

reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

////////////////////////////////////////////////////////////////////////////
// BRAM model (single cell at f_addr)
reg  [DATA_WIDTH-1:0] f_mem;
wire [DATA_WIDTH-1:0] f_mem_rd = (bram_addr == f_addr) ? f_mem : f_junk;

always @(posedge clk)
    if (bram_en && bram_we && bram_addr == f_addr)
        f_mem <= bram_data_wr;

generate
if (BRAM_STAGES == 0) begin : bram0
    assign bram_data_rd = f_mem_rd;
end else begin : bram12
    reg [DATA_WIDTH-1:0] q1;
    always @(posedge clk)
        if (bram_en)
            q1 <= bram_we ? f_junk_we : f_mem_rd;

    if (BRAM_STAGES == 1) begin : s1
        assign bram_data_rd = q1;
    end else begin : s2
        reg [DATA_WIDTH-1:0] q2;
        always @(posedge clk)
            if (bram_le)
                q2 <= q1;
        assign bram_data_rd = q2;
    end
end
endgenerate

////////////////////////////////////////////////////////////////////////////
// AXI-S sources
always @(*) if (rst) begin
    assume(!s_al_wvalid);
    assume(!s_al_arvalid);
end

always @(posedge clk)
    if (f_past_valid && !$past(rst)) begin
        if ($past(s_al_wvalid && !s_al_wready)) begin
            assume(s_al_wvalid);
            assume(s_al_waddr == $past(s_al_waddr));
            assume(s_al_wdata == $past(s_al_wdata));
        end
        if ($past(s_al_arvalid && !s_al_arready)) begin
            assume(s_al_arvalid);
            assume(s_al_araddr == $past(s_al_araddr));
            assume(s_al_arid   == $past(s_al_arid));
        end
    end

wire f_w_hs  = s_al_wvalid  && s_al_wready;
wire f_ar_hs = s_al_arvalid && s_al_arready;
wire f_r_hs  = s_al_rvalid  && s_al_rready;

////////////////////////////////////////////////////////////////////////////
// Reference: last value written to f_addr via the w-channel
reg                  f_ref_vld;
reg [DATA_WIDTH-1:0] f_ref;
always @(posedge clk)
    if (rst)
        f_ref_vld <= 1'b0;
    else if (f_w_hs && s_al_waddr == f_addr) begin
        f_ref_vld <= 1'b1;
        f_ref     <= s_al_wdata;
    end

// Request / response accounting
reg [CW-1:0] f_req_seq;     // accepted read requests (mod 2^CW)
reg [CW-1:0] f_rsp_seq;     // delivered responses    (mod 2^CW)
wire [CW-1:0] f_inflight = f_req_seq - f_rsp_seq;

always @(posedge clk)
    if (rst) begin
        f_req_seq <= 0;
        f_rsp_seq <= 0;
    end else begin
        if (f_ar_hs) f_req_seq <= f_req_seq + 1'b1;
        if (f_r_hs)  f_rsp_seq <= f_rsp_seq + 1'b1;
    end

// Tracked read
reg                  f_trk;
reg [CW-1:0]         f_trk_seq;
reg [DATA_WIDTH-1:0] f_trk_data;
reg [ID_WIDTH-1:0]   f_trk_id;

wire                  f_trk_new  = f_ar_hs && !f_trk && f_pick && f_ref_vld && s_al_araddr == f_addr;
wire                  f_trk_act  = f_trk || f_trk_new;
wire [CW-1:0]         f_exp_seq  = f_trk ? f_trk_seq  : f_req_seq;
wire [DATA_WIDTH-1:0] f_exp_data = f_trk ? f_trk_data : f_ref;
wire [ID_WIDTH-1:0]   f_exp_id   = f_trk ? f_trk_id   : s_al_arid;
wire                  f_trk_done = f_trk_act && f_r_hs && f_rsp_seq == f_exp_seq;

always @(posedge clk)
    if (rst)
        f_trk <= 1'b0;
    else if (f_trk_done)
        f_trk <= 1'b0;
    else if (f_trk_new) begin
        f_trk      <= 1'b1;
        f_trk_seq  <= f_req_seq;
        f_trk_data <= f_ref;
        f_trk_id   <= s_al_arid;
    end

////////////////////////////////////////////////////////////////////////////
// Properties
always @(*) if (!f_init && !rst) begin
    // P2
    assert(f_inflight <= BRAM_STAGES);
    if (BRAM_STAGES == 0)
        assert(!f_r_hs || f_ar_hs);           // response together with its request
    else
        assert(!s_al_rvalid || f_inflight != 0);
    // P3
    if (f_trk_done) begin
        assert(s_al_rdata == f_exp_data);
        assert(s_al_rid   == f_exp_id);
    end
    if (f_trk)
        assert(f_trk_seq - f_rsp_seq < f_inflight);
    // P4
    assert(!bram_we || bram_en);
    assert(!(f_w_hs && f_ar_hs));
    assert(bram_en == (f_w_hs || f_ar_hs));
    assert(bram_we == f_w_hs);
    if (f_w_hs)
        assert(bram_addr == s_al_waddr && bram_data_wr == s_al_wdata);
    if (f_ar_hs)
        assert(bram_addr == s_al_araddr);
end

// P1
always @(posedge clk)
    if (f_past_valid && !$past(f_init)) begin
        if ($past(rst))
            assert(BRAM_STAGES == 0 || !s_al_rvalid);
        else if ($past(s_al_rvalid && !s_al_rready) && !rst) begin
            assert(s_al_rvalid);
            assert(s_al_rid   == $past(s_al_rid));
            // with async read only f_addr holds real memory data (symmetry)
            if (BRAM_STAGES != 0 || s_al_araddr == f_addr)
                assert(s_al_rdata == $past(s_al_rdata));
        end
    end

////////////////////////////////////////////////////////////////////////////
// Covers
reg f_trk_ok;
always @(posedge clk)
    if (rst) f_trk_ok <= 1'b0;
    else if (f_trk_done) f_trk_ok <= 1'b1;

always @(posedge clk) if (!f_init && !rst) begin
    cover(f_trk_ok);                                            // write + read back
    cover(f_trk_done && f_past_valid && $past(s_al_rvalid && !s_al_rready));
    cover(f_inflight == BRAM_STAGES && f_r_hs && f_ar_hs);      // full throughput
    if (RD_PRIO)                                                // arbitration
        cover(f_trk_ok && f_ar_hs && s_al_wvalid);
    else
        cover(f_trk_ok && f_w_hs && s_al_arvalid);
end
`endif

endmodule

`default_nettype wire
