// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// AL bus to single-port BRAM-like memory adapter.
//
// AL bus
// ------
// Simplified AXI4-Lite with three channels. Each channel is an independent
// AXI-Stream style handshake: payload transfers on a clock where valid && ready,
// the source holds valid and its payload stable until accepted, and valid
// must be low while in reset.
//   w-channel  (s_al_w*)  write: address and data in the same beat; there is no
//                         write response, the handshake is the only completion.
//   a-channel  (s_al_ar*) read request: address + ID.
//   r-channel  (s_al_r*)  read response: data + ID of the request it answers.
// Addresses are byte addresses with the in-word bits dropped, i.e. bits
// [ADDR_WIDTH-1:DATA_BITS] form the word index into the memory.
//
// Operation
// ---------
// The memory has one port, so at most one operation (read or write) is issued
// per clock. When both a read and a write are pending, RD_PRIO picks the winner;
// the loser simply sees ready low and waits. The selected address goes to
// bram_addr, bram_en is asserted for the accepted operation and bram_we for a
// write. A write is committed by the memory at the clock edge that ends the
// handshake cycle, so any read accepted on a later cycle returns the new data.
// Note that reads and writes travel on separate channels: their relative order
// is decided here by the arbiter, not by the order the master raised valid. A
// master that needs read-after-write ordering must wait for the write
// handshake before issuing the read.
//
// Reads are pipelined: one request per clock can be accepted while earlier
// responses are still in flight (up to BRAM_STAGES of them). Responses come back
// strictly in request order; s_al_rid is the s_al_arid of the matching request,
// carried alongside the data by axis_pipeline_mover. No reordering is done, so
// IDs are only for the master to tag its requests.
//
// Back-pressure: while a response is presented and s_al_rready is low, nothing
// new is accepted on either the a- or the w-channel. The memory port stays
// idle (bram_en low) and the read pipeline holds, so the presented data cannot
// be disturbed. With s_al_rready held high the adapter sustains one operation
// per clock.
//
// Parameters
// ----------
//   ADDR_WIDTH   Byte address width. The memory holds 2^(ADDR_WIDTH-DATA_BITS)
//                words.
//   DATA_BITS    log2 of bytes per word. DATA_WIDTH = 8 << DATA_BITS is
//                derived from it and should not be overridden.
//   ID_WIDTH     Width of the read ID passed from s_al_arid to s_al_rid.
//   RD_PRIO      Arbitration when a read and a write are pending in the same
//                clock: 1 = read wins, 0 = write wins. Priority is strict, so a
//                continuous stream on the winning channel starves the other.
//   BRAM_STAGES  Read latency of the attached memory in clocks, i.e. how the
//                memory must be built and connected:
//     0  Asynchronous read (distributed / LUT RAM, e.g. ram_sxp):
//          bram_data_rd = mem[bram_addr] combinationally.
//        The read response is the request passed straight through: s_al_rvalid
//        follows s_al_arvalid, s_al_rdata/s_al_rid are combinational from
//        s_al_araddr/s_al_arid, and s_al_arready depends on s_al_rready. This
//        is a combinational path from the a- to the r-channel, with no
//        registers on it. While such a response is stalled the read keeps the
//        port even with RD_PRIO = 0, so a late write cannot retract rvalid.
//     1  Synchronous BRAM without output register (DOA_REG = 0):
//          if (bram_en) dout <= mem[bram_addr];
//        dout must hold its value while bram_en is low (standard BRAM
//        behaviour). The output after a write cycle is never used, so any
//        write mode works (READ_FIRST / WRITE_FIRST / NO_CHANGE).
//     2  Synchronous BRAM with output register (DOA_REG = 1):
//          if (bram_en) q   <= mem[bram_addr];
//          if (bram_le) dout <= q;
//        Connect bram_le to the output-register clock enable (REGCE).
//        Any write mode works here as well.
//   bram_le is only needed for BRAM_STAGES = 2. It may be left unconnected
//   otherwise.
//
// BRAM port mapping: bram_addr -> ADDR, bram_en -> EN, bram_we -> WE (all byte
// lanes; asserted only together with bram_en), bram_data_wr -> DIN,
// bram_data_rd <- DOUT, bram_le -> REGCE (BRAM_STAGES = 2).
//
// Reset (rst) is synchronous, active high.
//
// Formal verification (all BRAM_STAGES / RD_PRIO combinations):
// sym/alrdwr_to_bram/formal.
//
`default_nettype none
module alrdwr_to_bram #(
    parameter ADDR_WIDTH = 12,
    parameter DATA_BITS = 2,
    parameter DATA_WIDTH = 8<<DATA_BITS,
    parameter BRAM_STAGES = 1,
    parameter ID_WIDTH = 1,
    parameter RD_PRIO = 1
)(
    input wire clk,
    input wire rst,

    // AL Write address channel
    input wire [ADDR_WIDTH - 1:DATA_BITS] s_al_waddr,
    input wire                        s_al_wvalid,
    input wire [DATA_WIDTH-1:0]       s_al_wdata,
    output wire                       s_al_wready,

    // AL Read address channel
    input wire [ADDR_WIDTH - 1:DATA_BITS] s_al_araddr,
    input wire                        s_al_arvalid,
    input wire [ID_WIDTH-1:0]         s_al_arid,
    output wire                       s_al_arready,

    // AL Read data channel signals
    output wire [DATA_WIDTH-1:0]      s_al_rdata,
    output wire                       s_al_rvalid,
    output wire [ID_WIDTH-1:0]        s_al_rid,
    input wire                        s_al_rready,

    // BRAM interface
    output wire [ADDR_WIDTH - 1:DATA_BITS] bram_addr,
    output wire                       bram_en,
    output wire                       bram_we,
    output wire                       bram_le,
    output wire [DATA_WIDTH-1:0]      bram_data_wr,
    input wire  [DATA_WIDTH-1:0]      bram_data_rd
);

wire read_ready_flag;
wire stall          = s_al_rvalid && !s_al_rready; //Data in pipeline

wire read_pending   = s_al_arvalid;
wire write_pending  = s_al_wvalid;

// BRAM_STAGES == 0: the response is the request passed through combinationally,
// so once it is presented (and stalled) the read must keep the port until
// accepted, otherwise a late write would retract s_al_rvalid (AXI-S violation).
reg  rd_lock;
always @(posedge clk) begin
    if (rst) begin
        rd_lock <= 1'b0;
    end else begin
        rd_lock <= (BRAM_STAGES == 0) && stall;
    end
end

wire read_op        = (read_pending && write_pending) ? (RD_PRIO || rd_lock) : !write_pending;

wire read_valid     = s_al_arvalid && read_op;

assign s_al_arready = !stall && read_op;
assign s_al_wready  = !stall && !read_op;

assign bram_addr = (read_op) ? s_al_araddr : s_al_waddr;
assign bram_en   = s_al_arvalid && s_al_arready || s_al_wvalid && s_al_wready;
assign bram_we   = s_al_wvalid && s_al_wready;

assign bram_data_wr = s_al_wdata;

assign s_al_rdata      = bram_data_rd;



axis_pipeline_mover #(.WIDTH(ID_WIDTH), .DEEP(BRAM_STAGES)) axis_pipeline_mover (
  .clk(clk),
  .rst(rst),

  .s_in_valid(read_valid),
  .s_in_ready(read_ready_flag),
  .s_in_data(s_al_arid),

  .m_out_valid(s_al_rvalid),
  .m_out_ready(s_al_rready),
  .m_out_data(s_al_rid),

  .move_valid(bram_le)
);


endmodule

`default_nettype wire
