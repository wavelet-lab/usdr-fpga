// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
// Store-and-forward FIFO: a packet (terminated by tlast) is sent out only once
// it has been completely received. With ALLOW_ON_FULL, when the FIFO capacity
// (DEEP + EXTRA_REG words) is reached the head packet starts streaming out
// so the FIFO never blocks. Without ALLOW_ON_FULL a packet longer than the
// capacity can never complete and hangs the FIFO.
`default_nettype none
module axis_fifo_pkt #(
    parameter         WIDTH = 32,
    parameter         DEEP = 32,
    parameter         DEEP_BITS = (DEEP <= 16) ? 4 : (DEEP <= 32) ? 5 : (DEEP <= 64) ? 6 : (DEEP <= 128) ? 7 : 8,
    parameter   [0:0] EXTRA_REG = 1'b1,
    parameter   [0:0] PASSTHROUGH = 1'b0,
    parameter   [0:0] ALLOW_ON_FULL = 1'b1
)(
  input wire                       clk,
  input wire                       rst,

  input wire [WIDTH-1:0]           s_rx_tdata,
  input wire                       s_rx_tvalid,
  input wire                       s_rx_tlast,
  output wire                      s_rx_tready,

  output wire [WIDTH-1:0]          m_tx_tdata,
  output wire                      m_tx_tvalid,
  output wire                      m_tx_tlast,
  input wire                       m_tx_tready,

  output wire [DEEP_BITS-1+EXTRA_REG:0] fifo_used,
  output wire                      fifo_full,
  output wire                      fifo_empty
);

wire fifo_tx_tready;
wire fifo_tx_tvalid;

generate
if (PASSTHROUGH) begin
    assign fifo_tx_tready = m_tx_tready;
    assign m_tx_tvalid    = fifo_tx_tvalid;
end else begin
    // Complete packets stored = in_cnt - out_cnt <= DEEP + EXTRA_REG, which
    // fits the DEEP_BITS + 1 bit counters, so in_cnt != out_cnt never aliases.
    reg [DEEP_BITS:0]  in_cnt;
    reg [DEEP_BITS:0]  out_cnt;
    // send = a complete packet is stored, or (ALLOW_ON_FULL) the capacity was
    // reached and the head packet streams out up to its tlast. When a complete
    // packet is stored it is the head packet, so the streaming state only
    // matters while no complete packet is stored and both share one register.
    reg                send;

    wire               in_last_hs  = s_rx_tvalid && s_rx_tready && s_rx_tlast;
    wire               out_last_hs = m_tx_tvalid && m_tx_tready && m_tx_tlast;
    wire [DEEP_BITS:0] in_cnt_n    = in_cnt  + in_last_hs;
    wire [DEEP_BITS:0] out_cnt_n   = out_cnt + out_last_hs;

    always @(posedge clk) begin
        if (rst) begin
            in_cnt  <= 0;
            out_cnt <= 0;
            send    <= 1'b0;
        end else begin
            in_cnt  <= in_cnt_n;
            out_cnt <= out_cnt_n;
            send    <= (in_cnt_n != out_cnt_n) ||
                       (ALLOW_ON_FULL && (send || fifo_full) && !out_last_hs);
        end
    end

    // send only clears on an output tlast handshake, so valid is never
    // withdrawn before it is accepted (AXI-S)
    assign fifo_tx_tready = send && m_tx_tready;
    assign m_tx_tvalid    = send && fifo_tx_tvalid;
end
endgenerate

axis_fifo #(.WIDTH(WIDTH + 1), .DEEP(DEEP), .EXTRA_REG(EXTRA_REG)) fifo (
    .clk(clk),
    .rst(rst),

    .s_rx_tdata({s_rx_tlast, s_rx_tdata}),
    .s_rx_tvalid(s_rx_tvalid),
    .s_rx_tready(s_rx_tready),

    .m_tx_tdata({m_tx_tlast, m_tx_tdata}),
    .m_tx_tvalid(fifo_tx_tvalid),
    .m_tx_tready(fifo_tx_tready),
    

    .fifo_used(fifo_used),
    .fifo_full(fifo_full),
    .fifo_empty(fifo_empty)
);

endmodule

`default_nettype wire
