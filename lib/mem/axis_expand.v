`default_nettype none
module axis_expand #(
    parameter WIDTH = 8,
    parameter EXPAND = 2
)(
  input wire                       clk,
  input wire                       rst,

  input wire [WIDTH-1:0]           s_rx_tdata,
  input wire                       s_rx_tvalid,
  output wire                      s_rx_tready,

  output reg [EXPAND * WIDTH-1:0]  m_tx_tdata,
  output reg                       m_tx_tvalid,
  input wire                       m_tx_tready
);

// accept while the output register is empty or being drained
assign s_rx_tready = !m_tx_tvalid || m_tx_tready;

// at least one state bit: $clog2(1) = 0 would give a zero-width register
localparam EXP_REG_WIDTH = (EXPAND > 1) ? $clog2(EXPAND) : 1;

reg [EXP_REG_WIDTH - 1:0] state;
always @(posedge clk) begin
    if (rst) begin
        m_tx_tvalid <= 1'b0;
        state       <= 0;
    end else begin
        if (m_tx_tready) begin
            m_tx_tvalid <= 1'b0;
        end

        if (s_rx_tvalid && s_rx_tready) begin
            state       <= state + 1'b1;

            if (state == EXPAND - 1) begin
                m_tx_tvalid <= 1'b1;
                state       <= 0;
            end
        end
    end
end

always @(posedge clk) begin
    if (s_rx_tvalid && s_rx_tready) begin
        m_tx_tdata[WIDTH * state +: WIDTH] <= s_rx_tdata;
    end
end


endmodule

`default_nettype wire
