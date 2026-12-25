// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
`default_nettype none
module axis_opt_pipeline #(
  parameter         WIDTH     = 32,
  parameter         PIPE_PASSTHROUGH = 0,
  parameter         PIPELINE  = 1,
  parameter         REG_READY = 0
) (
  input wire                       clk,
  input wire                       rst,

  input wire [WIDTH-1:0]           s_rx_tdata,
  input wire                       s_rx_tvalid,
  output wire                      s_rx_tready,

  output wire [WIDTH-1:0]          m_tx_tdata,
  output wire                      m_tx_tvalid,
  input wire                       m_tx_tready
);

generate
if (PIPELINE && REG_READY) begin
    axis_fifo_trd #(.WIDTH(WIDTH)) axis_fifo_trd (
        .clk(clk),
        .rst(rst),

        .s_rx_tdata(s_rx_tdata),
        .s_rx_tvalid(s_rx_tvalid),
        .s_rx_tready(s_rx_tready),

        .m_tx_tdata(m_tx_tdata),
        .m_tx_tvalid(m_tx_tvalid),
        .m_tx_tready(m_tx_tready)
    );
end else if (PIPE_PASSTHROUGH) begin
    reg [WIDTH - 1:0] data;
    reg               valid;
    assign s_rx_tready = m_tx_tready;
	assign m_tx_tdata  = data;
	assign m_tx_tvalid = valid;

    always @(posedge clk) begin
        if (s_rx_tready) begin
            data  <= s_rx_tdata;
        end
    
        if (rst) begin
            valid <= 1'b0;
        end else if (s_rx_tready) begin    
            valid <= s_rx_tvalid;
        end
    end
end else if (PIPELINE) begin
	reg [WIDTH - 1:0] data;
	reg               valid;
	wire              ready = m_tx_tready;

	always @(posedge clk) begin
		if (rst) begin
			valid <= 0;
		end else begin
			if (ready && valid) begin
				valid <= 0;
			end

			if (s_rx_tvalid && s_rx_tready) begin
				data  <= s_rx_tdata;
				valid <= 1'b1;
			end
		end
	end

	assign s_rx_tready = (~valid || ready);
	assign m_tx_tdata  = data;
	assign m_tx_tvalid = valid;
end else begin
	assign s_rx_tready = m_tx_tready;
	assign m_tx_tdata  = s_rx_tdata;
	assign m_tx_tvalid = s_rx_tvalid;
end
endgenerate


endmodule

`default_nettype wire
