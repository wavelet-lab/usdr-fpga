// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
`default_nettype none
module event_deserialzer #(
    parameter COUNT = 16,
    parameter COUNT_BITS = 4
) (
    input wire clk,
    input wire rst,

    // Event source
    output reg [COUNT - 1:0]   mn_event_valid,
    input wire [COUNT - 1:0]   mn_event_ready,

    // Serialized event number    
    input wire [COUNT_BITS - 1:0] s_evno_data,
    input wire                 s_evno_valid,
    output wire                s_evno_ready
);

assign s_evno_ready = mn_event_ready[s_evno_data] || ~mn_event_valid[s_evno_data];

genvar i;
generate
for (i = 0; i < COUNT; i=i+1) begin: gen_vec
	always @(posedge clk) begin
		if (rst) begin
			mn_event_valid[i] <= 0;
		end else begin
			if (mn_event_valid[i] && mn_event_ready[i]) begin
				mn_event_valid[i] <= 0;
			end
			
			if (s_evno_valid && s_evno_ready && (s_evno_data == i)) begin
				mn_event_valid[i] <= 1'b1;
			end
		end
	end
end
endgenerate


endmodule

`default_nettype wire
