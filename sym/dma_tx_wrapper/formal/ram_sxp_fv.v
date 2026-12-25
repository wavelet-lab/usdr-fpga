// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// Formal model of ram_sxp_sym (async read LUT RAM). With FV_RAM_INIT0 the
// contents start at 0, as the INIT of the RAM32M / RAM64M primitives after
// FPGA configuration; without it they start arbitrary (stale data).
module ram_sxp_sym #(
    parameter DATA_WIDTH = 6,
    parameter ADDR_WIDTH = 5
)(
   input                   wclk,
   input                   we,
   input  [ADDR_WIDTH-1:0] waddr,
   input  [DATA_WIDTH-1:0] wdata,

   input  [ADDR_WIDTH-1:0] raddr,
   output [DATA_WIDTH-1:0] rdata
);

localparam N = 1 << ADDR_WIDTH;
reg [DATA_WIDTH*N-1:0] m;
`ifdef FV_RAM_INIT0
initial m = 0;
`endif

integer i;
always @(posedge wclk) begin
    for (i = 0; i < N; i = i + 1)
        if (we && waddr == i)
            m[i*DATA_WIDTH +: DATA_WIDTH] <= wdata;
end

reg [DATA_WIDTH-1:0] rd;
integer k;
always @* begin
    rd = 0;
    for (k = 0; k < N; k = k + 1)
        if (raddr == k)
            rd = m[k*DATA_WIDTH +: DATA_WIDTH];
end
assign rdata = rd;

endmodule
