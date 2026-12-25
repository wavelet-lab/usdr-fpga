// Models for gen_init.sh (yosys sim replay), copy of sym/usb2_core/sim_models.v
// without the BRAM initial loop (yosys unroll limit; sim -zinit zeroes it).
// Memories start at 0, as the FPGA block / distributed RAMs do.

// Dual port BRAM: port A 4096 x 8 (phy_clk, usb2_tran_if), port B 1024 x 32
// (clk, frontends); read first, 1 cycle read latency, little endian lanes.
module blk_mem_gen_usb #(
    parameter ADDR = 12
) (
    input             clka,
    input             ena,
    input             wea,
    input  [ADDR-1:0] addra,
    input  [7:0]      dina,
    output reg [7:0]  douta,

    input             clkb,
    input             enb,
    input  [3:0]      web,
    input  [ADDR-1:2] addrb,
    input  [31:0]     dinb,
    output reg [31:0] doutb
);
reg [7:0] mem [0:(1 << ADDR)-1];
integer i;
// no initial loop (yosys unroll limit): sim -zinit zeroes it

always @(posedge clka) if (ena) begin
  douta <= mem[addra];
  if (wea) mem[addra] <= dina;
end

always @(posedge clkb) if (enb) begin
  doutb <= {mem[{addrb, 2'd3}], mem[{addrb, 2'd2}], mem[{addrb, 2'd1}], mem[{addrb, 2'd0}]};
  if (web[0]) mem[{addrb, 2'd0}] <= dinb[7:0];
  if (web[1]) mem[{addrb, 2'd1}] <= dinb[15:8];
  if (web[2]) mem[{addrb, 2'd2}] <= dinb[23:16];
  if (web[3]) mem[{addrb, 2'd3}] <= dinb[31:24];
end
endmodule

// Distributed RAM (lib/mem/ram_sxp.v without the SYM define): synchronous
// write, asynchronous read
module ram_sxp #(
    parameter DATA_WIDTH  = 6,
    parameter ADDR_WIDTH  = 5,
    parameter ULTRA_SCALE = 0,
    parameter MODE_SDP    = 1
)(
   input                   wclk,
   input                   we,
   input  [ADDR_WIDTH-1:0] waddr,
   input  [DATA_WIDTH-1:0] wdata,
   input  [ADDR_WIDTH-1:0] raddr,
   output [DATA_WIDTH-1:0] rdata
);
reg [DATA_WIDTH-1:0] mem [0:(1 << ADDR_WIDTH)-1];
integer i;
initial for (i = 0; i < (1 << ADDR_WIDTH); i = i + 1) mem[i] = 0;
always @(posedge wclk) if (we) mem[waddr] <= wdata;
assign rdata = mem[MODE_SDP ? raddr : waddr];
endmodule

// ChipScope VIO in usb2_ulpi_usbeps (DEBUG | 1): no function
module vio_usb(
    input        clk,
    input  [9:0] probe_in0,
    input        probe_in1, probe_in2, probe_in3, probe_in4, probe_in5,
    input  [6:0] probe_in6,
    input  [9:0] probe_in7, probe_in8, probe_in9,
    input  [2:0] probe_in10,
    input  [3:0] probe_in11,
    input  [1:0] probe_in12,
    input [10:0] probe_in13,
    input        probe_in14, probe_in15
);
endmodule
