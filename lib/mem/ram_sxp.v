// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
// Simple Single and Dual port memory primitive optimized for xilinx 7s and us 
// TODO: add initializaton parameters!!!
//
`default_nettype none
module ram_sxp #(
    parameter DATA_WIDTH  = 6,
    parameter ADDR_WIDTH  = 5,
    parameter ULTRA_SCALE = 0,
    parameter MODE_SDP    = 1
)(
   input wire              wclk,
   input wire              we,
   input wire [ADDR_WIDTH-1:0] waddr,
   input wire [DATA_WIDTH-1:0] wdata,

   input wire [ADDR_WIDTH-1:0] raddr,
   output wire [DATA_WIDTH-1:0] rdata
);

`ifdef SYM
ram_sxp_sym #(
    .DATA_WIDTH(DATA_WIDTH),
    .ADDR_WIDTH(ADDR_WIDTH)
) ram_sxp_sym (
    .wclk(wclk),
    .we(we),
    .waddr(waddr),
    .wdata(wdata),
    .raddr(MODE_SDP ? raddr : waddr),
    .rdata(rdata)
);
`else
genvar i;
generate

localparam SLICE_BITS_US = (MODE_SDP) ? (ADDR_WIDTH <= 5 ? 14 : ADDR_WIDTH == 6 ? 7 : 1) : (ADDR_WIDTH <= 5 ? 16 : ADDR_WIDTH == 6 ? 8 : 1);
localparam SLICE_BITS_7S = (MODE_SDP) ? (ADDR_WIDTH <= 5 ? 6 : 3)                        : (ADDR_WIDTH <= 5 ? 8 : ADDR_WIDTH == 6 ? 4 : 1);

localparam SLICE_BITS = (ULTRA_SCALE) ? SLICE_BITS_US : SLICE_BITS_7S;
localparam COUNT      = (DATA_WIDTH + SLICE_BITS - 1) / SLICE_BITS;
wire [SLICE_BITS * COUNT-1:0] do;
wire [SLICE_BITS * COUNT-1:0] di = wdata;

for (i = 0; i < COUNT; i=i+1) begin
  if ((ULTRA_SCALE == 0 || DATA_WIDTH <= SLICE_BITS_7S) && ADDR_WIDTH <= 5) begin: part_7s_32
    wire [1:0] dextra;
    if (!MODE_SDP) begin
        assign do[SLICE_BITS*i+7:SLICE_BITS*i+6] = dextra;
    end
    RAM32M #(
        .INIT_A(64'h0000000000000000), // Initial contents of A Port
        .INIT_B(64'h0000000000000000), // Initial contents of B Port
        .INIT_C(64'h0000000000000000), // Initial contents of C Port
        .INIT_D(64'h0000000000000000)  // Initial contents of D Port
    ) RAM32X6SDP (
        .DOA(do[SLICE_BITS*i+1:SLICE_BITS*i+0]),
        .DOB(do[SLICE_BITS*i+3:SLICE_BITS*i+2]),
        .DOC(do[SLICE_BITS*i+5:SLICE_BITS*i+4]),
        .DOD(dextra),

        .ADDRA(MODE_SDP ? raddr : waddr),
        .ADDRB(MODE_SDP ? raddr : waddr),
        .ADDRC(MODE_SDP ? raddr : waddr),
        .ADDRD(waddr),

        .DIA(di[SLICE_BITS*i+1:SLICE_BITS*i+0]),
        .DIB(di[SLICE_BITS*i+3:SLICE_BITS*i+2]),
        .DIC(di[SLICE_BITS*i+5:SLICE_BITS*i+4]),
        .DID(MODE_SDP ? 2'b0 : di[SLICE_BITS*i+7:SLICE_BITS*i+6]),

        .WCLK(wclk),
        .WE(we)
    );
  end else if (ULTRA_SCALE == 1 && ADDR_WIDTH <= 5) begin: part_us_32
    wire [1:0] dextra;
    if (!MODE_SDP) begin
        assign do[SLICE_BITS*i+15:SLICE_BITS*i+14] = dextra;
    end
    RAM32M16 #(
        .INIT_A(64'h0000000000000000), // Initial contents of A Port
        .INIT_B(64'h0000000000000000), // Initial contents of B Port
        .INIT_C(64'h0000000000000000), // Initial contents of C Port
        .INIT_D(64'h0000000000000000), // Initial contents of D Port
        .INIT_E(64'h0000000000000000), // Initial contents of E Port
        .INIT_F(64'h0000000000000000), // Initial contents of F Port
        .INIT_G(64'h0000000000000000), // Initial contents of G Port
        .INIT_H(64'h0000000000000000)  // Initial contents of H Port
    ) RAM32X14SDP (
        .DOA(do[SLICE_BITS*i+1:SLICE_BITS*i+0]),
        .DOB(do[SLICE_BITS*i+3:SLICE_BITS*i+2]),
        .DOC(do[SLICE_BITS*i+5:SLICE_BITS*i+4]),
        .DOD(do[SLICE_BITS*i+7:SLICE_BITS*i+6]),
        .DOE(do[SLICE_BITS*i+9:SLICE_BITS*i+8]),
        .DOF(do[SLICE_BITS*i+11:SLICE_BITS*i+10]),
        .DOG(do[SLICE_BITS*i+13:SLICE_BITS*i+12]),
        .DOH(dextra),

        .ADDRA(MODE_SDP ? raddr : waddr),
        .ADDRB(MODE_SDP ? raddr : waddr),
        .ADDRC(MODE_SDP ? raddr : waddr),
        .ADDRD(MODE_SDP ? raddr : waddr),
        .ADDRE(MODE_SDP ? raddr : waddr),
        .ADDRF(MODE_SDP ? raddr : waddr),
        .ADDRG(MODE_SDP ? raddr : waddr),
        .ADDRH(waddr),

        .DIA(di[SLICE_BITS*i+1:SLICE_BITS*i+0]),
        .DIB(di[SLICE_BITS*i+3:SLICE_BITS*i+2]),
        .DIC(di[SLICE_BITS*i+5:SLICE_BITS*i+4]),
        .DID(di[SLICE_BITS*i+7:SLICE_BITS*i+6]),
        .DIE(di[SLICE_BITS*i+9:SLICE_BITS*i+8]),
        .DIF(di[SLICE_BITS*i+11:SLICE_BITS*i+10]),
        .DIG(di[SLICE_BITS*i+13:SLICE_BITS*i+12]),
        .DIH(MODE_SDP ? 2'b0 : di[SLICE_BITS*i+15:SLICE_BITS*i+14]),

        .WCLK(wclk),
        .WE(we)
    );
  end else if ((ULTRA_SCALE == 0 || DATA_WIDTH <= 3) && ADDR_WIDTH == 6) begin: part_7s_64
    wire [0:0] dextra;
    if (!MODE_SDP) begin
        assign do[SLICE_BITS*i+3] = dextra;
    end
    RAM64M #(
        .INIT_A(64'h0000000000000000), // Initial contents of A Port
        .INIT_B(64'h0000000000000000), // Initial contents of B Port
        .INIT_C(64'h0000000000000000), // Initial contents of C Port
        .INIT_D(64'h0000000000000000)  // Initial contents of D Port
    ) RAM64X3SDP (
        .DOA(do[SLICE_BITS*i+0]),
        .DOB(do[SLICE_BITS*i+1]),
        .DOC(do[SLICE_BITS*i+2]),
        .DOD(dextra),

        .ADDRA(MODE_SDP ? raddr : waddr),
        .ADDRB(MODE_SDP ? raddr : waddr),
        .ADDRC(MODE_SDP ? raddr : waddr),
        .ADDRD(waddr),

        .DIA(di[SLICE_BITS*i+0]),
        .DIB(di[SLICE_BITS*i+1]),
        .DIC(di[SLICE_BITS*i+2]),
        .DID(MODE_SDP ? 1'b0 : di[SLICE_BITS*i+3]),

        .WCLK(wclk),
        .WE(we)
    );
  end else if (ULTRA_SCALE == 1 && ADDR_WIDTH == 6) begin: part_us_64
    wire [0:0] dextra;
    if (!MODE_SDP) begin
        assign do[SLICE_BITS*i+7] = dextra;
    end
    RAM64M8 #(
        .INIT_A(64'h0000000000000000), // Initial contents of A Port
        .INIT_B(64'h0000000000000000), // Initial contents of B Port
        .INIT_C(64'h0000000000000000), // Initial contents of C Port
        .INIT_D(64'h0000000000000000), // Initial contents of D Port
        .INIT_E(64'h0000000000000000), // Initial contents of E Port
        .INIT_F(64'h0000000000000000), // Initial contents of F Port
        .INIT_G(64'h0000000000000000), // Initial contents of G Port
        .INIT_H(64'h0000000000000000)  // Initial contents of H Port
    ) RAM64X7SDP (
        .DOA(do[SLICE_BITS*i+0]),
        .DOB(do[SLICE_BITS*i+1]),
        .DOC(do[SLICE_BITS*i+2]),
        .DOD(do[SLICE_BITS*i+3]),
        .DOE(do[SLICE_BITS*i+4]),
        .DOF(do[SLICE_BITS*i+5]),
        .DOG(do[SLICE_BITS*i+6]),
        .DOH(dextra),

        .ADDRA(MODE_SDP ? raddr : waddr),
        .ADDRB(MODE_SDP ? raddr : waddr),
        .ADDRC(MODE_SDP ? raddr : waddr),
        .ADDRD(MODE_SDP ? raddr : waddr),
        .ADDRE(MODE_SDP ? raddr : waddr),
        .ADDRF(MODE_SDP ? raddr : waddr),
        .ADDRG(MODE_SDP ? raddr : waddr),
        .ADDRH(waddr),

        .DIA(di[SLICE_BITS*i+0]),
        .DIB(di[SLICE_BITS*i+1]),
        .DIC(di[SLICE_BITS*i+2]),
        .DID(di[SLICE_BITS*i+3]),
        .DIE(di[SLICE_BITS*i+4]),
        .DIF(di[SLICE_BITS*i+5]),
        .DIG(di[SLICE_BITS*i+6]),
        .DIH(MODE_SDP ? 1'b0 : di[SLICE_BITS*i+7]),

        .WCLK(wclk),
        .WE(we)
    );
  end else if (ULTRA_SCALE == 1 && ADDR_WIDTH == 7 && MODE_SDP) begin
    RAM128X1D #(.INIT(128'h0)) RAM128X1D_SDP (
        .SPO(),                   // 	Output 	1 	Read/Write port data output addressed by A
        .DPO(do[SLICE_BITS*i+0]), // 	Output 	1 	Read port data output addressed by DPRA
        .D(di[SLICE_BITS*i+0]),   // 	Input 	1 	Write data input addressed by A
        .A(waddr),                // 	Input 	7 	Read/Write port address bus
        .DPRA(raddr),             // 	Input 	7 	Read port address bus
        .WE(we),                  // 	Input 	1 	Write Enable
        .WCLK(wclk)               // 	Input 	1 	Write clock (reads are asynchronous)
    );
  end else if (ULTRA_SCALE == 1 && ADDR_WIDTH == 8 && MODE_SDP) begin
    RAM256X1D #(.INIT(256'h0)) RAM256X1D_SDP (
        .SPO(),                   // 	Output 	1 	Read/Write port data output addressed by A
        .DPO(do[SLICE_BITS*i+0]), // 	Output 	1 	Read port data output addressed by DPRA
        .D(di[SLICE_BITS*i+0]),   // 	Input 	1 	Write data input addressed by A
        .A(waddr),                // 	Input 	8 	Read/Write port address bus
        .DPRA(raddr),             // 	Input 	8 	Read port address bus
        .WE(we),                  // 	Input 	1 	Write Enable
        .WCLK(wclk)               // 	Input 	1 	Write clock (reads are asynchronous)
    );
  end else if (ULTRA_SCALE == 0 && (ADDR_WIDTH == 7 || ADDR_WIDTH == 8) && MODE_SDP) begin: part_7s_sdp_banked
    // 7-series has no 128/256 deep dual-port distributed RAM denser than
    // RAM64M (RAM128X1D is 1 bit per 4 LUTs, RAM256X1D is UltraScale only),
    // so build it from 2 or 4 banks of RAM64M (3 bits x 64 each) with a per
    // bank write enable and a LUT mux on the upper read address bits.
    localparam BANKS = 1 << (ADDR_WIDTH - 6);
    wire [2:0] bank_do [0:BANKS-1];
    genvar b;
    for (b = 0; b < BANKS; b = b + 1) begin: bank
      RAM64M #(
          .INIT_A(64'h0000000000000000),
          .INIT_B(64'h0000000000000000),
          .INIT_C(64'h0000000000000000),
          .INIT_D(64'h0000000000000000)
      ) RAM64X3SDP (
          .DOA(bank_do[b][0]),
          .DOB(bank_do[b][1]),
          .DOC(bank_do[b][2]),
          .DOD(),

          .ADDRA(raddr[5:0]),
          .ADDRB(raddr[5:0]),
          .ADDRC(raddr[5:0]),
          .ADDRD(waddr[5:0]),

          .DIA(di[SLICE_BITS*i+0]),
          .DIB(di[SLICE_BITS*i+1]),
          .DIC(di[SLICE_BITS*i+2]),
          .DID(1'b0),

          .WCLK(wclk),
          .WE(we && (waddr[ADDR_WIDTH-1:6] == b))
      );
    end
    assign do[SLICE_BITS*i+2:SLICE_BITS*i+0] = bank_do[raddr[ADDR_WIDTH-1:6]];
  end else if (ADDR_WIDTH == 7 && !MODE_SDP) begin: part_sp_128
    // Single port, 7-series and UltraScale
    RAM128X1S #(.INIT(128'h0)) RAM128X1S_SP (
        .O(do[SLICE_BITS*i+0]),   // 	Output 	1 	Read/Write port data output addressed by A
        .D(di[SLICE_BITS*i+0]),   // 	Input 	1 	Write data input addressed by A
        .A0(waddr[0]),            // 	Input 	7 	Read/Write port address bus
        .A1(waddr[1]),
        .A2(waddr[2]),
        .A3(waddr[3]),
        .A4(waddr[4]),
        .A5(waddr[5]),
        .A6(waddr[6]),
        .WE(we),                  // 	Input 	1 	Write Enable
        .WCLK(wclk)               // 	Input 	1 	Write clock (reads are asynchronous)
    );
  end else if (ADDR_WIDTH == 8 && !MODE_SDP) begin: part_sp_256
    // Single port, 7-series and UltraScale
    RAM256X1S #(.INIT(256'h0)) RAM256X1S_SP (
        .O(do[SLICE_BITS*i+0]),   // 	Output 	1 	Read/Write port data output addressed by A
        .D(di[SLICE_BITS*i+0]),   // 	Input 	1 	Write data input addressed by A
        .A(waddr),                // 	Input 	8 	Read/Write port address bus
        .WE(we),                  // 	Input 	1 	Write Enable
        .WCLK(wclk)               // 	Input 	1 	Write clock (reads are asynchronous)
    );
  end else begin
    unsupported_dpram_configuration assert_dpram(.DI(di), .DO(do));
  end
end

assign rdata = do[DATA_WIDTH-1:0];


endgenerate
`endif


endmodule

`default_nettype wire
