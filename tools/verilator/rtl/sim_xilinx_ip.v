// SPDX-License-Identifier: CERN-OHL-P
//
// Behavioural models of the Vivado IP cores the board application cores
// instantiate. They exist only for the Verilator simulation daemon; widths,
// latency and write modes follow the .xci files in hw/<board>/ip.

`default_nettype none

// True dual port RAM, read latency 1, optional byte write enables.
// WRITE_MODE: 0 = WRITE_FIRST, 1 = NO_CHANGE.
module sim_tdp_ram #(
    parameter DATA_WIDTH = 64,
    parameter ADDR_WIDTH = 13,
    parameter WE_WIDTH   = 8,
    parameter BYTE_WIDTH = DATA_WIDTH / WE_WIDTH,
    parameter WRITE_MODE = 0
)(
    input  wire                  clka,
    input  wire                  rsta,
    input  wire                  ena,
    input  wire [WE_WIDTH-1:0]   wea,
    input  wire [ADDR_WIDTH-1:0] addra,
    input  wire [DATA_WIDTH-1:0] dina,
    output reg  [DATA_WIDTH-1:0] douta,

    input  wire                  clkb,
    input  wire                  rstb,
    input  wire                  enb,
    input  wire [WE_WIDTH-1:0]   web,
    input  wire [ADDR_WIDTH-1:0] addrb,
    input  wire [DATA_WIDTH-1:0] dinb,
    output reg  [DATA_WIDTH-1:0] doutb
);

reg [DATA_WIDTH-1:0] mem [0:(1 << ADDR_WIDTH) - 1] /* verilator public */;

function [DATA_WIDTH-1:0] merge;
    input [DATA_WIDTH-1:0] old;
    input [DATA_WIDTH-1:0] din;
    input [WE_WIDTH-1:0]   we;
    integer k;
    begin
        merge = old;
        for (k = 0; k < WE_WIDTH; k = k + 1) begin
            if (we[k])
                merge[k * BYTE_WIDTH +: BYTE_WIDTH] = din[k * BYTE_WIDTH +: BYTE_WIDTH];
        end
    end
endfunction

initial begin
    douta = 0;
    doutb = 0;
end

always @(posedge clka) begin
    if (ena) begin
        if (|wea) begin
            mem[addra] <= merge(mem[addra], dina, wea);
            if (WRITE_MODE == 0)
                douta <= merge(mem[addra], dina, wea);
        end else begin
            douta <= mem[addra];
        end
    end
    if (rsta)
        douta <= 0;
end

always @(posedge clkb) begin
    if (enb) begin
        if (|web) begin
            mem[addrb] <= merge(mem[addrb], dinb, web);
            if (WRITE_MODE == 0)
                doutb <= merge(mem[addrb], dinb, web);
        end else begin
            doutb <= mem[addrb];
        end
    end
    if (rstb)
        doutb <= 0;
end

endmodule


// RX sample buffer: 64 KiB, 64-bit ports, byte write enables
module blk_mem_gen_nrx (
    input  wire        clka,
    input  wire        rsta,
    input  wire        ena,
    input  wire [7:0]  wea,
    input  wire [12:0] addra,
    input  wire [63:0] dina,
    output wire [63:0] douta,
    input  wire        clkb,
    input  wire        rstb,
    input  wire        enb,
    input  wire [7:0]  web,
    input  wire [12:0] addrb,
    input  wire [63:0] dinb,
    output wire [63:0] doutb
);
sim_tdp_ram #(.DATA_WIDTH(64), .ADDR_WIDTH(13), .WE_WIDTH(8)) ram (
    .clka(clka), .rsta(rsta), .ena(ena), .wea(wea), .addra(addra), .dina(dina), .douta(douta),
    .clkb(clkb), .rstb(rstb), .enb(enb), .web(web), .addrb(addrb), .dinb(dinb), .doutb(doutb)
);
endmodule


// TX sample buffer of the plain TX front end: 96 KiB of 12-bit samples
module blk_mem_gen_ntx (
    input  wire        clka,
    input  wire        rsta,
    input  wire        ena,
    input  wire [5:0]  wea,
    input  wire [13:0] addra,
    input  wire [47:0] dina,
    output wire [47:0] douta,
    input  wire        clkb,
    input  wire        rstb,
    input  wire        enb,
    input  wire [5:0]  web,
    input  wire [13:0] addrb,
    input  wire [47:0] dinb,
    output wire [47:0] doutb
);
sim_tdp_ram #(.DATA_WIDTH(48), .ADDR_WIDTH(14), .WE_WIDTH(6)) ram (
    .clka(clka), .rsta(rsta), .ena(ena), .wea(wea), .addra(addra), .dina(dina), .douta(douta),
    .clkb(clkb), .rstb(rstb), .enb(enb), .web(web), .addrb(addrb), .dinb(dinb), .doutb(doutb)
);
endmodule


// TX sample buffer of the extended TX front end: 128 KiB, 64-bit ports
module blk_mem_gen_ntx_64_64_2 (
    input  wire        clka,
    input  wire        ena,
    input  wire [0:0]  wea,
    input  wire [13:0] addra,
    input  wire [63:0] dina,
    output wire [63:0] douta,
    input  wire        clkb,
    input  wire        enb,
    input  wire [0:0]  web,
    input  wire [13:0] addrb,
    input  wire [63:0] dinb,
    output wire [63:0] doutb
);
sim_tdp_ram #(.DATA_WIDTH(64), .ADDR_WIDTH(14), .WE_WIDTH(1), .WRITE_MODE(1)) ram (
    .clka(clka), .rsta(1'b0), .ena(ena), .wea(wea), .addra(addra), .dina(dina), .douta(douta),
    .clkb(clkb), .rstb(1'b0), .enb(enb), .web(web), .addrb(addrb), .dinb(dinb), .doutb(doutb)
);
endmodule


// USB packet RAM: port A 8 bit x 4096, port B 32 bit x 1024 (byte 0 of a
// word is its bits [7:0])
module blk_mem_gen_usb (
    input  wire        clka,
    input  wire        ena,
    input  wire [0:0]  wea,
    input  wire [11:0] addra,
    input  wire [7:0]  dina,
    output reg  [7:0]  douta,
    input  wire        clkb,
    input  wire        enb,
    input  wire [0:0]  web,
    input  wire [9:0]  addrb,
    input  wire [31:0] dinb,
    output reg  [31:0] doutb
);

reg [7:0] mem [0:4095];

initial begin
    douta = 0;
    doutb = 0;
end

always @(posedge clka) begin
    if (ena) begin
        if (wea) begin
            mem[addra] <= dina;
            douta      <= dina;
        end else begin
            douta <= mem[addra];
        end
    end
end

always @(posedge clkb) begin
    if (enb) begin
        if (web) begin
            mem[{addrb, 2'd0}] <= dinb[7:0];
            mem[{addrb, 2'd1}] <= dinb[15:8];
            mem[{addrb, 2'd2}] <= dinb[23:16];
            mem[{addrb, 2'd3}] <= dinb[31:24];
            doutb <= dinb;
        end else begin
            doutb <= { mem[{addrb, 2'd3}], mem[{addrb, 2'd2}], mem[{addrb, 2'd1}], mem[{addrb, 2'd0}] };
        end
    end
end

endmodule


// 512 point FFT placeholder. It keeps the stream framing of the core
// (always ready, one output frame per input frame, bin index on tuser) but
// does NOT transform the data: the samples pass through unchanged. Enough for
// register level tests of the FFT stream format, useless for spectra.
module xfft_0 (
    input  wire        aclk,
    input  wire        aresetn,
    input  wire [23:0] s_axis_config_tdata,
    input  wire        s_axis_config_tvalid,
    output wire        s_axis_config_tready,
    input  wire [31:0] s_axis_data_tdata,
    input  wire        s_axis_data_tvalid,
    output wire        s_axis_data_tready,
    input  wire        s_axis_data_tlast,
    output reg  [47:0] m_axis_data_tdata,
    output reg  [8:0]  m_axis_data_tuser,
    output reg         m_axis_data_tvalid,
    input  wire        m_axis_data_tready,
    output reg         m_axis_data_tlast
);

assign s_axis_config_tready = 1'b1;
assign s_axis_data_tready   = aresetn;

reg [8:0] idx;

always @(posedge aclk) begin
    if (!aresetn) begin
        idx                <= 0;
        m_axis_data_tvalid <= 1'b0;
        m_axis_data_tlast  <= 1'b0;
        m_axis_data_tuser  <= 0;
        m_axis_data_tdata  <= 0;
    end else begin
        m_axis_data_tvalid <= s_axis_data_tvalid;
        m_axis_data_tlast  <= s_axis_data_tvalid && (idx == 9'd511);
        m_axis_data_tuser  <= idx;
        m_axis_data_tdata  <= { {8{s_axis_data_tdata[29]}}, s_axis_data_tdata[29:16], 2'b00,
                                {8{s_axis_data_tdata[13]}}, s_axis_data_tdata[13:0],  2'b00 };
        if (s_axis_data_tvalid)
            idx <= idx + 1'b1;
    end
end

endmodule

`default_nettype wire
