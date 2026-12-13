// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// USDR PROJECT
//
// MIPI RFFE from one command register: axis_rffe_smaster behind the same
// command / readback / interrupt ports as axis_i2c_dme_wrapper.
//
// Command (s_cmd_*), one write per command sequence:
//
//   [31:28] bus number
//   [27:24] slave address SA[3:0] (USID)
//   [23:16] command bits of the command frame, see axis_rffe_smaster
//   [15:8]  byte0, the first frame after the command frame
//   [7:0]   byte1, the second frame after the command frame
//
//   sequence                 [23:16]    byte0     byte1    bytes read
//   Register 0 Write         1DDDDDDD   -         -        0
//   Register Write           010AAAAA   data      -        0
//   Register Read            011AAAAA   -         -        1
//   Extended Register Write  00000000   address   data     0
//   Extended Register Read   0010CCCC   address   -        C + 1
//
// Two frames are stored (DATA_WR_COUNT = 2), so an Extended Register Write
// carries one data byte; with a byte count above one the bytes after byte1
// are sent as 0xFF. Commands 0001xxxx and 0011xxxx are dropped by the master
// without any activity on the bus and without a response.
//
// Readback (m_rb_*): the result of the last read sequence in [15:0], the
// last byte read in [7:0] and the one before it in [15:8] (DATA_RD_COUNT =
// 2, an Extended Register Read of more bytes returns the last two); [31:16]
// are zero. With REPORT_ERROR = 1 a read with a parity error returns
// ERROR_VALUE. A bus without a slave reads zeros, which is a parity error.
// A one byte read has [15:8] = 0, so an ERROR_VALUE with a non-zero upper
// byte cannot be taken for its data; for a two byte read it can.
//
// Interrupt (m_int_*): one beat when the result of a read sequence is in the
// readback register. Write sequences give no interrupt and do not change the
// readback register.
//
// As in axis_i2c_dme_wrapper a result stays in the readback register until
// it is read. The next result waits in the master, and the master takes no
// command while a result waits: read every result before the next read
// command, otherwise s_cmd_ready stays low after the second unread result.
//
// A bus number of BUS_COUNT or above behaves as a bus without a slave: SCLK
// runs, no SDATA is driven and a read returns the error value.
//
// SCLK is BUS_SPEED / (2 * CLOCK_DIV) with CLOCK_DIV rounded up, so it is
// never above RFFE_SPEED. sdata_out_eo = 1 drives sdata_out to the pin; each
// SDATA needs a pull-down or a bus keeper.

`default_nettype none
module axis_rffe_wrapper #(
    parameter BUS_COUNT    = 4,              // 1..16
    parameter RFFE_SPEED   = 1000000,        // SCLK, Hz
    parameter BUS_SPEED    = 125000000,      // clk, Hz
    parameter REPORT_ERROR = 1,
    parameter [15:0] ERROR_VALUE = 16'hbaad
)(
    input wire clk,
    input wire rst,

    output wire                  sclk_out,
    input wire  [BUS_COUNT-1:0]  sdata_in,
    output wire [BUS_COUNT-1:0]  sdata_out,
    output wire [BUS_COUNT-1:0]  sdata_out_eo,

    input wire         s_cmd_valid,
    input wire  [31:0] s_cmd_data,
    output wire        s_cmd_ready,

    output wire        m_rb_valid,
    output wire [31:0] m_rb_data,
    input wire         m_rb_ready,

    input wire         m_int_ready,
    output reg         m_int_valid
);

localparam RFFE_CMD_BUSNO_OFF = 28;
localparam RFFE_CMD_SA_OFF    = 24;
localparam RFFE_CMD_CMD_OFF   = 16;
localparam RFFE_CMD_BYTE0_OFF = 8;
localparam RFFE_CMD_BYTE1_OFF = 0;

wire [3:0] cmd_busno = s_cmd_data[RFFE_CMD_BUSNO_OFF + 3:RFFE_CMD_BUSNO_OFF];
wire [3:0] cmd_sa    = s_cmd_data[RFFE_CMD_SA_OFF + 3:RFFE_CMD_SA_OFF];
wire [7:0] cmd_cmd   = s_cmd_data[RFFE_CMD_CMD_OFF + 7:RFFE_CMD_CMD_OFF];
wire [7:0] cmd_byte0 = s_cmd_data[RFFE_CMD_BYTE0_OFF + 7:RFFE_CMD_BYTE0_OFF];
wire [7:0] cmd_byte1 = s_cmd_data[RFFE_CMD_BYTE1_OFF + 7:RFFE_CMD_BYTE1_OFF];

// Half an SCLK period in clk periods, rounded up
localparam CLOCK_DIV_CALC = (BUS_SPEED + 2 * RFFE_SPEED - 1) / (2 * RFFE_SPEED);
localparam CLOCK_DIV      = (CLOCK_DIV_CALC < 1) ? 1 : CLOCK_DIV_CALC;

// The master decodes all 16 bus numbers of the command word; the buses
// above BUS_COUNT have no pins.
localparam MAX_BUS_COUNT = 16;

wire [MAX_BUS_COUNT-1:0] sdata_o;
wire [MAX_BUS_COUNT-1:0] sdata_t;
wire [MAX_BUS_COUNT-1:0] sdata_i;

assign sdata_out    = sdata_o[BUS_COUNT-1:0];
assign sdata_out_eo = ~sdata_t[BUS_COUNT-1:0];

genvar i;
generate
    for (i = 0; i < MAX_BUS_COUNT; i = i + 1) begin: g_bus
        if (i < BUS_COUNT) begin: g_pin
            assign sdata_i[i] = sdata_in[i];
        end else begin: g_none
            assign sdata_i[i] = 1'b0;
        end
    end
endgenerate

wire        rx_valid;
wire        rx_ready;
wire [15:0] rx_data;

axis_rffe_smaster #(
    .BUS_COUNT(MAX_BUS_COUNT),
    .CLOCK_DIV(CLOCK_DIV),
    .ERROR_SET(REPORT_ERROR),
    .ERROR_VALUE(ERROR_VALUE),
    .DATA_WR_COUNT(2),
    .DATA_RD_COUNT(2),
    .NOTIFY_ALL(1'b0)
) rffe_master (
    .clk(clk),
    .rst(rst),

    .sclk_o(sclk_out),
    .sdata_o(sdata_o),
    .sdata_t(sdata_t),
    .sdata_i(sdata_i),

    .s_busno(cmd_busno),
    .s_sa(cmd_sa),
    .s_cmd(cmd_cmd),
    .s_data({ cmd_byte1, cmd_byte0 }),
    .s_valid(s_cmd_valid),
    .s_ready(s_cmd_ready),

    .m_rx_data(rx_data),
    .m_rx_valid(rx_valid),
    .m_rx_ready(rx_ready)
);

reg        temp_valid;
reg [15:0] temp_data;

always @(posedge clk) begin
    if (rst) begin
        temp_valid  <= 1'b0;
        temp_data   <= 16'h0;
        m_int_valid <= 1'b0;
    end else begin
        if (m_int_valid && m_int_ready) begin
            m_int_valid <= 1'b0;
        end

        if (temp_valid && m_rb_ready) begin
            temp_valid <= 1'b0;
        end

        if (rx_valid && rx_ready) begin
            temp_data   <= rx_data;
            temp_valid  <= 1'b1;
            m_int_valid <= 1'b1;
        end
    end
end

assign rx_ready   = !m_int_valid && !temp_valid;
assign m_rb_data  = { 16'h0, temp_data };
assign m_rb_valid = 1'b1;

endmodule

`default_nettype wire
