module xtrx_init_pme_va3p0 #(
    parameter CFG_CLK   = 83_000_000,
    parameter I2C_SPEED = 100_000
)(
    input   clk,
    input   rst,

    input   sda_in,
    output  sda_out_eo,
    output  scl_out_eo,

    output  done
);

localparam        PME_I2C_ADDR   = 7'b110_0000;

localparam [7:0]  BUCK0_VOUT     = 8'h0a;
localparam [7:0]  BUCK1_VOUT     = 8'h0c;
localparam [7:0]  BUCK2_VOUT     = 8'h0e;
localparam [7:0]  BUCK3_VOUT     = 8'h10;
localparam [7:0]  VOUT_3300      = 8'hff;

localparam [7:0]  BUCK0_CTRL1    = 8'h02;
localparam [7:0]  BUCK1_CTRL1    = 8'h04;
localparam [7:0]  BUCK2_CTRL1    = 8'h06;
localparam [7:0]  BUCK3_CTRL1    = 8'h08;
localparam [7:0]  PMIC_CH_ENABLE = 8'h88;

localparam        PME_SEQ_LEN    = 2;

reg  [2:0]        pme_cmd_addr   = 0;
wire [15:0]       pme_cmd_data;
wire              pme_cmd_valid  = (pme_cmd_addr < PME_SEQ_LEN);
wire              pme_cmd_ready;

assign            done           = !pme_cmd_valid && pme_cmd_ready;

// Used as a ROM storage, Byte 0 will be sent out first
srl_ra  #(
    .WIDTH(16),
    .DEEP(PME_SEQ_LEN),
    .INIT_POS0( { VOUT_3300,      BUCK1_VOUT  } ),
    .INIT_POS1( { PMIC_CH_ENABLE, BUCK1_CTRL1 } )
) init_pme_seq (
    .addr_i(pme_cmd_addr),
    .data_o(pme_cmd_data),
    .clk(1'b0),
    .we(1'b0),
    .ce(1'b0),
    .rstq(1'b0)
);

always @(posedge clk) begin
    if (rst) begin
        pme_cmd_addr <= 0;
    end else if (pme_cmd_valid && pme_cmd_ready) begin
        pme_cmd_addr <= pme_cmd_addr + 1'b1;
    end
end

wire sda_out_t;
wire scl_out_t;
assign scl_out_eo = ~scl_out_t;
assign sda_out_eo = ~sda_out_t;

axis_i2c_smaster #(
    .BUS_COUNT(1),
    .CLOCK_DIV( (CFG_CLK / I2C_SPEED) / 4 ),
    .CLOCK_STRETCHING(1'b0),
    .ERROR_SET(1'b0),
    .DATA_WR_COUNT(2),
    .DATA_RD_COUNT(1),
    .ABORT_ON_ERROR(1'b0),
    .NOTIFY_ALL(1'b0)
) i2c_master (
    .clk(clk),
    .rst(rst),

    .sda_i(sda_in),
    .sda_t(sda_out_t),
    .scl_i(1'b1),
    .scl_t(scl_out_t),

    .s_busno(1'b0),
    .s_wrlen(2'd2),
    .s_rdlen(1'b0),
    .s_addr(PME_I2C_ADDR),
    .s_data(pme_cmd_data),
    .s_valid(pme_cmd_valid),
    .s_ready(pme_cmd_ready),

    .m_rx_data(),
    .m_rx_valid(),
    .m_rx_ready(1'b1)
);


endmodule
