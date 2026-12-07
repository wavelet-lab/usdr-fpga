// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
//
`default_nettype none
module xlnx_startup_mmcm #(
    parameter [0:0] PCIE_INIT_ONLY = 1'b0,
    parameter [0:0] USB2_INIT_ONLY = 1'b0,
    parameter [0:0] HAS_RESET      = 1'b0,
    parameter       NOLOCK_BITS    = 28,
    parameter [0:0] DEBUG          = 1,
    parameter       DELTA_RESET    = 1
)(
    input wire cfg_reset,
    input wire cfg_mclk,
    output wire startup_mode_pcie,

    output wire pipe_mmcm_rst_n,

    input wire usb2_clk_ready,
    input wire pipe_mmcm_lock_out,
    input wire pipe_mmcm_clk_instopped,

    output wire brng_usb_logic_reset,
    output wire brng_phy_nrst,

    output wire brng_usb_user_reset,
    output wire usb2_fsm_done,

    output wire [4:0] debug_state
);

// Bring up PCIe/USB selection FSM
////////////////////////////////////////////////////////////////////
localparam [0:0]  SMODE_PCIE = 1'b0,
                  SMODE_USB2 = 1'b1;

wire manual_rst;

reg                  startup_mode = (USB2_INIT_ONLY) ? 1'b1 : 1'b0; // 0 - PCIE; 1 - USB2
reg                  pipe_mmcm_rst_n_r = 1'b1;

reg [NOLOCK_BITS-1:0] pcie_no_lock_cntr = 0;
reg                   brng_usb_clk_en_r = 1'b0;
reg                   brng_usb_nrst_r   = 1'b0;
reg                   brng_usb_user_reset_r = 1'b1;
reg                   brng_usb_logic_reset_r = 1'b1;

localparam           IUSB2_DLY = 8;
wire [4:0]           fsm_usb2_reinit = pcie_no_lock_cntr[IUSB2_DLY + 4:IUSB2_DLY];

localparam           DELAY_USBCLKEN         = 20;
localparam [4:0]     FUR_USBCLK_EN          = 5'd0,
                     FUR_PHYUSB_RESETB      = 5'd1+DELAY_USBCLKEN,
                     FUR_MCMS_RESET_ACT     = 5'd2+DELAY_USBCLKEN,
                     FUR_MCMS_RESET_RELEASE = 5'd3+DELAY_USBCLKEN,
                     FUR_MCMS_WAIT_LOCK_0   = 5'd4+DELAY_USBCLKEN,
                     FUR_MCMS_WAIT_LOCK_1   = 5'd5+DELAY_USBCLKEN,
                     FUR_MCMS_WAIT_LOCK_2   = 5'd6+DELAY_USBCLKEN,
                     FUR_MCMS_WAIT_LOCK_3   = 5'd7+DELAY_USBCLKEN,
                     FUR_PHY_LOGIC_RST_H    = 5'd8+DELAY_USBCLKEN,
                     FUR_PHY_LOGIC_RST_L    = 5'd9+DELAY_USBCLKEN,
                     FUR_END                = 5'd10+DELAY_USBCLKEN;

assign debug_state = fsm_usb2_reinit;

reg cfg_reset_p;
wire custom_rst = (DELTA_RESET) ? (cfg_reset_p != cfg_reset) : cfg_reset;
wire deam_mmcm = ~pipe_mmcm_lock_out || pipe_mmcm_clk_instopped;



generate 
if (DEBUG) begin
    vio_startup vio_startup(
        .clk(cfg_mclk),
        .probe_out0(manual_rst),
        .probe_in0(pcie_no_lock_cntr),
        .probe_in1(startup_mode),
        .probe_in2(pipe_mmcm_rst_n_r),
        .probe_in3(brng_usb_clk_en_r),
        .probe_in4(brng_usb_nrst_r),
        .probe_in5(brng_usb_user_reset_r),
        .probe_in6(brng_usb_logic_reset_r),
        .probe_in7(pipe_mmcm_clk_instopped),
        .probe_in8(custom_rst),
        .probe_in9(deam_mmcm),
        .probe_in10(cfg_reset_p),
        .probe_in11(cfg_reset)
   );
 
end else begin
    assign manual_rst = 1'b0;
end
endgenerate


always @(posedge cfg_mclk) begin
    cfg_reset_p <= cfg_reset;
end


always @(posedge cfg_mclk) begin
  if (HAS_RESET && custom_rst || manual_rst) begin
    startup_mode           <= (USB2_INIT_ONLY) ? 1'b1 : 1'b0; // 0 - PCIE; 1 - USB2
    pipe_mmcm_rst_n_r      <= 1'b1;
    pcie_no_lock_cntr      <= 0;
    brng_usb_clk_en_r      <= 1'b0;
    brng_usb_nrst_r        <= 1'b0;
    brng_usb_user_reset_r  <= 1'b1;
    brng_usb_logic_reset_r <= 1'b1;
  end else begin
    pcie_no_lock_cntr <= pcie_no_lock_cntr + 1'b1;

    if (pcie_no_lock_cntr[NOLOCK_BITS-1] == 1'b1 && startup_mode == SMODE_PCIE && deam_mmcm && !PCIE_INIT_ONLY && !USB2_INIT_ONLY) begin
        startup_mode <= SMODE_USB2;
    end
    
    if (startup_mode == SMODE_PCIE && !deam_mmcm ) begin
        pcie_no_lock_cntr <= 0;
    end

    if (pcie_no_lock_cntr[NOLOCK_BITS-1] == 1'b1 && startup_mode == SMODE_USB2 && !PCIE_INIT_ONLY) begin
        case (fsm_usb2_reinit)
        FUR_USBCLK_EN: begin
            brng_usb_clk_en_r   <= 1'b1;
            if (!usb2_clk_ready) begin
                pcie_no_lock_cntr[IUSB2_DLY + 4:IUSB2_DLY]    <= FUR_USBCLK_EN;
            end
        end
        FUR_PHYUSB_RESETB:       brng_usb_nrst_r     <= 1'b1;
        FUR_MCMS_RESET_ACT:      pipe_mmcm_rst_n_r   <= 1'b0;
        FUR_MCMS_RESET_RELEASE:  pipe_mmcm_rst_n_r   <= 1'b1;
        FUR_MCMS_WAIT_LOCK_0, FUR_MCMS_WAIT_LOCK_1, FUR_MCMS_WAIT_LOCK_2, FUR_MCMS_WAIT_LOCK_3: begin
            if (pipe_mmcm_lock_out && fsm_usb2_reinit == FUR_MCMS_WAIT_LOCK_3) begin
                brng_usb_user_reset_r <= 1'b0;
            end
            if (fsm_usb2_reinit == FUR_MCMS_WAIT_LOCK_2 && ~pipe_mmcm_lock_out) begin
                pcie_no_lock_cntr[IUSB2_DLY + 4:IUSB2_DLY]    <= FUR_MCMS_WAIT_LOCK_0;
            end
        end
        FUR_PHY_LOGIC_RST_H: brng_usb_logic_reset_r <= 1'b1;
        FUR_PHY_LOGIC_RST_L: brng_usb_logic_reset_r <= 1'b0;
        FUR_END:             pcie_no_lock_cntr[IUSB2_DLY + 4:IUSB2_DLY]    <= pcie_no_lock_cntr[IUSB2_DLY + 4:IUSB2_DLY];
        endcase
    end
  end
end

assign startup_mode_pcie    = (startup_mode == SMODE_PCIE);
assign brng_usb_logic_reset = brng_usb_logic_reset_r;
assign brng_phy_nrst        = brng_usb_nrst_r;
assign pipe_mmcm_rst_n      = pipe_mmcm_rst_n_r;
assign brng_usb_user_reset  = brng_usb_user_reset_r;

assign usb2_fsm_done        = fsm_usb2_reinit == FUR_END;

endmodule

`default_nettype wire
