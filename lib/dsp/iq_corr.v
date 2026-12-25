// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
// IQ imbalance correction: a 2x2 real matrix applied to one complex (I/Q) sample stream
//
//     I' = AMP_I * I + TAN_Q * Q
//     Q' = AMP_Q * Q + TAN_I * I
//
// AMP_* compensate the gain mismatch between the I and Q branches, TAN_* the quadrature
// (phase) error. The coefficients are computed by the host: usdr-lib m2_lm6_1/usdr_ctrl.c
// usdr_calc_iqimb(), written as CFG_REG_IQIMB_0..3 = AMP_I, AMP_Q, TAN_I, TAN_Q to the
// uSDR RX chain (usdr_rx_chain) and TX chain (usdr_tx_chain).
//
// Ports
//   in_data   { Q[WIDTH-1:0], I[WIDTH-1:0] }, signed
//   cfg_amp   { AMP_Q, AMP_I }, signed CFG_WIDTH each
//   cfg_tan   { TAN_Q, TAN_I }, signed CFG_WIDTH each
//   out_data  { Q'[OUT_WIDTH-1:0], I'[OUT_WIDTH-1:0] }, signed
//
// Fixed point
//   The products and sums are EXT_WIDTH = WIDTH + CFG_WIDTH - 1 bits wide and the output is
//   their top OUT_WIDTH bits, i.e. out = sum >> (EXT_WIDTH - OUT_WIDTH). A coefficient of
//   2^(EXT_WIDTH - OUT_WIDTH) is unity gain:
//     usdr_tx_chain  WIDTH 18, CFG_WIDTH 24, OUT_WIDTH 16: out = sum >> 25
//     usdr_rx_chain  WIDTH 16, CFG_WIDTH 24, OUT_WIDTH 17: out = sum >> 22, 0x400000 = 1.0
//                    (the 17-bit output feeds the 17-bit CORDIC input, one bit of headroom)
//   ROUNDING = 1 rounds half up (0.5 output LSB added before the shift), ROUNDING = 0
//   truncates (floor, -0.5 LSB average bias: a near-unity coefficient 1 - 2^-k turns every
//   positive sample into sample - 1).
//   There is no saturation: the sum must fit EXT_WIDTH bits, which holds while
//   |AMP| + |TAN| <= 2^(CFG_WIDTH - 1) for each output (the host scales used on uSDR, 0.5 for
//   RX and 0.354 for TX, keep it below 0.71 of that). An output range above OUT_WIDTH
//   wraps; the caller provides the headroom or clamps the result (usdr_tx_chain clamps its
//   16-bit output to 15 bits).
//
// Timing
//   Latency 2 clocks: out_valid follows in_valid by 2 clocks. Stages are loaded only on a
//   valid, so out_data holds its value between output valids (gaps in in_valid are fine).
//   cfg_tan is sampled with the input sample (stage 0) and cfg_amp one clock later
//   (stage 1); both are meant to be quasi-static (may come from another clock domain and
//   change only while the data is not used). rst clears the valid pipeline only.
//
// Resources: 4 multipliers (DSP48: stage 0 A * B + C with C = rounding constant, stage 1
// A * B + C with C = the stage 0 product).
//
//            stage 0                 stage 1
//   I ----+--------------[reg]------ * AMP_I --(+)--[reg]-- I'
//          \                                   /
//           +-- * TAN_I (+ rnd) --[reg]--+    /
//                                         \  /
//                                          \/
//                                          /\
//                                         /  \
//           +-- * TAN_Q (+ rnd) --[reg]--+    \
//          /                                   \
//   Q ----+--------------[reg]------ * AMP_Q --(+)--[reg]-- Q'
//
`default_nettype none
module iq_corr #(
    parameter WIDTH     = 16,
    parameter CFG_WIDTH = 16,
    parameter OUT_WIDTH = 16,
    parameter ROUNDING  = 1      // 1: round half up to OUT_WIDTH, 0: truncate (floor)
) (
    input wire clk,
    input wire rst,

    input wire [CFG_WIDTH * 2 - 1:0] cfg_amp,
    input wire [CFG_WIDTH * 2 - 1:0] cfg_tan,

    input wire [WIDTH * 2 - 1:0] in_data,
    input wire                   in_valid,

    output wire [OUT_WIDTH * 2 - 1:0] out_data,
    output reg                       out_valid

);

localparam EXT_WIDTH = (CFG_WIDTH + WIDTH) - 1; // Sign-extended double

// Rounding constant, 0.5 output LSB, added to the cross products in stage 0
localparam [EXT_WIDTH - 1:0] RND = ROUNDING ? ({{(EXT_WIDTH - 1){1'b0}}, 1'b1} << (EXT_WIDTH - OUT_WIDTH - 1)) : 0;


reg [WIDTH * 2 - 1:0]     data_s0_direct;

reg [EXT_WIDTH - 1:0]     data_s0_mtan_i;
reg [EXT_WIDTH - 1:0]     data_s0_mtan_q;

reg                       data_s0_valid;

reg [EXT_WIDTH - 1:0]     data_s1_corr_i;
reg [EXT_WIDTH - 1:0]     data_s1_corr_q;

always @(posedge clk) begin
    if (rst) begin
        data_s0_valid <= 0;
        out_valid     <= 0;
    end else begin
        data_s0_valid <= in_valid;
        out_valid     <= data_s0_valid;
    end
end

always @(posedge clk) begin
    if (in_valid) begin
        data_s0_direct <= in_data;
        data_s0_mtan_i <= $signed(in_data[WIDTH - 1:0])         * $signed(cfg_tan[CFG_WIDTH - 1:0])             + $signed(RND);
        data_s0_mtan_q <= $signed(in_data[2 * WIDTH - 1:WIDTH]) * $signed(cfg_tan[2 * CFG_WIDTH - 1:CFG_WIDTH]) + $signed(RND);
    end

    if (data_s0_valid) begin
        data_s1_corr_i <= $signed(data_s0_direct[WIDTH - 1:0])         * $signed(cfg_amp[CFG_WIDTH - 1:0])             + $signed(data_s0_mtan_q);
        data_s1_corr_q <= $signed(data_s0_direct[2 * WIDTH - 1:WIDTH]) * $signed(cfg_amp[2 * CFG_WIDTH - 1:CFG_WIDTH]) + $signed(data_s0_mtan_i);
    end
end

assign out_data = {
    data_s1_corr_q[EXT_WIDTH - 1:EXT_WIDTH - OUT_WIDTH],
    data_s1_corr_i[EXT_WIDTH - 1:EXT_WIDTH - OUT_WIDTH]
};

endmodule

`default_nettype wire
