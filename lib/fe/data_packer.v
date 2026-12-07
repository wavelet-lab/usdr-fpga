// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// 3x16 mode (cfg_mode_12 = 1, cfg_mode_3x16 = 1, COMPACT_3X16 = 1):
//   hack to stream 3, 6, 12, ... channels at full 16-bit precision. Since
//   3 x 16 = 4 x 12 = 48 bits, the 12-bit gearbox is reused unchanged; only
//   the lanes taken differ: lanes 0..5 of every group of 8 (6 channels per 8
//   lanes, i.e. lanes 0..5 for CH_COUNT = 8, 0..5 and 8..13 for 16). Only
//   available when CH_COUNT is a multiple of 8.
//   TX counterpart: data_unpacker2, which uses lanes 0 .. 3*CH_COUNT/4-1
//   (same layout for CH_COUNT = 8, differs for 16).
//
`default_nettype none
module data_packer #(
    parameter DATA_WIDTH = 16,
    parameter CH_COUNT = 16,
    parameter TAG_WIDTH = 1,
    parameter NO_BACKPRESSURE = 0,
    parameter COMPACT_3X16 = 0
) (
  input wire                            rst,
  input wire                            clk,

  input wire                            cfg_mode_12,
  input wire                            cfg_mode_3x16, // do 3x16 instead of 4x12 packing

  input wire [CH_COUNT * DATA_WIDTH - 1:0] s_in_data,
  input wire [TAG_WIDTH - 1:0]          s_in_tag,
  input wire                            s_in_valid,
  input wire                            s_in_last,
  input wire [CH_COUNT-1:0]             s_in_keep,
  output wire                           s_in_ready,

  output reg [CH_COUNT * 16 - 1:0]      m_out_data,
  output reg [TAG_WIDTH - 1:0]          m_out_tag,
  output reg                            m_out_valid,
  output reg                            m_out_last,
  output reg [CH_COUNT * 2 - 1:0]       m_out_keep,
  input wire                            m_out_ready
);


localparam CH_COUNT_3_2 = 3  * ((CH_COUNT + 1) / 2);
localparam CH_COUNT_1_2 = 1  * ((CH_COUNT + 1) / 2);

wire                        pack_3x16_into_12 = cfg_mode_3x16 && COMPACT_3X16;

wire [2  * CH_COUNT - 1:0]  packed_16_keep;
wire [CH_COUNT_3_2  - 1:0]  packed_12_keep;
wire [CH_COUNT_3_2  - 1:0]  packed_3x16_keep;

wire [16 * CH_COUNT - 1:0]  packed_16;
wire [12 * CH_COUNT - 1:0]  packed_12;
wire [12 * CH_COUNT - 1:0]  packed_3x16;

genvar i;
generate
for (i = 0; i < CH_COUNT; i=i+1) begin
    assign packed_12[12 * i + 11:12 * i] = s_in_data[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * (i + 1) - 12];
    assign packed_16[16 * i + 15:16 * i] = s_in_data[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * (i + 1) - 16];

    assign packed_16_keep[2 * i + 1:2*i] = {2{s_in_keep[i]}};
end

for (i = 0; i < CH_COUNT / 8; i=i+1) begin
    assign packed_3x16[96 * i + 95:96 * i]  = packed_16[128 * i + 95:128 * i];
    assign packed_3x16_keep[12*i + 11:12*i] = packed_16_keep[16 * i + 11:16 * i];
end


for (i = 0; i < CH_COUNT; i=i+2) begin
    assign packed_12_keep[3 * i / 2 + 0] = s_in_keep[i + 0];
    assign packed_12_keep[3 * i / 2 + 1] = s_in_keep[i + 0];
    if (i + 1 < CH_COUNT) begin
        assign packed_12_keep[3 * i / 2 + 2] = s_in_keep[i + 1];
    end
end
endgenerate


wire [CH_COUNT_3_2  - 1:0]  sel_packed_12_keep = (pack_3x16_into_12) ? packed_3x16_keep : packed_12_keep;
wire [12 * CH_COUNT - 1:0]  sel_packed_12      = (pack_3x16_into_12) ? packed_3x16      : packed_12;

reg [8 * CH_COUNT - 1:0]    res_12;
reg [1 * CH_COUNT - 1:0]    res_12_keep;
reg [1:0]                   state;

// Example for 256bit data bus
// 256 -> 192       | 0     | 0
// 256 -> 192 + 64  | 128   | 1
// 256 -> 128 + 128 | 64    | 1
// 256 -> 64  + 192 | 0     | 1

reg stall;

assign s_in_ready = m_out_ready && (NO_BACKPRESSURE || !stall);

// input word actually accepted; while the flush word is produced (stall)
// a waiting input word must not leak into the output
wire in_valid = s_in_valid && (NO_BACKPRESSURE || !stall);

wire mode_12_stage_1_ns = !sel_packed_12_keep[CH_COUNT_1_2];
wire mode_12_stage_2_ns = !sel_packed_12_keep[CH_COUNT];


always @(posedge clk) begin
    if (rst) begin
        state          <= 0;
        m_out_valid    <= 1'b0;
        stall          <= 1'b0;
    end else if (m_out_ready) begin

        if (m_out_valid && m_out_ready && stall) begin
            stall <= 1'b0;
        end

        if (in_valid) begin
            state <= state + 1'b1;

            if (cfg_mode_12) begin
                if (s_in_last && (NO_BACKPRESSURE || state == 3 || state == 0 || state == 1 && mode_12_stage_1_ns || state == 2 && mode_12_stage_2_ns )) begin
                    m_out_last     <= 1'b1;
                    state          <= 0;
                end else begin
                    m_out_last     <= 0;
                end
            end

            if (cfg_mode_12 && !NO_BACKPRESSURE) begin
                case (state)
                0: stall <= 0;
                1: begin stall <= s_in_last && !stall && !mode_12_stage_1_ns; end
                2: begin stall <= s_in_last && !stall && !mode_12_stage_2_ns; end
                3: stall <= 0;
                endcase
            end else begin
                stall <= 1'b0;
            end
        end

        if (!cfg_mode_12) begin
            m_out_data  <= packed_16;
            m_out_keep  <= packed_16_keep;
            m_out_valid <= in_valid;
            m_out_last  <= s_in_last;
            m_out_tag   <= s_in_tag;
        end else begin

            m_out_valid    <= (state == 2'b00) ? in_valid && s_in_last : in_valid;
            if (in_valid)
                m_out_tag  <= s_in_tag;

            if (m_out_valid && stall) begin
                state       <= 0;
                m_out_valid <= 1'b1;
                m_out_last  <= 1'b1;
            end

            case (state)
            0: begin
                m_out_data[12 * CH_COUNT - 1:0]             <= sel_packed_12;
                m_out_keep[CH_COUNT_3_2 - 1:0]              <= sel_packed_12_keep;
                m_out_keep[ 2 * CH_COUNT - 1:CH_COUNT_3_2]  <= 0;
            end

            1: begin
                m_out_data[16 * CH_COUNT - 1:12 * CH_COUNT] <= sel_packed_12[4 * CH_COUNT - 1:0];
                m_out_keep[ 2 * CH_COUNT - 1:CH_COUNT_3_2]  <= sel_packed_12_keep[CH_COUNT_1_2 - 1:0];

                res_12                                      <= sel_packed_12[12 * CH_COUNT - 1:4 * CH_COUNT];
                res_12_keep                                 <= sel_packed_12_keep[CH_COUNT_3_2 - 1:CH_COUNT_1_2];
            end

            2: begin
                m_out_data[8 * CH_COUNT - 1:0]              <= res_12;
                m_out_data[16 * CH_COUNT - 1:8 * CH_COUNT]  <= sel_packed_12[8 * CH_COUNT - 1:0];

                m_out_keep[1 * CH_COUNT - 1:0]              <= res_12_keep;
                m_out_keep[2 * CH_COUNT - 1: 1 * CH_COUNT]  <= in_valid ? sel_packed_12_keep[1 * CH_COUNT - 1:0] : 0;

                if (in_valid) begin
                    //res_12[8 * CH_COUNT - 1:4 * CH_COUNT]       <= sel_packed_12[12 * CH_COUNT - 1:8 * CH_COUNT];
                    //res_12_keep[1 * CH_COUNT - 1:CH_COUNT_1_2]  <= sel_packed_12_keep[CH_COUNT_3_2 - 1:1 * CH_COUNT];

                    res_12[4 * CH_COUNT - 1:0]       <= sel_packed_12[12 * CH_COUNT - 1:8 * CH_COUNT];
                    res_12_keep[CH_COUNT_1_2 - 1:0]  <= sel_packed_12_keep[CH_COUNT_3_2 - 1:1 * CH_COUNT];
                end
            end

            3: begin
                //m_out_data[4 * CH_COUNT - 1:0]              <= res_12[8 * CH_COUNT - 1:4 * CH_COUNT];
                m_out_data[4 * CH_COUNT - 1:0]              <= res_12[4 * CH_COUNT - 1:0];
                m_out_data[16 * CH_COUNT - 1:4 * CH_COUNT]  <= sel_packed_12;

                //m_out_keep[CH_COUNT_1_2 - 1:0]              <= res_12_keep[1 * CH_COUNT - 1:CH_COUNT_1_2];
                m_out_keep[CH_COUNT_1_2 - 1:0]              <= res_12_keep[CH_COUNT_1_2 - 1:0];
                m_out_keep[2 * CH_COUNT - 1:CH_COUNT_1_2]   <= in_valid ? sel_packed_12_keep : 0;
            end
            endcase


        end
    end
end




endmodule

`default_nettype wire
