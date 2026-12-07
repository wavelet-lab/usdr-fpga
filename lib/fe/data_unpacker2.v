// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Unpacks DMA words (CH_COUNT x 16 bit) into CH_COUNT sample lanes.
//
// Formats:
//   16-bit (cfg_mode_12 = 0)
//     One input word -> one output word, lanes passed through.
//
//   12-bit (cfg_mode_12 = 1, cfg_mode_3x16 = 0)
//     Samples packed back to back, 12 bits each. Every 12*CH_COUNT-bit chunk
//     of the input stream is one output word (sample in the top 12 bits of
//     each lane), so 3 input words give 4 output words: the 4th word is built
//     from the residual alone and stalls the input for one cycle. A packet
//     that ends with residual bytes left emits an extra flush word.
//
//   3x16 (cfg_mode_12 = 1, cfg_mode_3x16 = 1, COMPACT_3X16 = 1)
//     Hack to stream 3, 6, 12, ... channels at full 16-bit precision without
//     wasting the 4th lane of every group: 3 x 16 = 4 x 12 = 48 bits, so the
//     12-bit gearbox is reused unchanged (same 3 -> 4 word cadence, residual
//     and flush handling); only the mapping of a chunk to lanes differs.
//     Every 12*CH_COUNT-bit chunk is read as 3*CH_COUNT/4 16-bit samples in
//     lanes 0 .. 3*CH_COUNT/4-1:
//       CH_COUNT =  4 :  3 channels in lanes 0..2
//       CH_COUNT =  8 :  6 channels in lanes 0..5
//       CH_COUNT = 16 : 12 channels in lanes 0..11
//     The remaining lanes carry unrelated data and must be ignored (or routed
//     away by the shuffle) downstream.
//     One chunk is one frame (one sample of every channel), so a packet must
//     be a whole number of frames (byte count a multiple of 1.5*CH_COUNT):
//     the last word is then always full and m_out_lccnt = CH_COUNT-1.
//     RX counterpart: data_packer, which takes lanes 0..5 of every 8 (same
//     layout for CH_COUNT = 8, differs for 16, no 3x16 for CH_COUNT = 4).
//
// s_in_lbcnt (index of the last valid byte) is valid only when s_in_last is
// asserted; data_packeter_rb repeats the packet's final value on every word.
//
// m_out_nxt_* is a one-beat lookahead: whenever m_out is replaced
// (!m_out_valid || m_out_ready) the next m_out_valid / last / lccnt equal
// m_out_nxt_valid / last / lccnt. data_expander relies on this.
//
`default_nettype none
module data_unpacker2 #(
    parameter DATA_WIDTH = 16,
    parameter CH_COUNT = 16,
    parameter TAG_WIDTH = 1,
    parameter COMPACT_3X16 = 0,
    parameter _CH_COUNT_BITS = $clog2(CH_COUNT),
    parameter _CH_BCOUNT_BITS = _CH_COUNT_BITS + 1
) (
  input wire                            rst,
  input wire                            clk,

  input wire                            cfg_mode_12,
  input wire                            cfg_mode_3x16, // do 3x16 instead of 4x12 packing

  input wire [CH_COUNT * 16 - 1:0]      s_in_data,
  input wire [TAG_WIDTH - 1:0]          s_in_tag,
  input wire                            s_in_valid,
  input wire                            s_in_last,
  input wire [_CH_BCOUNT_BITS-1:0]      s_in_lbcnt,
  output wire                           s_in_ready,

  output reg [CH_COUNT * DATA_WIDTH - 1:0]  m_out_data,
  output reg [TAG_WIDTH - 1:0]              m_out_tag,
  output reg                                m_out_valid,
  output reg                                m_out_last,
  output reg [_CH_COUNT_BITS - 1:0]         m_out_lccnt,
  input wire                                m_out_ready,

  // For lookahead analysis not to block pipeline in unpacker stage
  output wire [_CH_COUNT_BITS - 1:0]        m_out_nxt_lccnt,
  output wire                               m_out_nxt_last,
  output wire                               m_out_nxt_valid
);

wire                        pack_3x16_into_12 = cfg_mode_3x16 && COMPACT_3X16;

// 16 ch * 16 bit = 256 bits / 32 bytes
// 24 bytes | 12bit lane
//
//    r |      res_12 + cur  | store
// 0: 1 | 256 ->        *192 | 64
// 1: 1 | 256 -> *64  + *128 | 128
// 2: 1 | 256 -> *128 +  *64 |
// 3: 0 |     ->        *192 |

reg [12 * CH_COUNT - 1:0]   res_12;
reg [_CH_COUNT_BITS  :0]    res_12_lbcnt;
reg [1:0]                   state;
reg                         stall;
reg                         stall_last;

wire [_CH_COUNT_BITS - 1:0]         unpacked_16_lccnt = s_in_lbcnt >> 1;

wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_16;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_12_0;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_12_1;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_12_2;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_12_3;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_16x3_0;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_16x3_1;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_16x3_2;
wire [DATA_WIDTH * CH_COUNT - 1:0]  unpacked_16x3_3;
wire [DATA_WIDTH * CH_COUNT - 1:0]  sel_unpacked_12_0;
wire [DATA_WIDTH * CH_COUNT - 1:0]  sel_unpacked_12_1;
wire [DATA_WIDTH * CH_COUNT - 1:0]  sel_unpacked_12_2;
wire [DATA_WIDTH * CH_COUNT - 1:0]  sel_unpacked_12_3;


wire [12 * CH_COUNT - 1:0]          packed_12_0 = { s_in_data[12 * CH_COUNT - 1:0] };
wire [12 * CH_COUNT - 1:0]          packed_12_1 = { s_in_data[8 * CH_COUNT - 1:0], res_12[4 * CH_COUNT - 1:0] };
wire [12 * CH_COUNT - 1:0]          packed_12_2 = { s_in_data[4 * CH_COUNT - 1:0], res_12[8 * CH_COUNT - 1:0] };
wire [12 * CH_COUNT - 1:0]          packed_12_3 = { res_12[12 * CH_COUNT - 1:0] };

// Requires extra cycle to flash remaining data at last transfer
localparam [_CH_COUNT_BITS:0]
    FULL_12_L0_BCNT = 12 * CH_COUNT / 8 - 1'b1,
    FULL_12_L1_BCNT =  8 * CH_COUNT / 8 - 1'b1,
    FULL_12_L2_BCNT =  4 * CH_COUNT / 8 - 1'b1;

// s_in_lbcnt is only meaningful on the last word (data_packeter_rb repeats the
// packet's final value on every word): a non-last word is always full
wire [_CH_COUNT_BITS:0] in_12_lbcnt = s_in_last ? s_in_lbcnt : (2 * CH_COUNT - 1);

wire st_0_12_extra = (s_in_lbcnt > FULL_12_L0_BCNT);
wire st_1_12_extra = (s_in_lbcnt > FULL_12_L1_BCNT);
wire st_2_12_extra = (s_in_lbcnt > FULL_12_L2_BCNT);


// no residual in state 0 (res_12_lbcnt may still hold the previous flush)
wire [_CH_COUNT_BITS + 1 - 1:0] unpacked_12_lccnt_0 = (st_0_12_extra) ? (CH_COUNT - 1'b1) : (((s_in_lbcnt + 1)<<1) / 3) - 1'b1;
wire [_CH_COUNT_BITS + 1 - 1:0] unpacked_12_lccnt_1 = (st_1_12_extra) ? (CH_COUNT - 1'b1) : (((s_in_lbcnt + res_12_lbcnt + 1)<<1) / 3) - 1'b1;
wire [_CH_COUNT_BITS + 1 - 1:0] unpacked_12_lccnt_2 = (st_2_12_extra) ? (CH_COUNT - 1'b1) : (((s_in_lbcnt + res_12_lbcnt + 1)<<1) / 3) - 1'b1;

wire [_CH_COUNT_BITS + 1 - 1:0] unpacked_12_rem_cnt =                                       (((0          + res_12_lbcnt)<<1) / 3) - 1'b1;

genvar i;
generate

for (i = 0; i < CH_COUNT; i=i+1) begin
    localparam LOW_CH = (i < 3 * (CH_COUNT / 4));

    if (DATA_WIDTH <= 12) begin
        assign unpacked_12_0[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = packed_12_0[12 * (i + 1) - 1:12 * (i + 1) - DATA_WIDTH];
        assign unpacked_12_1[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = packed_12_1[12 * (i + 1) - 1:12 * (i + 1) - DATA_WIDTH];
        assign unpacked_12_2[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = packed_12_2[12 * (i + 1) - 1:12 * (i + 1) - DATA_WIDTH];
        assign unpacked_12_3[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = packed_12_3[12 * (i + 1) - 1:12 * (i + 1) - DATA_WIDTH];
    end else begin
        assign unpacked_12_0[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = { packed_12_0[12 * (i + 1) - 1:12 * (i + 1) - 12], {(DATA_WIDTH-12){1'b0}}};
        assign unpacked_12_1[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = { packed_12_1[12 * (i + 1) - 1:12 * (i + 1) - 12], {(DATA_WIDTH-12){1'b0}}};
        assign unpacked_12_2[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = { packed_12_2[12 * (i + 1) - 1:12 * (i + 1) - 12], {(DATA_WIDTH-12){1'b0}}};
        assign unpacked_12_3[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = { packed_12_3[12 * (i + 1) - 1:12 * (i + 1) - 12], {(DATA_WIDTH-12){1'b0}}};
    end

    if (DATA_WIDTH <= 16) begin
        assign unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = s_in_data[16 * (i + 1) - 1:16 * (i + 1) - DATA_WIDTH];
    end else begin
        assign unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] = { s_in_data[16 * (i + 1) - 1:16 * (i + 1) - 16], {(DATA_WIDTH-16){1'b0}}};
    end

    if (DATA_WIDTH <= 16) begin
        assign unpacked_16x3_0[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? packed_12_0[16 * (i + 1) - 1:16 * (i + 1) - DATA_WIDTH] : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
        assign unpacked_16x3_1[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? packed_12_1[16 * (i + 1) - 1:16 * (i + 1) - DATA_WIDTH] : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
        assign unpacked_16x3_2[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? packed_12_2[16 * (i + 1) - 1:16 * (i + 1) - DATA_WIDTH] : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
        assign unpacked_16x3_3[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? packed_12_3[16 * (i + 1) - 1:16 * (i + 1) - DATA_WIDTH] : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
    end else begin
        assign unpacked_16x3_0[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? { packed_12_0[16 * (i + 1) - 1:16 * (i + 1) - 16], {(DATA_WIDTH-16){1'b0}}} : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
        assign unpacked_16x3_1[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? { packed_12_1[16 * (i + 1) - 1:16 * (i + 1) - 16], {(DATA_WIDTH-16){1'b0}}} : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
        assign unpacked_16x3_2[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? { packed_12_2[16 * (i + 1) - 1:16 * (i + 1) - 16], {(DATA_WIDTH-16){1'b0}}} : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
        assign unpacked_16x3_3[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i] =  LOW_CH ? { packed_12_3[16 * (i + 1) - 1:16 * (i + 1) - 16], {(DATA_WIDTH-16){1'b0}}} : unpacked_16[DATA_WIDTH * (i + 1) - 1:DATA_WIDTH * i];
    end
end

endgenerate

assign sel_unpacked_12_0 = pack_3x16_into_12 ? unpacked_16x3_0 : unpacked_12_0;
assign sel_unpacked_12_1 = pack_3x16_into_12 ? unpacked_16x3_1 : unpacked_12_1;
assign sel_unpacked_12_2 = pack_3x16_into_12 ? unpacked_16x3_2 : unpacked_12_2;
assign sel_unpacked_12_3 = pack_3x16_into_12 ? unpacked_16x3_3 : unpacked_12_3;

assign s_in_ready = m_out_ready && (!stall) || !m_out_valid;

wire immediate_last_12 = (state == 3) ||
    (state == 0 && !st_0_12_extra) ||
    (state == 1 && !st_1_12_extra) ||
    (state == 2 && !st_2_12_extra);

assign m_out_nxt_lccnt = (!stall && !s_in_last) ? (CH_COUNT - 1'b1) :
    (!cfg_mode_12) ? unpacked_16_lccnt :
    (state == 0 && !stall) ? unpacked_12_lccnt_0 :
    (state == 1 && !stall) ? unpacked_12_lccnt_1 :
    (state == 2 && !stall) ? unpacked_12_lccnt_2 : unpacked_12_rem_cnt;

assign m_out_nxt_last = (!cfg_mode_12) ? s_in_last :
    (stall) ? stall_last :
    (s_in_last && immediate_last_12);

assign m_out_nxt_valid = s_in_valid || stall;

always @(posedge clk) begin
    if (rst) begin
        state          <= 0;
        m_out_valid    <= 1'b0;
        stall          <= 1'b0;
        res_12_lbcnt   <= 0;
    end else if (m_out_ready || !m_out_valid) begin

        if (m_out_valid && m_out_ready && stall) begin
            stall <= 1'b0;
        end

        if (s_in_valid || (cfg_mode_12 && state == 3)) begin
            state <= state + 1'b1;

            if (cfg_mode_12) begin
                if (s_in_last && immediate_last_12) begin
                    m_out_last     <= 1'b1;
                    state          <= 0;
                end else begin
                    m_out_last     <= 0;
                end
            end

            if (cfg_mode_12) begin
                case (state)
                0: begin stall <= s_in_last && !stall && st_0_12_extra; end
                1: begin stall <= s_in_last && !stall && st_1_12_extra; end
                2: begin stall <= s_in_last && !stall && st_2_12_extra || (!s_in_last && !stall); end
                3: begin stall <= 0; end
                endcase

                stall_last <= s_in_last;
            end else begin
                stall <= 1'b0;
            end
        end

        m_out_valid <= m_out_nxt_valid;
        // flush / residual words keep the tag of the packet they belong to
        if (s_in_valid && !stall) begin
            m_out_tag   <= s_in_tag;
        end
        m_out_lccnt <= m_out_nxt_lccnt;

        if (!cfg_mode_12) begin
            m_out_data  <= unpacked_16;
            m_out_last  <= s_in_last;
        end else begin

            if (stall) begin
                state       <= 0;
                m_out_last  <= stall_last;
            end

            case (state)
            0: begin
                m_out_data <= sel_unpacked_12_0;

                if (s_in_valid) begin
                    res_12[4 * CH_COUNT - 1:0]  <=  s_in_data[16 * CH_COUNT - 1:12 * CH_COUNT];
                    res_12_lbcnt                <=  (in_12_lbcnt > FULL_12_L0_BCNT) ? in_12_lbcnt - FULL_12_L0_BCNT : 0;
                end
            end

            1: begin
                m_out_data <= sel_unpacked_12_1;

                if (s_in_valid) begin
                    res_12        <= s_in_data[16 * CH_COUNT - 1:8 * CH_COUNT];
                    res_12_lbcnt  <= (in_12_lbcnt > FULL_12_L1_BCNT) ? in_12_lbcnt - FULL_12_L1_BCNT : 0;
                end
            end

            2: begin
                m_out_data <= sel_unpacked_12_2;
                if (s_in_valid) begin
                    res_12        <= s_in_data[16 * CH_COUNT - 1:4 * CH_COUNT];
                    res_12_lbcnt  <= (in_12_lbcnt > FULL_12_L2_BCNT) ? in_12_lbcnt - FULL_12_L2_BCNT : 0;
                end
            end

            3: begin
                m_out_data <= sel_unpacked_12_3;
                if (s_in_valid) begin
                    res_12_lbcnt <= 0;
                end
            end
            endcase

        end
    end
end



endmodule

`default_nettype wire
