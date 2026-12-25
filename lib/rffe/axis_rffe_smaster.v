// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// USDR PROJECT
//
// MIPI RFFE master: one command sequence per request on one of BUS_COUNT
// buses. All buses share SCLK, each bus has its own SDATA. The request and
// response ports follow axis_i2c_smaster.
//
// Request (s_*), one beat per command sequence:
//   s_busno  bus to use
//   s_sa     slave address SA[3:0] (USID)
//   s_cmd    the 8 command bits of the command frame. They select the
//            sequence and its length:
//
//     s_cmd      sequence                 frames sent after    frames
//                                         the command frame    read
//     1DDDDDDD   Register 0 Write         0                    0
//     010AAAAA   Register Write           1 (data)             0
//     011AAAAA   Register Read            0                    1
//     0000CCCC   Extended Register Write  1 (address) + C + 1  0
//     0010CCCC   Extended Register Read   1 (address)          C + 1
//     0011xxxx   Extended Register Write Long / Read Long: not supported
//     0001xxxx   reserved / not supported
//
//   s_data   the frames sent after the command frame, first frame in
//            s_data[7:0]: the data byte of Register Write, or the register
//            address followed by the data bytes of the extended commands.
//            Frames past DATA_WR_COUNT are sent as 0xFF.
//
//   A not supported command is accepted and dropped: nothing is sent.
//   The request is taken as it is on the clock edge with s_valid && s_ready.
//
// Response (m_rx_*): one beat after every read sequence, after every command
// when NOTIFY_ALL = 1. The bytes read are shifted in from the low end, as in
// axis_i2c_smaster: the last byte read is in m_rx_data[7:0], the one before
// in [15:8], and so on; unused upper bytes are zero. When more than
// DATA_RD_COUNT bytes are read the last DATA_RD_COUNT are returned.
// With ERROR_SET = 1 m_rx_data is ERROR_VALUE when a read frame had wrong
// parity (a bus without a slave reads zeros, which is wrong parity), and in
// the NOTIFY_ALL response to a dropped command.
// There is no response queue: while a response waits for m_rx_ready no new
// command is accepted, so m_rx_data is stable until taken.
//
// Bus timing. SCLK = clk / (2 * CLOCK_DIV), low when idle:
//
//          | start cond. | master bit | bus park | slave bit |
//   SCLK   _____________/^^^^^\_____/^^^^^\_____/^^^^^\_____
//   SDATA  __/^^^^^^\_____X===========X\\\\\\zzzzzzX==========
//                                                  ^ sampled when SCLK falls
//
// The master changes SDATA together with the SCLK rising edge and the slave
// takes it on the falling edge. Sequence start is SDATA high for one bit
// period and low for one bit period with SCLK low. Every frame ends with an
// odd parity bit. In the bus park cycle the master drives 0 while SCLK is
// high and releases SDATA when SCLK falls. Read data is taken from sdata_i
// on the clk edge that drives SCLK low, so the round trip (sclk_o, slave
// output delay, sdata_i) has to fit in CLOCK_DIV clk periods.
// SDATA of the next sequence rises no earlier than 1.5 bit periods after
// the last SCLK falling edge.
//
// sdata_t = 1 releases the pin. SDATA is released on every bus that is not
// in use and between sequences; each SDATA needs a pull-down or bus keeper
// (RFFE asks the master for one), for example PULLDOWN in the constraints.
//
// Limitations:
//   - Extended Register Write Long / Read Long and the 0001xxxx commands
//     are not parsed.
//   - Reads always run to the end; a parity error does not abort them.
//   - rst during a sequence releases the bus at once and leaves the slave
//     in mid-sequence until the next sequence start.

`default_nettype none
module axis_rffe_smaster #(
    parameter BUS_COUNT = 1,
    parameter BUS_BITS  = (BUS_COUNT == 1) ? 1 : $clog2(BUS_COUNT),
    parameter CLOCK_DIV = 8,                 // clk periods in half an SCLK period
    parameter CLOCK_DIV_BITS = (CLOCK_DIV <= 2) ? 1 : $clog2(CLOCK_DIV),

    parameter ERROR_SET     = 1'b1,
    parameter ERROR_VALUE   = 32'hdeadbeef,

    parameter DATA_WR_COUNT = 4,
    parameter DATA_RD_COUNT = 4,

    parameter NOTIFY_ALL = 1'b0
)(
    input wire clk,
    input wire rst,

    output reg                   sclk_o,
    output reg  [BUS_COUNT-1:0]  sdata_o,
    output reg  [BUS_COUNT-1:0]  sdata_t,
    input wire  [BUS_COUNT-1:0]  sdata_i,

    //
    input wire  [BUS_BITS-1:0]            s_busno,
    input wire  [3:0]                     s_sa,
    input wire  [7:0]                     s_cmd,
    input wire  [DATA_WR_COUNT * 8 - 1:0] s_data,
    input wire                            s_valid,
    output wire                           s_ready,

    output reg  [DATA_RD_COUNT * 8 - 1:0] m_rx_data,
    output reg                            m_rx_valid,
    input wire                            m_rx_ready
);

localparam TX_BITS = 12 + DATA_WR_COUNT * 8;
localparam RX_BITS = DATA_RD_COUNT * 8;

// One state per kind of bit period
localparam [3:0]
    ST_IDLE = 4'd0,   // bus released, waiting for a command
    ST_SSC1 = 4'd1,   // sequence start, SDATA high
    ST_SSC0 = 4'd2,   // sequence start, SDATA low
    ST_TXD  = 4'd3,   // command, address or data bit from the master
    ST_TXP  = 4'd4,   // parity bit from the master
    ST_BPM  = 4'd5,   // bus park by the master
    ST_RXD  = 4'd6,   // data bit from the slave
    ST_RXP  = 4'd7,   // parity bit from the slave
    ST_BPS  = 4'd8,   // bus park by the slave
    ST_END  = 4'd9;   // idle bit period that ends the sequence

reg [3:0] state;

// Command decoder
wire       cmd_ext_wr = (s_cmd[7:4] == 4'b0000);
wire       cmd_ext_rd = (s_cmd[7:4] == 4'b0010);
wire       cmd_reg_wr = (s_cmd[7:5] == 3'b010);
wire       cmd_reg_rd = (s_cmd[7:5] == 3'b011);
wire       cmd_unsup  = (s_cmd[7:4] == 4'b0001) || (s_cmd[7:4] == 4'b0011);

wire [4:0] cmd_wr_frames = cmd_ext_wr               ? s_cmd[3:0] + 5'd2 :
                           cmd_ext_rd || cmd_reg_wr ? 5'd1 : 5'd0;
wire [4:0] cmd_rd_frames = cmd_ext_rd               ? s_cmd[3:0] + 5'd1 :
                           cmd_reg_rd               ? 5'd1 : 5'd0;

// Bit order on the bus is MSB first; reverse so that tx_sr[0] goes first
wire [11:0]        s_frame = { s_sa, s_cmd };
wire [TX_BITS-1:0] s_tx_reverse;
wire [BUS_COUNT-1:0] s_bus_sel;
genvar i, j;
generate
    for (i = 0; i < 12; i = i + 1) begin: g_cmd
        assign s_tx_reverse[11 - i] = s_frame[i];
    end
    for (j = 0; j < DATA_WR_COUNT; j = j + 1) begin: g_byte
        for (i = 0; i < 8; i = i + 1) begin: g_bit
            assign s_tx_reverse[12 + j * 8 + (7 - i)] = s_data[j * 8 + i];
        end
    end
    for (i = 0; i < BUS_COUNT; i = i + 1) begin: g_bus
        assign s_bus_sel[i] = (s_busno == i);
    end
endgenerate

assign s_ready = (state == ST_IDLE) && !m_rx_valid;

// Half bit period timer
reg [CLOCK_DIV_BITS-1:0] div;
reg                      phase;      // 0: first half of the bit period
wire half_end = (div == CLOCK_DIV - 1);
wire slot_mid = half_end && !phase;  // SCLK falls
wire slot_end = half_end && phase;   // next bit period starts

reg [BUS_COUNT-1:0] bus_sel;
reg [TX_BITS-1:0]   tx_sr;
reg [3:0]           bit_cnt;         // bits of the frame still to start
reg [4:0]           wr_left;         // frames still to send
reg [4:0]           rd_left;         // frames still to read
reg                 tx_par;
reg                 notify;

// Bit period that follows the current one
reg [3:0] state_nxt;
always @(*) begin
    case (state)
    ST_SSC1: state_nxt = ST_SSC0;
    ST_SSC0: state_nxt = ST_TXD;
    ST_TXD:  state_nxt = (bit_cnt != 0) ? ST_TXD : ST_TXP;
    ST_TXP:  state_nxt = (wr_left != 0) ? ST_TXD : ST_BPM;
    ST_BPM:  state_nxt = (rd_left != 0) ? ST_RXD : ST_END;
    ST_RXD:  state_nxt = (bit_cnt != 0) ? ST_RXD : ST_RXP;
    ST_RXP:  state_nxt = (rd_left != 0) ? ST_RXD : ST_BPS;
    ST_BPS:  state_nxt = ST_END;
    default: state_nxt = ST_IDLE;
    endcase
end

// Read data: every SDATA is captured once, when SCLK falls, and used one
// clk later
reg [BUS_COUNT-1:0] sdata_s;
reg                 rx_d_stb;
reg                 rx_p_stb;
reg                 rx_par;
reg                 rx_err;
wire                rx_bit = |(sdata_s & bus_sel);

always @(posedge clk) begin
    if (slot_mid) begin
        sdata_s <= sdata_i;
    end
end

always @(posedge clk) begin
    if (rst) begin
        state      <= ST_IDLE;
        sclk_o     <= 1'b0;
        sdata_o    <= {BUS_COUNT{1'b0}};
        sdata_t    <= {BUS_COUNT{1'b1}};
        m_rx_valid <= 1'b0;
        rx_d_stb   <= 1'b0;
        rx_p_stb   <= 1'b0;
        div        <= 0;
        phase      <= 1'b0;
    end else begin

        if (m_rx_valid && m_rx_ready) begin
            m_rx_valid <= 1'b0;
        end

        div <= div + 1'b1;
        if (half_end) begin
            div   <= 0;
            phase <= ~phase;
        end

        rx_d_stb <= slot_mid && (state == ST_RXD);
        rx_p_stb <= slot_mid && (state == ST_RXP);

        if (rx_d_stb) begin
            m_rx_data <= { m_rx_data[RX_BITS-2:0], rx_bit };
            rx_par    <= rx_par ^ rx_bit;
        end
        if (rx_p_stb) begin
            rx_err    <= rx_err || (rx_bit != rx_par);
            rx_par    <= 1'b1;
        end

        if (state == ST_IDLE) begin
            div   <= 0;
            phase <= 1'b0;

            if (s_valid && s_ready) begin
                if (cmd_unsup) begin
                    m_rx_data  <= ERROR_SET ? ERROR_VALUE : 0;
                    m_rx_valid <= NOTIFY_ALL;
                end else begin
                    bus_sel    <= s_bus_sel;
                    tx_sr      <= s_tx_reverse;
                    bit_cnt    <= 4'd12;
                    wr_left    <= cmd_wr_frames;
                    rd_left    <= cmd_rd_frames;
                    notify     <= NOTIFY_ALL || (cmd_rd_frames != 0);
                    tx_par     <= 1'b1;
                    rx_par     <= 1'b1;
                    rx_err     <= 1'b0;
                    m_rx_data  <= 0;

                    sdata_o    <= s_bus_sel;
                    sdata_t    <= ~s_bus_sel;
                    state      <= ST_SSC1;
                end
            end
        end else begin
            if (slot_mid) begin
                sclk_o <= 1'b0;
                if (state == ST_BPM) begin
                    sdata_t <= {BUS_COUNT{1'b1}};
                end
            end

            if (slot_end) begin
                state   <= state_nxt;

                // One more data bit starts; the first one of a frame after
                // the command frame leaves 7
                if (state_nxt == ST_TXD || state_nxt == ST_RXD) begin
                    bit_cnt <= bit_cnt - 1'b1;
                end
                if (state == ST_TXP || state == ST_BPM || state == ST_RXP) begin
                    bit_cnt <= 4'd7;
                end
                if (state == ST_TXP && wr_left != 0) begin
                    wr_left <= wr_left - 1'b1;
                end
                if ((state == ST_BPM || state == ST_RXP) && rd_left != 0) begin
                    rd_left <= rd_left - 1'b1;
                end

                case (state_nxt)
                ST_SSC0: begin
                    sdata_o <= {BUS_COUNT{1'b0}};
                end

                ST_TXD: begin
                    sclk_o  <= 1'b1;
                    sdata_o <= tx_sr[0] ? bus_sel : {BUS_COUNT{1'b0}};
                    tx_sr   <= { 1'b1, tx_sr[TX_BITS-1:1] };
                    tx_par  <= tx_par ^ tx_sr[0];
                end

                ST_TXP: begin
                    sclk_o  <= 1'b1;
                    sdata_o <= tx_par ? bus_sel : {BUS_COUNT{1'b0}};
                    tx_par  <= 1'b1;
                end

                ST_BPM: begin
                    sclk_o  <= 1'b1;
                    sdata_o <= {BUS_COUNT{1'b0}};
                end

                ST_RXD, ST_RXP, ST_BPS: begin
                    sclk_o  <= 1'b1;
                end

                ST_IDLE: begin
                    m_rx_valid <= notify;
                    if (ERROR_SET && rx_err) begin
                        m_rx_data <= ERROR_VALUE;
                    end
                end

                default: ;
                endcase
            end
        end
    end
end

endmodule

`default_nettype wire
