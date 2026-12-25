`default_nettype none
module usbeps_tx_deframer #(
    parameter DATA_BITS           = 3,
    parameter _DATA_BYTES         = 1 << DATA_BITS,
    parameter TX_TIMESTAMP_BITS   = 49,
    parameter TX_RAM_ADDR_WIDTH   = 17,
    parameter TX_SAMPLES_WIDTH    = TX_RAM_ADDR_WIDTH - 1,
    parameter RAM_CHECK_BIT       = 8,
    parameter [0:0] TX_EX_CORE    = 1'b0,
    parameter TX_FE_DESCR_WIDTH   = TX_TIMESTAMP_BITS + TX_SAMPLES_WIDTH + (TX_RAM_ADDR_WIDTH - DATA_BITS) + 2 * TX_EX_CORE
) (
    input wire clk,
    input wire rst,

    output reg                        s_axis_endpoint_tx_busy, //(busy flag -- do not try to push data)
    input wire                        s_axis_endpoint_tx_valid,
    output wire                       s_axis_endpoint_tx_ready,
    input wire                        s_axis_endpoint_tx_last,
    input wire [32-1:0]               s_axis_endpoint_tx_data,
    input wire [4-1:0]                s_axis_endpoint_tx_keep,

    output reg                             mem_tvalid,
    input wire                             mem_tready,
    output wire [TX_RAM_ADDR_WIDTH-1:DATA_BITS] mem_taddr,
    output reg [_DATA_BYTES*8-1:0]         mem_tdata,
    output wire     [_DATA_BYTES-1:0]      mem_tkeep,

    output wire [TX_FE_DESCR_WIDTH-1:0]    usbs_burst_data,
    output reg                             usbs_burst_valid,
    input wire                             usbs_burst_ready,
    input wire                             usbs_burst_busy,

    input wire [TX_RAM_ADDR_WIDTH:RAM_CHECK_BIT] out_rd_addr,
    input wire [TX_TIMESTAMP_BITS-1:0]      out_rd_time,

    output wire [31:0]                     stat_drop_tsd_last,
    output wire [63:0]                     stat,
    output wire                            fifo_full,
    input wire                             fetx_mode_format
);

/*
16 bytes packet header (OLD / NEW format ABI compatible)

DW0: [31:0]  timestamp[31:0]
DW1: [31]    discad_timestamp_flag
     [30:16] samples_in_packet       -- up to 32k samples
     [15:0]  timestamp[47:32]
DW2: 00000000 or { raw_bytes[16:0] |  timestamp[62:48] }
DW3: 00000000

DW4-N IQ 16 bit


- 63                            0 -
-----------------------------------
-  bq   -   bi   -  aq   -   ai   -
-----------------------------------s
*/

assign mem_tkeep = {_DATA_BYTES{1'b1}};

reg [TX_RAM_ADDR_WIDTH:DATA_BITS]  bytes;

reg [14:0]                         samples;      // individual samples
reg [14:0]                         wrpktsamples; //

reg [16:0]                         raw_bytes;    // Bytes in burst (up to 128Kb)

reg [TX_TIMESTAMP_BITS-1:0]        timestamp;
reg                                nots;

reg [TX_RAM_ADDR_WIDTH:DATA_BITS]  burst_ramadd;
reg [TX_RAM_ADDR_WIDTH:DATA_BITS]  ramadd;
assign                             mem_taddr = ramadd[TX_RAM_ADDR_WIDTH-1:DATA_BITS];

// Supported memory bus widths: DATA_BITS = 3 (64b), 4 (128b), 5 (256b).
// Payload states ST_PACKET_L .. ST_PACKET_LAST each capture one 32-bit DW of a memory word,
// state register is widened to 4 bits only for 256b bus (8 DWs per word).
localparam ST_BITS   = (DATA_BITS > 4) ? 4 : 3;
localparam PKT_DWS   = 1 << (DATA_BITS - 2);     // 32-bit DWs per memory word

localparam [ST_BITS-1:0]
    ST_IDLE        = 0,
    ST_HEADER_DW1  = 1,
    ST_HEADER_DW2  = 2,
    ST_HEADER_DW3  = 3,
    ST_PACKET_L    = 4,
    ST_PACKET_LAST = 4 + PKT_DWS - 1;

reg [ST_BITS-1:0]   state;
wire                st_packet = (state >= ST_PACKET_L);
wire [DATA_BITS-3:0] pkt_dw   = state - ST_PACKET_L; // DW index inside memory word
wire [3:0]          stat_state = state;

localparam FE_BYTES_OFF   = 0;
localparam FE_SAMPLES_OFF = FE_BYTES_OFF    + (TX_RAM_ADDR_WIDTH - DATA_BITS);
localparam FE_TS_OFF      = FE_SAMPLES_OFF  + TX_SAMPLES_WIDTH;



//    { current_burst_ts, cplbuf_bytes[SAMPLES_WIDTH-1:0], current_burst_addr, current_discarded_burst } :

assign s_axis_endpoint_tx_ready =
    (state == ST_IDLE)     ? (!usbs_burst_valid || usbs_burst_ready) :
    (state == ST_PACKET_L) ? (!mem_tvalid || mem_tready) : 1'b1;

//512b is a minimum FIFO space to clear busy flag
localparam EP_SIZE = 1 + (512 / (1 << RAM_CHECK_BIT)); // 128 * 4
wire [TX_RAM_ADDR_WIDTH:RAM_CHECK_BIT] fifo_remaining =
    {(TX_RAM_ADDR_WIDTH - RAM_CHECK_BIT){1'b1}} - EP_SIZE + out_rd_addr - ramadd[TX_RAM_ADDR_WIDTH:RAM_CHECK_BIT] - 1'b1;
assign fifo_full = fifo_remaining[TX_RAM_ADDR_WIDTH];

wire [TX_TIMESTAMP_BITS:0] packet_late_bits = timestamp - out_rd_time;
wire                       packet_late      = packet_late_bits[TX_TIMESTAMP_BITS];
reg              drop_packet;
reg [15:0]       dropped;
reg [31:0]       drop_late;
reg [15:0]       pkt_pshd;

assign stat_drop_tsd_last = drop_late;
assign stat[15:0]   = { fifo_remaining[TX_RAM_ADDR_WIDTH:8], fetx_mode_format, usbs_burst_busy,     drop_packet, stat_state[2:0] };
assign stat[31:16]  = dropped;
assign stat[47:32]  = pkt_pshd;
assign stat[48]     = stat_state[3];
assign stat[62:49]  = 0;
assign stat[63]     = fifo_full;

// s_axis_endpoint_tx_last indicates Endpoint transfers. Actual data ranges can be anything, especially when mutilple
// blocks combined together

// In format mode a sample spans two DWs: count on odd DW (ST_PACKET_L is even)
wire samples_strobe = TX_EX_CORE || !fetx_mode_format || (st_packet && state[0]);

generate

if (TX_EX_CORE) begin
    assign usbs_burst_data[0]                                                                                            = 1'b0;
    assign usbs_burst_data[TX_RAM_ADDR_WIDTH - DATA_BITS + 1:1]                                                          = burst_ramadd;
    assign usbs_burst_data[TX_SAMPLES_WIDTH - 1 + TX_RAM_ADDR_WIDTH - DATA_BITS + 2 : TX_RAM_ADDR_WIDTH - DATA_BITS + 2] = raw_bytes;
    assign usbs_burst_data[TX_FE_DESCR_WIDTH - 1 :TX_SAMPLES_WIDTH + TX_RAM_ADDR_WIDTH - DATA_BITS + 2]                  = timestamp;
end else begin
    assign usbs_burst_data[FE_SAMPLES_OFF - 1:FE_BYTES_OFF]             = bytes;
    assign usbs_burst_data[FE_TS_OFF-1:FE_SAMPLES_OFF]                  = samples;
    assign usbs_burst_data[FE_TS_OFF + TX_TIMESTAMP_BITS - 2:FE_TS_OFF] = timestamp[TX_TIMESTAMP_BITS - 2:0];
    assign usbs_burst_data[FE_TS_OFF + TX_TIMESTAMP_BITS - 1]           = nots;
end

always @(posedge clk) begin
    if (rst) begin
        state                   <= ST_IDLE;
        mem_tvalid              <= 1'b0;
        ramadd                  <= 0;
        //burst_ramadd            <= 0;
        usbs_burst_valid        <= 1'b0;
        s_axis_endpoint_tx_busy <= 1'b0; // Clear FIFO in reset
        dropped                 <= 0;
        drop_packet             <= 1'b0;
        drop_late               <= 0;
        bytes                   <= 0;
        pkt_pshd                <= 0;
    end else begin

        if (mem_tvalid && mem_tready) begin
            mem_tvalid <= 1'b0;
            ramadd     <= ramadd + 1'b1;
        end

        if (usbs_burst_valid && usbs_burst_ready) begin
            usbs_burst_valid <= 1'b0;
        end

        if (mem_tvalid) begin
            s_axis_endpoint_tx_busy <= 1'b1;
        end else begin
            s_axis_endpoint_tx_busy <= /* (mode_repeat) ? 1'b0 : */ (usbs_burst_busy || fifo_full);
        end

        if (s_axis_endpoint_tx_valid && s_axis_endpoint_tx_ready) begin
            case (state)

            ST_IDLE: begin
                wrpktsamples    <= 0;
                bytes           <= ~0;

                // Zero-extend: in non-EX mode bits [TX_TIMESTAMP_BITS-1:48] are never written by the header,
                // but feed packet_late (TX_EX_CORE overwrites them in ST_HEADER_DW2)
                timestamp       <= s_axis_endpoint_tx_data;

                state           <= state + 1'b1;
            end

            ST_HEADER_DW1: begin
                nots             <= s_axis_endpoint_tx_data[31];
                samples[14:0]    <= s_axis_endpoint_tx_data[30:16];
                timestamp[47:32] <= s_axis_endpoint_tx_data[15:0];

                state            <= state + 1'b1;
            end

            ST_HEADER_DW2: begin
                if (TX_EX_CORE) begin
                    raw_bytes                         <= s_axis_endpoint_tx_data[31:15];
                    timestamp[TX_TIMESTAMP_BITS-1:48] <= { nots, s_axis_endpoint_tx_data[14:0] };
                end
                
                state                             <= state + 1'b1;
            end

            ST_HEADER_DW3: begin
                state            <= state + 1'b1;

                burst_ramadd     <= ramadd;
                
                if ((packet_late /* || sig_realign*/) && !nots) begin
                    dropped          <= dropped + 1'b1;
                    drop_packet      <= 1'b1;
                    drop_late        <= packet_late_bits;
                end else begin
                    drop_packet      <= 1'b0;
                end
            end

            default: mem_tdata[32 * pkt_dw +: 32] <= s_axis_endpoint_tx_data; // ST_PACKET_L .. ST_PACKET_LAST

            endcase

            if (st_packet) begin

                mem_tvalid       <= 1'b0;
                if (samples_strobe) begin
                    wrpktsamples <= wrpktsamples + 1'b1;
                end
                state            <= state + 1'b1;

                s_axis_endpoint_tx_busy <= 1'b1;

                if (state == ST_PACKET_L) begin
                    bytes      <= bytes + 1'b1;
                end

                if (state == ST_PACKET_LAST) begin
                    state            <= ST_PACKET_L;
                    mem_tvalid       <= !drop_packet;
                end

                if (TX_EX_CORE ? (raw_bytes[16:2] == wrpktsamples) : (samples == wrpktsamples && samples_strobe)) begin
                    mem_tvalid       <= !drop_packet;

                    state            <= ST_IDLE;
                    usbs_burst_valid <= !drop_packet;
                    if (!drop_packet) begin
                        pkt_pshd <= pkt_pshd + 1'b1;
                    end
                end
            end
        end

    end
end
endgenerate

endmodule

`default_nettype wire
