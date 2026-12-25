// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2025-2026 Wavelet Lab
//
// USDR PROJECT
//
// USB OUT endpoint frontend: reads the packets the host sent to the OUT
// endpoint ring buffers of usb2_tran_if (memory-mapped BRAM, mmfifo read
// port) and sends them out as up to 15 AXI-S streams (host -> device); keeps
// the ring accounting in sync with usb2_tran_if over the updfifo / cnffifo
// message queues.
//
// Clock and reset: everything runs on clk; reset is synchronous, active
// high. The endpoint state RAMs (ram_sxp) are not reset: an endpoint ring is
// valid only after its reset message from usb2_tran_if (SET_CONFIGURATION,
// CLEAR_FEATURE(ENDPOINT_HALT)); packet messages must not come before it.
//
// Streams (mn_axis_endpoint_tx_*, shared last / data / keep, one valid /
// ready / busy per stream): OUT endpoint ep feeds stream
// AUX_BUS_EP_TO_IDX[4ep+3:4ep] (AUX_BUS_IDX_TO_EP is the inverse map;
// default EP k+1 -> stream k, EP0 -> 15 = none). One USB packet is one
// frame: 32-bit beats, little endian, keep = 4'hf on every beat except the
// last one (`last`), where keep is 4'h1 / 4'h3 / 4'h7 / 4'hf. A zero length
// packet is dropped (PUSH_ZERO_DP = 0) or sent as one beat with last = 1,
// keep = 4'h0 (PUSH_ZERO_DP = 1; the data of that beat is meaningless).
// A packet is started only for a stream with data in its ring and busy low
// in the cycle it is selected; busy is not looked at after that, the whole
// packet then goes out at the pace of ready. One packet is moved at a
// time. Arbitration between ready streams: RR_PRIO = 0 fixed priority
// (highest index first), RR_PRIO = 1 round robin.
//
// Ring packet (written by usb2_tran_if, read here): a header DW followed by
// the payload DWs, wrapping inside the ring of the endpoint
// (cfg_ep_ramoffset / cfg_ep_fifozsz, in 2^RAM_PARAGRAPH_WIDTH byte units):
//   header byte 2  {setup, 4'b0, len[10:8]}   setup is ignored here
//   header byte 3  len[7:0]       len = payload bytes - 1 (0x7ff: zero length)
//
// Ring read port (mmfifo_*, e.g. alrdwr_to_bram): AXI-S like request
// channel (mmfifo_addr / mmfifo_tag, valid held until ready) and response
// channel (mmfifo_rb_*). Responses must come back in request order with the
// tag of their request (any latency, any number in flight); mmfifo_tag marks
// the read of the last payload DW and becomes m_axis_endpoint_tx_last. The
// header is read first, then the payload DWs are requested back to back,
// ahead of the stream ready; a payload response is accepted only together
// with its stream beat (the header response without one, except a ZLP
// header with PUSH_ZERO_DP = 1).
//
// Messages; lengths in DW, z-format (count - 1), sign extended:
//   updfifo (usb2_tran_if -> here), {len[8:0], ep[4:0]}, OUT endpoints only
//   (ep[4] = 0; usb2_ulpi_usbeps routes IN messages to usb_fe_axis_rx):
//     {len[10:2] of the header, ep}: new packet in the ring (ZLP: 9'h1ff)
//     {2'b10, 7'h7f, ep}: endpoint reset, empty ring at offset 0; taken only
//     between packets
//   cnffifo (here -> usb2_tran_if), {len[8:0], ep[4:0]}:
//     {DW freed - 1 (header included), ep}: packet consumed, sent after its
//     last beat; the next packet starts only once it is accepted
// cfg_ep_* (ep_addr): endpoint configuration ROM lookup (combinational).
//
// Formal verification: sym/usb_fe_axis_tx/formal (SymbiYosys).
//
// TODO / known limitations:
//   - stale cnffifo messages: when usb2_tran_if resets an endpoint, a
//     length message for a packet this frontend read before it saw the
//     reset (pending here or in the clock crossing queue) is added to the
//     fresh ring by usb2_tran_if and the ring accounting of both sides
//     diverges. Needs a handshake (e.g. the frontend echoes the reset and
//     usb2_tran_if drops length messages for the endpoint until the echo).
//     Same for a packet the frontend is still reading: usb2_tran_if may
//     already reuse its ring space, the rest of that packet is then
//     garbage (its framing is kept).
//   - head-of-line blocking: a stream whose ready stays low in the middle
//     of a packet holds the frontend, no other stream is served. With
//     alrdwr_to_bram the held read response also stalls the shared BRAM
//     port, i.e. the usb_fe_axis_rx writes (IN data) too. busy is sampled
//     only when a packet is selected: a consumer must take a whole packet
//     (up to the max packet size) once it drops busy.
//   - a pending reset message waits for the end of the packet in progress
//     and holds the updfifo queue (packet messages of other endpoints
//     behind it) meanwhile. A reset taken in STX_IDLE cancels the packet
//     start selected in the same cycle: back to back reset messages would
//     postpone packet starts (not an issue with usb2_tran_if, which sends
//     them only on SET_CONFIGURATION / CLEAR_FEATURE).
//   - PUSH_ZERO_DP = 0 (default): zero length packets are dropped, the
//     consumer cannot see the end of a transfer that is a multiple of the
//     max packet size.
//   - RR_PRIO = 0 (default): a stream that always has data and is never
//     busy starves the lower index streams.
//   - packet messages for OUT endpoints without a stream (or with a
//     stream index >= AUX_BUS_TX) are counted but never read: that ring
//     fills up and usb2_tran_if NAKs the endpoint.
//   - no halt (functional STALL) of OUT endpoints from the stream side
//     (usb_fe_axis_rx has sn_axis_endpoint_rx_stall for IN endpoints).
//   - cfg_ep_size is not used (the packet length comes from the header).
//   - DATA_WIDTH other than 32 is not supported (header byte lanes fixed).
//   - EP0 / MCU control path not implemented (OUT bulk endpoints only;
//     the setup flag of the header is ignored).
//
`default_nettype none
module usb_fe_axis_tx #(
    parameter ULTRA_SCALE = 1,
    parameter RAM_WIDTH = 12,
    parameter RAM_FIFO_ALIGH = 2,
    parameter DATA_WIDTH = 32,
    parameter EP_WIDTH = 5,
    parameter MAX_EPSZ_WIDTH = 11,
    parameter AUX_BUS_TX = 1,
    parameter RAM_PARAGRAPH_WIDTH = 6,
    // A zero length packet from the host: PUSH_ZERO_DP = 1 sends it as one
    // beat with last = 1, keep = 0 (no bytes); PUSH_ZERO_DP = 0 drops it
    parameter PUSH_ZERO_DP = 0,
    // Stream arbitration: 0 = fixed priority, the highest index first (a
    // stream that always has data and is never busy starves the lower ones);
    // 1 = round robin
    parameter RR_PRIO = 0,
    parameter [63:0] AUX_BUS_IDX_TO_EP = 64'h0_f_e_d_c_b_a_9_8_7_6_5_4_3_2_1,
    parameter [63:0] AUX_BUS_EP_TO_IDX = 64'he_d_c_b_a_9_8_7_6_5_4_3_2_1_0_f
) (
    input wire     clk,
    input wire     reset,

    output wire [RAM_WIDTH-1:RAM_FIFO_ALIGH] mmfifo_addr,
    output wire                           mmfifo_valid,
    output wire                           mmfifo_tag,
    input wire                            mmfifo_ready,

    output wire                  mmfifo_rb_ready,
    input wire                   mmfifo_rb_valid,
    input wire [DATA_WIDTH-1:0]  mmfifo_rb_data,
    input wire                   mmfifo_rb_tag,

    // usb2_tran_if -> frontend messages: {len[8:0], ep[4:0]} (see above)
    input wire                                                     updfifo_valid,
    input wire [EP_WIDTH + MAX_EPSZ_WIDTH - RAM_FIFO_ALIGH - 1:0]  updfifo_data,
    output wire                                                    updfifo_ready,

    // frontend -> usb2_tran_if messages: {DW freed - 1, ep[4:0]}
    output reg                                                     cnffifo_valid,
    output wire [EP_WIDTH + MAX_EPSZ_WIDTH - RAM_FIFO_ALIGH - 1:0]  cnffifo_data,
    input wire                                                     cnffifo_ready,

    // endpoint configuration of ep_addr ({dir = 0, ep[3:0]})
    output wire [EP_WIDTH - 1:0]              ep_addr,
    input wire [RAM_WIDTH-1:RAM_PARAGRAPH_WIDTH]  cfg_ep_ramoffset,   // ring offset, paragraphs
    input wire [RAM_WIDTH-2:RAM_PARAGRAPH_WIDTH]  cfg_ep_fifozsz,     // ring size - 1, paragraphs
    input wire  [MAX_EPSZ_WIDTH-1:RAM_FIFO_ALIGH]  cfg_ep_size,   // max packet DW - 1 (unused)

    // AXI-S master per stream (last / data / keep shared)
    input wire  [AUX_BUS_TX-1:0]              mn_axis_endpoint_tx_busy,  // do not start a packet
    output wire [AUX_BUS_TX-1:0]              mn_axis_endpoint_tx_valid,
    input wire  [AUX_BUS_TX-1:0]              mn_axis_endpoint_tx_ready,
    output wire                               m_axis_endpoint_tx_last,
    output wire [DATA_WIDTH-1:0]              m_axis_endpoint_tx_data,
    output wire [4-1:0]                       m_axis_endpoint_tx_keep
);

localparam MAX_ENDPOINT_SZ_WIDTH = MAX_EPSZ_WIDTH - 1;
localparam EP_UPD_WIDTH = EP_WIDTH + MAX_EPSZ_WIDTH - RAM_FIFO_ALIGH;

wire [EP_WIDTH - 1:0]                    updfifo_ep     = updfifo_data[EP_WIDTH - 1:0];
wire [MAX_EPSZ_WIDTH - 1:RAM_FIFO_ALIGH] updfifo_length = updfifo_data[EP_UPD_WIDTH - 1:EP_WIDTH];
wire                                     updfifo_reset_fifo = (updfifo_data[EP_UPD_WIDTH - 1: EP_UPD_WIDTH - 2] == 2'b10);


wire [RAM_WIDTH - 1 : RAM_FIFO_ALIGH]    ep_sta_length;
reg [MAX_EPSZ_WIDTH - 1:RAM_FIFO_ALIGH]  transferred;     // payload DW read = DW freed - 1
reg                                      transferred_upd;

// ep_fifo_stat: DW queued in the ring by usb2_tran_if and not read yet, in
// z-format (count - 1, all ones = empty). A packet message adds payload DW +
// header = updfifo_length + 2. updfifo_length is z-format too: a zero length
// packet has 9'h1ff (-1) and adds just its header. A signed value is sign
// extended (or truncated) to the width of the wire it is assigned to.
wire [RAM_WIDTH - 1:RAM_FIFO_ALIGH] updfifo_length_sx = $signed(updfifo_length);

// after a packet: header + transferred payload DW read; negative: ring empty
wire  [RAM_WIDTH:RAM_FIFO_ALIGH] updated_len_trans      = {1'b0, ep_sta_length } - {2'b0, transferred } - 1'b1;
wire                             updated_len_trans_zero = updated_len_trans[RAM_WIDTH];

wire [RAM_WIDTH - 1:RAM_FIFO_ALIGH] ep_stat_idata =
    (updfifo_valid && updfifo_ready && updfifo_reset_fifo) ? {(RAM_WIDTH - RAM_FIFO_ALIGH){1'b1}} :
    (updfifo_valid && updfifo_ready)                       ? ep_sta_length + updfifo_length_sx + 2'b10 :
                                                             updated_len_trans[RAM_WIDTH - 1:RAM_FIFO_ALIGH];


reg  [EP_WIDTH - 1:0] tx_active_ep;
localparam [1:0]
    STX_IDLE     = 0,
    STX_LENGTH   = 1,
    STX_DATA     = 3,
    STX_LEN_DATA = 2;

reg [1:0]             stx_state;
wire [EP_WIDTH - 1:0] ep_stat_addr = (transferred_upd) ? tx_active_ep : updfifo_ep;
// An endpoint reset message re-targets the ep_off_stat port (read pointer) to
// updfifo_ep and restarts the state machine: take it only between packets
assign updfifo_ready = !transferred_upd && !(updfifo_reset_fifo && stx_state != STX_IDLE);

// Available fifo length
ram_sxp #(
    .DATA_WIDTH(RAM_WIDTH - RAM_FIFO_ALIGH),
    .ADDR_WIDTH(5),
    .ULTRA_SCALE(ULTRA_SCALE),
    .MODE_SDP(1)
) ep_fifo_stat (
  .wclk(clk),
  .we(transferred_upd || updfifo_valid && updfifo_ready),
  .waddr(ep_stat_addr),
  .wdata(ep_stat_idata),
  .raddr(ep_stat_addr),
  .rdata(ep_sta_length)
);

// EP current FIFO pointer
wire [RAM_WIDTH-2:RAM_FIFO_ALIGH]  ep_sta_offptr;
wire [RAM_WIDTH-2:RAM_FIFO_ALIGH]  ep_cur_offptr = ep_sta_offptr;
wire                               ep_cur_strobe_we;

localparam STUB_WIDTH = RAM_PARAGRAPH_WIDTH - RAM_FIFO_ALIGH;
wire  [RAM_WIDTH-1:RAM_FIFO_ALIGH]       ep_rampos     = {cfg_ep_ramoffset, {(STUB_WIDTH){1'b0}}} + {1'b0, ep_sta_offptr};
wire  [RAM_WIDTH-2:RAM_FIFO_ALIGH]       ep_nxt_offptr = (ep_cur_offptr == {cfg_ep_fifozsz, {STUB_WIDTH{1'b1}}}) ? 0 : ep_cur_offptr + 1'b1;
wire  [RAM_WIDTH-1:RAM_FIFO_ALIGH]       ep_nxtaddr    = {cfg_ep_ramoffset, {(STUB_WIDTH){1'b0}}} + {1'b0, ep_nxt_offptr};

wire [EP_WIDTH - 1:0] ep_stat_addr2 = (updfifo_valid && updfifo_ready && updfifo_reset_fifo) ? updfifo_ep : tx_active_ep;

ram_sxp #(
    .DATA_WIDTH(RAM_WIDTH - RAM_FIFO_ALIGH - 1),
    .ADDR_WIDTH(5),
    .ULTRA_SCALE(ULTRA_SCALE),
    .MODE_SDP(1)
) ep_off_stat (
  .wclk(clk),
  .we(ep_cur_strobe_we || updfifo_valid && updfifo_ready && updfifo_reset_fifo),
  .waddr(ep_stat_addr2),
  .wdata((updfifo_valid && updfifo_ready && updfifo_reset_fifo) ? 1'b0 : ep_nxt_offptr),
  .raddr(ep_stat_addr2),
  .rdata(ep_sta_offptr)
);

reg [AUX_BUS_TX-1:0] tx_fifo_avil; //at least some data is avilable in this FIFO
//

reg [MAX_EPSZ_WIDTH-1:0]        stx_length;

wire       idx_selected_valid;
wire [3:0] idx_selected;

wire [3:0] cnv_ep_to_idx = {
    AUX_BUS_EP_TO_IDX[4 * updfifo_ep[3:0] + 3],
    AUX_BUS_EP_TO_IDX[4 * updfifo_ep[3:0] + 2],
    AUX_BUS_EP_TO_IDX[4 * updfifo_ep[3:0] + 1],
    AUX_BUS_EP_TO_IDX[4 * updfifo_ep[3:0] + 0] };
wire [3:0] cnv_idx_to_ep = {
    AUX_BUS_IDX_TO_EP[4 * idx_selected + 3],
    AUX_BUS_IDX_TO_EP[4 * idx_selected + 2],
    AUX_BUS_IDX_TO_EP[4 * idx_selected + 1],
    AUX_BUS_IDX_TO_EP[4 * idx_selected + 0] };

wire [AUX_BUS_TX-1:0] valid_msk =  tx_fifo_avil & ~mn_axis_endpoint_tx_busy;
wire [15:0]           valid_msk_ext = valid_msk;
reg [3:0] idx_selected_latch;

// Round robin (RR_PRIO = 1): the first requesting index after the last served
// one, so a stream that always has data cannot starve the others
function [4:0] rr_pick(input [15:0] req, input [3:0] last);
    integer n;
    reg [15:0] above;
    begin
        above   = req & (16'hfffe << last);
        rr_pick = 5'h00;
        for (n = 15; n >= 0; n = n - 1)
            if (req[n])   rr_pick = {1'b1, n[3:0]};
        for (n = 15; n >= 0; n = n - 1)
            if (above[n]) rr_pick = {1'b1, n[3:0]};
    end
endfunction

wire [4:0] fixed_pick =
    (valid_msk_ext[15] ? 5'h1f : valid_msk_ext[14] ? 5'h1e : valid_msk_ext[13] ? 5'h1d : valid_msk_ext[12] ? 5'h1c :
     valid_msk_ext[11] ? 5'h1b : valid_msk_ext[10] ? 5'h1a : valid_msk_ext[9]  ? 5'h19 : valid_msk_ext[8]  ? 5'h18 :
     valid_msk_ext[7]  ? 5'h17 : valid_msk_ext[6]  ? 5'h16 : valid_msk_ext[5]  ? 5'h15 : valid_msk_ext[4]  ? 5'h14 :
     valid_msk_ext[3]  ? 5'h13 : valid_msk_ext[2]  ? 5'h12 : valid_msk_ext[1]  ? 5'h11 : valid_msk_ext[0]  ? 5'h10 : 5'h00);

assign {idx_selected_valid, idx_selected} = (RR_PRIO) ? rr_pick(valid_msk_ext, idx_selected_latch) : fixed_pick;

wire [MAX_EPSZ_WIDTH-1:RAM_FIFO_ALIGH] stx_length_nxt = stx_length[MAX_EPSZ_WIDTH-1:RAM_FIFO_ALIGH] - 1'b1;

reg mmfifo_req_nstop;

assign mmfifo_addr = ep_rampos;
assign mmfifo_tag  = stx_length_nxt[MAX_EPSZ_WIDTH-1];
assign mmfifo_valid = (stx_state == STX_LENGTH) || (stx_state == STX_DATA && mmfifo_req_nstop );

wire [MAX_EPSZ_WIDTH-1:0] len_pkt_ondata      = { mmfifo_rb_data[MAX_EPSZ_WIDTH-8-1+16:16], mmfifo_rb_data[31:24] };
wire                      len_pkt_ondata_zero = len_pkt_ondata[MAX_EPSZ_WIDTH-1];
// header of a zero length packet sent out as an empty last beat
wire                      zlp_push            = PUSH_ZERO_DP && (stx_state == STX_LEN_DATA) && len_pkt_ondata_zero;

assign mmfifo_rb_ready  = (stx_state == STX_LEN_DATA && !zlp_push) ||
                          (stx_state == STX_DATA || zlp_push) && mn_axis_endpoint_tx_ready[idx_selected_latch];

assign mn_axis_endpoint_tx_valid = ((stx_state == STX_DATA || zlp_push) && mmfifo_rb_valid) << idx_selected_latch;
assign m_axis_endpoint_tx_data  = mmfifo_rb_data;
assign m_axis_endpoint_tx_last  = mmfifo_rb_tag || zlp_push;
assign m_axis_endpoint_tx_keep  = (zlp_push)                 ? 4'b0000 :
                                  (!mmfifo_rb_tag)           ? 4'b1111 :
                                  (stx_length[1:0] == 2'b11) ? 4'b1111 :
                                  (stx_length[1:0] == 2'b10) ? 4'b0111 :
                                  (stx_length[1:0] == 2'b01) ? 4'b0011 : 4'b0001;

// the read pointer advances with every accepted read (header and payload)
assign ep_cur_strobe_we = mmfifo_valid && mmfifo_ready;

assign cnffifo_data[EP_WIDTH + MAX_EPSZ_WIDTH - RAM_FIFO_ALIGH - 1:EP_WIDTH] = transferred;
assign cnffifo_data[EP_WIDTH - 1:0]                                          = tx_active_ep;
assign ep_addr                                                               = tx_active_ep;
// TX part
always @(posedge clk) begin
    if (reset) begin
        tx_fifo_avil       <= 1'b0;
        mmfifo_req_nstop   <= 1'b0;
        cnffifo_valid      <= 1'b0;
        transferred_upd    <= 1'b0;

        idx_selected_latch <= 0;
        //tx_active_ep_valid <= 1'b0;
        stx_state          <= STX_IDLE;
    end else begin
        transferred_upd    <= 1'b0;

        if (cnffifo_valid && cnffifo_ready) begin
            cnffifo_valid                    <= 1'b0;
        end

        if (transferred_upd) begin
            tx_fifo_avil[idx_selected_latch] <= !updated_len_trans_zero;
        end else if (updfifo_valid && updfifo_ready && !updfifo_reset_fifo) begin
            tx_fifo_avil[cnv_ep_to_idx]      <= 1'b1;
        end

        case (stx_state)
        STX_IDLE: begin
            mmfifo_req_nstop <= 1'b0;

            if (idx_selected_valid && (!cnffifo_valid || cnffifo_ready) && !transferred_upd) begin
                tx_active_ep       <= { 1'b0, cnv_idx_to_ep };
                idx_selected_latch <= idx_selected;
                stx_state          <= STX_LENGTH;
                mmfifo_req_nstop   <= 1'b1;
                // make simulation clear, but TAG is ignored on first beat
                // stx_length         <= 1 << RAM_FIFO_ALIGH; // Need mmfifo_tag == 1'b0;
            end
        end

        STX_LENGTH: begin
            if (mmfifo_ready) begin
                mmfifo_req_nstop <= 1'b0;
                stx_state        <= STX_LEN_DATA;
                transferred      <= 0;
            end
        end

        STX_LEN_DATA: begin
            if (mmfifo_rb_valid && mmfifo_rb_ready) begin
                stx_length <= len_pkt_ondata;
                if (len_pkt_ondata_zero) begin
                    //Zero data packet
                    stx_state       <= STX_IDLE;
                    transferred_upd <= 1'b1;
                    cnffifo_valid   <= 1'b1;
                end else begin
                    stx_state        <= STX_DATA;
                    mmfifo_req_nstop <= 1'b1;
                end
            end
        end

        STX_DATA: begin
            if (mmfifo_valid && mmfifo_ready) begin
                stx_length[MAX_EPSZ_WIDTH-1:RAM_FIFO_ALIGH] <= stx_length_nxt;
                mmfifo_req_nstop                            <= mmfifo_req_nstop && ~mmfifo_tag;
                transferred                                 <= transferred + 1'b1;
            end

            if (mmfifo_rb_tag && mmfifo_rb_valid && mmfifo_rb_ready) begin
                stx_state                        <= STX_IDLE;
                transferred_upd                  <= 1'b1;
                cnffifo_valid                    <= 1'b1;
            end
        end

        endcase

        // endpoint reset (taken in STX_IDLE only): cancels a packet start
        // selected in the same cycle, its ep_off_stat port is busy
        if (updfifo_valid && updfifo_ready && updfifo_reset_fifo) begin
            tx_fifo_avil[cnv_ep_to_idx] <= 1'b0;
            stx_state                   <= STX_IDLE;
        end
    end
end



endmodule

`default_nettype wire
