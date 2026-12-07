// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// Event notification writer. Each event from s_evd_* is written as a 16-byte
// record into a ring in host memory with a PCIe Memory Write
// (al_ram_to_pcie_memwr), then an interrupt may be raised on m_int_*.
//
// There are 2^BUCKET_BITS rings (buckets). Each ring is one 4 KiB host page
// of 256 records. All s_* and m_* ports are AXI-Stream style.
//
// Configuration (s_cfg_*): [31:12] page address, [BUCKET_BITS-1:0] bucket.
// It also resets the bucket's write pointer to 0. Accepted only while no
// event word is presented (s_cfg_ready = !s_evd_valid).
//
// Ack (s_ack_*): [16 +: BUCKET_BITS] bucket, [9:1] ack pointer AP (9 bits,
// wraps at 512): the host has consumed all records with index < AP. Record
// k (counted from 0 since configuration) goes to slot k mod 256 and is only
// written when k - AP < 256, so an unread record is never overwritten. The
// host does not have to ack every record, but the ring stalls once 256
// records are unread.
//
// Event (s_evd_*): a header word, then data words, s_evd_last on the last.
//   header [31:16] seqno, [15:12] eventsz, [11:6] aux, [5:0] eventno
//   aux    [BUCKET_BITS-1:0] bucket, then INT_NUM_BITS interrupt number
//          (all ones: no interrupt)
// The record is the first 4 words of the event. Bit 31 of its DW0 is
// replaced by the ring phase (bit 8 of k), so the host can tell new
// records from old ones. Record DWs the event does not fill are 0, words
// after the 4th are dropped. On the 7-Series 64-bit bus a record with
// eventsz == 0 is sent as one beat (DW0, DW1 only), else as two beats.
// eventsz only selects the record size.
//
// LONG_EVENTS = 0 (default): every event must fit its record (at most 4
// words; on 7-Series at most 2 when eventsz == 0). A longer event is not
// allowed, it corrupts the following records. LONG_EVENTS = 1 adds the logic
// to accept events of any length; words that do not fit the record are
// dropped.
//
// Interrupt (m_int_*): the event's interrupt number, in event order, once
// the whole record has been taken by memwr (its confirmation): the TLP
// header is out, and on US+ the last beat is in the TX register. On
// 7-Series the 1-DW tail beat of the 3DW MemWr follows one beat later.
//
// TLP: 7-Series (ULTRA_SCALE = 0, DATA_BITS = 3) 3DW MemWr on the 64-bit TX
// interface. UltraScale+ RQ, address-aligned mode: 128-bit (DATA_BITS = 4)
// descriptor beat + one payload beat. 256-bit (DATA_BITS = 5): the TLP is
// built at 128 bits, then
//   RQ256_ALIGN = 0  passed as is in the low half (upper half and tkeep[7:4]
//                    0, tuser as for 128-bit). The upper module places it in
//                    the 256-bit word (as FULLY_COMPATIBLE_256 in
//                    usdr_app_generic_us does).
//   RQ256_ALIGN = 1  placed here: descriptor in the low half, record in both
//                    halves of the payload beat, tuser addr_offset =
//                    4 * addr[4] picks the half and tkeep ends at the
//                    record's last DW.
//
// Formal verification (7-Series 64, US+ 128/256): sym/pcie_notification_gen_us/formal.
//
`default_nettype none
module pcie_notification_gen_us #(
    parameter EVENT_WIDTH = 32,
    parameter INT_NUM_BITS = 2,
    parameter ORIG_NUM_BITS = INT_NUM_BITS,
    parameter BUCKET_BITS = 1,
    parameter DATA_BITS = 4, // 3 - 64 bit, 4 - 128 bit, 5 - 256 bit 
    parameter DATA_WIDTH_ = 8 << DATA_BITS,
    parameter ULTRA_SCALE = 0,
    parameter KEEP_WIDTH_ = DATA_WIDTH_/32,
    parameter USER_WIDTH_ = ULTRA_SCALE ? 62 : 1,
    parameter EN64BIT = 0, // for 7-Series
    parameter LONG_EVENTS = 0, // 1: accept events longer than the record (extra words dropped)
    parameter RQ256_ALIGN = 0  // DATA_BITS = 5: 0 TLP in the low 128 bits, 1 placed in the 256-bit word
)(
    input wire clk,
    input wire rst,

    input wire [1:0]                cfg_pcie_attr,
    input wire [15:0]               cfg_pcie_reqid,
    input wire [5:0]                pcie7s_tx_buf_av,
    input wire                      pcieus_tx_busy,

    // PCIe TLP
    input wire                      m_axis_tx_tready,
    output wire [DATA_WIDTH_-1:0]   m_axis_tx_tdata,
    output wire [KEEP_WIDTH_-1:0]   m_axis_tx_tkeep,
    output wire                     m_axis_tx_tlast,
    output wire                     m_axis_tx_tvalid,
    output wire [USER_WIDTH_-1:0]   m_axis_tx_tuser,

    // Interrupt logic generator
    output wire [INT_NUM_BITS - 1:0] m_int_data,
    output wire                     m_int_valid,
    input wire                      m_int_ready,

    // Configuration channel
    input wire [31:0]               s_cfg_data,
    input wire                      s_cfg_valid,
    output wire                     s_cfg_ready,

    // ACK channel
    input wire [31:0]               s_ack_data,
    input wire                      s_ack_valid,
    output wire                     s_ack_ready,

    // Event nfo
    input wire [EVENT_WIDTH - 1:0]  s_evd_data,
    input wire                      s_evd_valid,
    input wire                      s_evd_last,
    output wire                     s_evd_ready
);
// The record path and memwr run at 64 (7-Series) or 128 bits. A 256-bit RQ
// gets the 128-bit TLP widened at the output.
localparam CORE_BITS  = (DATA_BITS > 4) ? 4 : DATA_BITS;
localparam CORE_WIDTH = 8 << CORE_BITS;
localparam CORE_KEEP  = CORE_WIDTH / 32;

// All records aligned to 128bit
wire [31:2]         bus_addr;

wire  cfg_addr_we    = s_cfg_valid && s_cfg_ready;
wire  bus_ready;
wire  bus_valid;
wire  update_addr_we = bus_valid && bus_ready;
wire  req_valid_asel = s_evd_valid;
 
wire [BUCKET_BITS - 1:0]   evd_bucket_no      = s_evd_data[BUCKET_BITS - 1 + 6:6];
assign s_cfg_ready = !s_evd_valid;

//TODO: optional bucket size, now it's fixed to 4KiB
//TODO: 64bit addr 
ram_sxp #(.DATA_WIDTH(20), .ADDR_WIDTH(BUCKET_BITS), .ULTRA_SCALE(ULTRA_SCALE), .MODE_SDP(1'b0)) dmacfg_c (
    .wclk(clk),
    .we(cfg_addr_we),
    .waddr(req_valid_asel ? evd_bucket_no : s_cfg_data[BUCKET_BITS-1:0]),
    .wdata(s_cfg_data[31:12]),
    .raddr(),
    .rdata(bus_addr[31:12])
);

localparam ADDR_WIDTH = 12;
wire [ADDR_WIDTH:4] stored_addr;
wire [ADDR_WIDTH:4] upd_addr = req_valid_asel ? stored_addr + 1'b1 : 0;

ram_sxp #(.DATA_WIDTH(ADDR_WIDTH + 1 - 4), .ADDR_WIDTH(BUCKET_BITS), .ULTRA_SCALE(ULTRA_SCALE), .MODE_SDP(1'b0)) dmacfg_w (
    .wclk(clk),
    .we(cfg_addr_we || update_addr_we),
    .waddr(req_valid_asel ? evd_bucket_no : s_cfg_data[BUCKET_BITS-1:0]),
    .wdata(upd_addr),
    .raddr(),
    .rdata(stored_addr)
);

assign bus_addr[11:2] = { stored_addr[11:4], 2'b00 };

// Flow control: it's 4096/16 = 256 events in notification host RAM. confirmed_addr is wrapped with 1 extra bit
// to control read / write pointers overlap. It's no need to confirm every event being read but should be done
// after several messages read to eliminate event stalls. Interrupt is fired only after the event is dispatched
wire [ADDR_WIDTH:4] confirmed_addr;
assign s_ack_ready = 1'b1;
 
ram_sxp #(.DATA_WIDTH(ADDR_WIDTH + 1 - 4), .ADDR_WIDTH(BUCKET_BITS), .ULTRA_SCALE(ULTRA_SCALE), .MODE_SDP(1'b1)) dmacfg_ack (
    .wclk(clk),
    .we(s_ack_valid && s_ack_ready),
    .waddr(s_ack_data[16 +: BUCKET_BITS]),
    .wdata(s_ack_data[9:1]),
    .raddr(evd_bucket_no),
    .rdata(confirmed_addr)
);

wire [ADDR_WIDTH:4] delta = stored_addr - confirmed_addr;
wire                st_ovf = delta[ADDR_WIDTH];

reg s_evd_sop; // First beat of data
always @(posedge clk) begin
    if (rst) begin
        s_evd_sop <= 1'b1;
    end else if (s_evd_valid && s_evd_ready) begin
        s_evd_sop <= s_evd_last;
    end
end

reg ntfy_slots_full; // First beat and fifo size ok to push
reg ovf_flag;
reg inpacket;

always @(posedge clk) begin
    if (rst) begin
        ntfy_slots_full <= 1'b1;
        ovf_flag        <= 1'b0;
        inpacket        <= 1'b0;
    end else begin
        ntfy_slots_full <= !s_evd_sop || !s_evd_valid || s_evd_ready || st_ovf;
        
        inpacket        <= s_evd_valid && s_evd_ready && s_evd_last ? 1'b0 : s_evd_valid;
        if (inpacket == 1'b0 && s_evd_valid) begin
            ovf_flag    <= stored_addr[12];
        end
    end
end
// Add non-pipelined version of ntfy_slots_full & ovf_flag to reduce latency

reg s_evd_req_valid; // Bus request processed
assign bus_valid = ~ntfy_slots_full && s_evd_req_valid;

always @(posedge clk) begin
    if (rst) begin
        s_evd_req_valid <= 1'b1;
    end else if (bus_valid && bus_ready) begin
        s_evd_req_valid <= 1'b0;
    end else if (s_evd_valid && s_evd_ready && s_evd_last) begin
        s_evd_req_valid <= 1'b1;
    end
end

// First packet in event
// b31 .. b16  seqno
// b15 .. b12  eventsz
// b11 .. b6   aux
// b5  .. b0   eventno

// Header decode (valid while the header is presented)
wire                      bus_sz      = (CORE_BITS == 3) && (s_evd_data[15:12] != 0);
wire [INT_NUM_BITS - 1:0] bus_intno   = s_evd_data[INT_NUM_BITS - 1 + BUCKET_BITS + 6:BUCKET_BITS + 6];

// Record assembly. Event words are packed into rb (one bus beat), which
// memwr reads as its RAM. The record has 1 beat, or 2 on 7-Series when
// eventsz != 0 (rec_2beat, as requested from memwr). The record length is
// tracked here, independent of the event length:
//   rec_drop  record complete before s_evd_last: drop the rest of the event
//             (LONG_EVENTS only, else constant 0)
//   rec_pad   s_evd_last before the record's last beat: send a zero beat
reg [CORE_WIDTH-1:0]     rb_data;
reg                      rb_valid;
reg                      rb_last;       // last beat of the record (memwr rid)
reg [CORE_BITS-3:0]      rb_widx;       // word in the beat
wire                     rb_ready;
reg                      rec_2beat;
reg                      rec_beat;      // beat of the record being filled
reg                      rec_drop_r;
reg                      rec_pad;
wire                     rec_drop = (LONG_EVENTS != 0) && rec_drop_r;

wire rb_free  = !rb_valid || rb_ready;
// Words are taken only while rb is empty (not on rb_ready): no combinational
// path from m_axis_tx_tready to s_evd_ready. Costs one cycle inside a 2-beat
// 7-Series record only.
assign s_evd_ready = !s_evd_req_valid && !rec_pad && (rec_drop || !rb_valid);

wire evd_take = s_evd_valid && s_evd_ready && !rec_drop;
wire beat_end = s_evd_last || &rb_widx;
wire rec_end  = (CORE_BITS != 3) || rec_beat == rec_2beat;  // US+: 1 beat

always @(posedge clk) begin
    if (rst) begin
        rb_valid <= 1'b0;
        rb_widx  <= 0;
        rec_beat <= 1'b0;
        rec_drop_r <= 1'b0;
        rec_pad  <= 1'b0;
    end else begin
        if (rb_valid && rb_ready) begin
            rb_valid <= 1'b0;
        end

        if (bus_valid && bus_ready) begin
            rec_2beat <= bus_sz;
            rec_beat  <= 1'b0;
        end

        if (evd_take) begin
            rb_widx <= rb_widx + 1'b1;

            if (beat_end) begin
                rb_valid <= 1'b1;
                rb_last  <= rec_end;
                rb_widx  <= 0;
                rec_beat <= 1'b1;
                rec_drop_r <= rec_end && !s_evd_last;
                rec_pad  <= !rec_end && s_evd_last;
            end
        end

        if (rec_drop && s_evd_valid && s_evd_ready && s_evd_last) begin
            rec_drop_r <= 1'b0;
        end

        if (rec_pad && rb_free) begin
            rb_valid <= 1'b1;
            rb_last  <= 1'b1;
            rec_pad  <= 1'b0;
        end
    end
end

// rb_data: the first word of a beat loads lane 0 and clears the others
// (words a short event does not send read as 0), word i loads lane i, a pad
// beat clears all. Clears are synchronous resets of the lane registers.
wire rb_clr = rec_pad && rb_free;
wire rb_w0  = evd_take && rb_widx == 0;
genvar ln;
generate
for (ln = 0; ln < CORE_KEEP; ln = ln + 1) begin: rb_lane
    always @(posedge clk) begin
        if (ln == 0) begin
            if (rb_clr)
                rb_data[31:0] <= 32'h0;
            else if (rb_w0)
                rb_data[31:0] <= s_evd_sop ? { ovf_flag, s_evd_data[30:0] } : s_evd_data;
        end else begin
            if (rb_clr || rb_w0)
                rb_data[ln * 32 +: 32] <= 32'h0;
            else if (evd_take && rb_widx == ln)
                rb_data[ln * 32 +: 32] <= s_evd_data;
        end
    end
end
endgenerate

wire                      req_valid;
wire                      req_ready;
wire [31:CORE_BITS]       req_bus_addr;
wire                      req_sendsz;
wire [INT_NUM_BITS - 1:0] req_intno;

axis_opt_pipeline #(
  .WIDTH(32 - CORE_BITS + INT_NUM_BITS + 1),
  .PIPELINE(CORE_BITS < 4)
) addr_pipe (
  .clk(clk),
  .rst(rst),

  .s_rx_tdata({bus_intno, bus_sz, bus_addr[31:CORE_BITS]}),
  .s_rx_tvalid(bus_valid),
  .s_rx_tready(bus_ready),

  .m_tx_tdata({req_intno, req_sendsz, req_bus_addr}),
  .m_tx_tvalid(req_valid),
  .m_tx_tready(req_ready)
);

wire valid_interrupt = ~&m_int_data;   // all ones: no interrupt
wire event_sent;
assign m_int_valid = event_sent && valid_interrupt;

wire [CORE_WIDTH-1:0]     core_tdata;
wire [CORE_KEEP-1:0]      core_tkeep;
wire                      core_tlast;
wire                      core_tvalid;
wire [USER_WIDTH_-1:0]    core_tuser;

al_ram_to_pcie_memwr #(
    .LOCAL_ADDR_WIDTH(CORE_BITS + 1),
    .MEM_TAG(INT_NUM_BITS),
    .REQUEST_LEN_BITS(1),
    .ULTRA_SCALE(ULTRA_SCALE),
    .DATA_BITS(CORE_BITS),
    .USER_WIDTH_(USER_WIDTH_),
    .EN64BIT(EN64BIT),
    .TX_BUF_CTRL(1),
    .S7_TX_BUF_AV(1)
) memwr (
    .clk(clk),
    .rst(rst),

    .s_tcq_valid(req_valid),
    .s_tcq_ready(req_ready),
    .s_tcq_laddr(1'b0),
    .s_tcq_raddr(req_bus_addr),
    .s_tcq_length(req_sendsz),
    .s_tcq_tag(req_intno),

    .s_tcq_cvalid(event_sent),
    .s_tcq_cready(m_int_ready || !valid_interrupt),
    .s_tcq_ctag(m_int_data),

    .cfg_pcie_attr(cfg_pcie_attr),
    .cfg_pcie_reqid(cfg_pcie_reqid),
    .pcie7s_tx_buf_av(pcie7s_tx_buf_av),
    .pcieus_tx_busy(pcieus_tx_busy),

    // AXIs PCIe TX
    .m_axis_tx_tready(m_axis_tx_tready),
    .m_axis_tx_tdata(core_tdata),
    .m_axis_tx_tkeep(core_tkeep),
    .m_axis_tx_tlast(core_tlast),
    .m_axis_tx_tvalid(core_tvalid),
    .m_axis_tx_tuser(core_tuser),

    // RAM: the record beat in rb. A read is answered by the next rb beat;
    // rb_last tells memwr it is the last one of the record.
    .m_al_rdata(rb_data),
    .m_al_rvalid(rb_valid),
    .m_al_rid(rb_last),
    .m_al_rready(rb_ready),

    .m_al_araddr(),
    .m_al_arvalid(),
    .m_al_arid(),
    .m_al_arready(rb_valid && rb_ready)
);

assign m_axis_tx_tlast  = core_tlast;
assign m_axis_tx_tvalid = core_tvalid;

generate
if (DATA_BITS > 4 && RQ256_ALIGN) begin: rq256
    // 256-bit RQ, address-aligned mode (same scheme as FULLY_COMPATIBLE_256
    // in usdr_app_generic_us): descriptor beat with the upper half 0, then
    // the record in both halves; addr_offset = 4 * addr[4] selects the half,
    // tkeep ends at the record's last DW.
    reg  c_sop;
    reg  c_a4;
    wire a4 = c_sop ? core_tdata[4] : c_a4;

    always @(posedge clk) begin
        if (rst) begin
            c_sop <= 1'b1;
        end else if (core_tvalid && m_axis_tx_tready) begin
            c_sop <= core_tlast;
        end
        if (core_tvalid && m_axis_tx_tready && c_sop) begin
            c_a4  <= core_tdata[4];
        end
    end

    assign m_axis_tx_tdata = c_sop ? { {(DATA_WIDTH_ - CORE_WIDTH){1'b0}}, core_tdata } : { core_tdata, core_tdata };
    assign m_axis_tx_tkeep = (core_tlast && !a4) ? 8'h0f : 8'hff;
    assign m_axis_tx_tuser = { core_tuser[USER_WIDTH_-1:11], a4, core_tuser[9:0] };
end else begin: rq_direct
    // 256-bit port with RQ256_ALIGN = 0: the 128-bit TLP is zero-extended to
    // the low half, the upper module places it
    assign m_axis_tx_tdata = core_tdata;
    assign m_axis_tx_tkeep = core_tkeep;
    assign m_axis_tx_tuser = core_tuser;
end
endgenerate

endmodule

`default_nettype wire
