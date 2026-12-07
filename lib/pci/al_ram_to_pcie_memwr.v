// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// RAM to PCIe Memory Write DMA mover.
//
// Takes memory move requests on s_tcq_*. For each one it reads a block of
// words from local RAM over the AL read channels (m_al_ar* / m_al_r*) and
// sends it to host memory as a single PCIe Memory Write TLP on m_axis_tx_*.
// Each request is confirmed on s_tcq_c*. On 7-Series, m_axis_tx_* is the
// TX AXI-Stream of the PCIe hard block. On UltraScale+ (ULTRA_SCALE = 1)
// it is the Requester reQuest (RQ) interface in address-aligned mode.
//
// All s_tcq_*, s_tcq_c*, m_al_ar*, m_al_r* and m_axis_tx_* ports are
// AXI-Stream style. A transfer happens on a clock where valid && ready.
// The source holds valid and its payload stable until the transfer, and
// valid is low while in reset.
//
// Request (s_tcq_*)
// -----------------
//   s_tcq_laddr   Local RAM word address of the first word. Bits
//                 [LOCAL_ADDR_WIDTH-1:DATA_BITS] of the byte address.
//   s_tcq_raddr   Host (PCIe) byte address. Bits
//                 [REMOTE_ADDR_WIDTH-1:DATA_BITS], so the address is aligned
//                 to the data bus width.
//   s_tcq_length  Number of data beats minus 1. The TLP payload is
//                 (s_tcq_length + 1) * DATA_WIDTH_/32 DWORDs.
//   s_tcq_tag     Returned on s_tcq_ctag with the confirmation.
// The request is not split. The caller must keep the payload within the
// link's Max_Payload_Size and must not let it cross a 4 KB boundary of the
// host address. The fields are used while the request is presented, before
// s_tcq_ready. s_tcq_ready is a one-clock pulse, given once the request is
// in the TLP: with the descriptor beat on US+, and with the beat that
// carries the address on 7-Series.
//
// RAM side (m_al_*)
// -----------------
// The reads are s_tcq_length + 1 requests to consecutive word addresses
// from s_tcq_laddr. They wrap within LOCAL_ADDR_WIDTH, so the RAM can be a
// ring buffer. m_al_arid is 1 on the last read of the request. Reads are
// issued ahead of the TX stream. Responses must come back in order with
// m_al_rid equal to the m_al_arid of the read it answers, with any latency,
// including a combinational bypass. alrdwr_to_bram meets this for any
// BRAM_STAGES. m_al_rready does not depend on m_al_rvalid. It is
// combinational from the state and m_axis_tx_tready / m_axis_tx_tvalid, so
// RAM data moves to the TX register only when that register can take it.
//
// TLP format, 7-Series (DATA_BITS = 3, 64-bit TX interface only)
// --------------------------------------------------------------
// Header DW0 is in tdata[31:0] and DW1 in tdata[63:32]. Each 32-bit word of
// RAM data is byte-swapped as the hard block expects. Fields: MemWr, TC 0,
// TD 0, EP 0, Attr = cfg_pcie_attr, Requester ID = cfg_pcie_reqid, Tag 0,
// First/Last BE = 0xF. m_axis_tx_tuser is not driven.
//   3DW (MemWr32): used when EN64BIT = 0 or the address is below 4 GB.
//     beat 0: {DW1, DW0}
//     beat 1: {data DW0, address}
//     then the payload shifted by one DW. The last beat holds the final
//     DW with tkeep = 2'b01. That makes s_tcq_length + 3 beats.
//   4DW (MemWr64): used when EN64BIT = 1 and address[63:32] != 0. This
//   needs REMOTE_ADDR_WIDTH > 32.
//     beat 0: {DW1, DW0}
//     beat 1: {address[31:0], address[63:32]}. No RAM data is consumed.
//     then one beat per RAM word, all with tkeep = 2'b11. That makes
//     s_tcq_length + 3 beats.
// With EN64BIT = 0, address bits above 31 are dropped.
//
// TLP format, UltraScale+ RQ (DATA_BITS = 4 or 5, address-aligned mode)
// --------------------------------------------------------------------
// Beat 0 is the 128-bit descriptor in tdata[127:0]: the 64-bit address,
// DWORD count, MemWr, Requester ID = cfg_pcie_reqid, Tag 0, TC 0, Attr =
// cfg_pcie_attr. On a 256-bit bus tdata[255:128] of this beat is 0. The
// beat also carries tuser first/last BE = 0xF and addr offset 0. The payload follows from the next beat, starting at lane 0,
// one beat per RAM word. That makes s_tcq_length + 2 beats. tkeep is all
// ones. The RQ interface must be configured for address-aligned mode.
//
// Flow control
// ------------
// With TX_BUF_CTRL = 1, a new request (the first RAM read) starts only when
// the core has room for it:
//   7-Series     pcie7s_tx_buf_av > S7_TX_BUF_AV
//   UltraScale+  !pcieus_tx_busy
// A TLP that has started is always sent to the end. With TX_BUF_CTRL = 0
// the inputs are ignored and only m_axis_tx_tready throttles. Only one
// request is processed at a time. The next one may start right after the
// last data beat of the current TLP. A new TLP header is not sent while a
// previous confirmation is still pending on s_tcq_c*.
//
// Confirmation (s_tcq_c*)
// -----------------------
// There is one confirmation per accepted request, in request order, and
// s_tcq_ctag carries its tag.
//   EARLY_CNF = 0  Raised when the last RAM word of the request has been
//                  read (r-channel transfer). The RAM area can then be
//                  reused. The tail of the TLP may still be in the TX
//                  register.
//   EARLY_CNF = 1  Raised once the last RAM read has been issued
//                  (ar-channel transfer) and the request has been accepted.
//                  This is earlier than with EARLY_CNF = 0. It is only safe
//                  when the RAM returns the data as of the read request
//                  time, even if the area is written afterwards
//                  (alrdwr_to_bram does this).
//
// Parameters
// ----------
//   LOCAL_ADDR_WIDTH   Local RAM byte address width.
//   REMOTE_ADDR_WIDTH  Host address width, up to 64.
//   MEM_TAG            Width of s_tcq_tag / s_tcq_ctag.
//   REQUEST_LEN_BITS   Width of s_tcq_length.
//                      REQUEST_LEN_BITS + DATA_BITS - 2 must be <= 10
//                      (1024 DWORDs).
//   DATA_BITS          log2 of bytes per beat: 3 (7-Series), or 4 / 5 (US+).
//   ULTRA_SCALE        0 = 7-Series TX, 1 = UltraScale+ RQ.
//   EARLY_CNF          See Confirmation.
//   TX_BUF_CTRL        Enable start gating by pcie7s_tx_buf_av /
//                      pcieus_tx_busy.
//   S7_TX_BUF_AV       7-Series start threshold for pcie7s_tx_buf_av.
//   EN64BIT            7-Series: use 4DW MemWr64 for addresses >= 4 GB.
//   BRAM_STAGES        Unused.
//
// Reset (rst) is synchronous, active high.
//
// Formal verification (7-Series 32/64-bit address, US+ 128/256, with and
// without EARLY_CNF): sym/al_ram_to_pcie_memwr/formal.
//
`default_nettype none
module al_ram_to_pcie_memwr #(
    parameter LOCAL_ADDR_WIDTH = 17,
    parameter REMOTE_ADDR_WIDTH = 32,
    parameter MEM_TAG = 1,
    parameter REQUEST_LEN_BITS = 6,
    parameter DATA_BITS = 4, // 3 - 64 bit, 4 - 128 bit, 5 - 256 bit
    parameter DATA_WIDTH_ = 8 << DATA_BITS,
    parameter BRAM_STAGES = 1,
    parameter ULTRA_SCALE = 0,
    parameter KEEP_WIDTH_ = DATA_WIDTH_/32,
    parameter USER_WIDTH_ = ULTRA_SCALE ? 62 : 1,
    parameter [0:0] EARLY_CNF   = 0,
    parameter S7_TX_BUF_AV = 4,
    parameter TX_BUF_CTRL = 0,  // for 7-Series
    parameter EN64BIT = 0       // for 7-Series
)(
    input wire                                 clk,
    input wire                                 rst,

    input wire                                 s_tcq_valid,
    output reg                                 s_tcq_ready,
    input wire [LOCAL_ADDR_WIDTH - 1:DATA_BITS] s_tcq_laddr,
    input wire [REMOTE_ADDR_WIDTH - 1:DATA_BITS] s_tcq_raddr,
    input wire [REQUEST_LEN_BITS - 1:0]        s_tcq_length,
    input wire [MEM_TAG-1:0]                   s_tcq_tag,

    // Bus data move confirmation
    output reg                                 s_tcq_cvalid,
    input wire                                 s_tcq_cready,
    output reg [MEM_TAG-1:0]                   s_tcq_ctag,

    input wire [15:0]                          cfg_pcie_reqid,
    input wire [1:0]                           cfg_pcie_attr,
    input wire [5:0]                           pcie7s_tx_buf_av,
    input wire                                 pcieus_tx_busy,

    // AXIs PCIe TX/RQ
    input wire                                 m_axis_tx_tready,
    output reg [DATA_WIDTH_-1:0]               m_axis_tx_tdata,
    output reg [KEEP_WIDTH_-1:0]               m_axis_tx_tkeep,
    output reg                                 m_axis_tx_tlast,
    output reg                                 m_axis_tx_tvalid,
    output reg [USER_WIDTH_-1:0]               m_axis_tx_tuser,

    // RAM interface
    output reg [LOCAL_ADDR_WIDTH-1:DATA_BITS]  m_al_araddr,
    output reg                                 m_al_arvalid,
    output reg                                 m_al_arid,    // 1 -- last beat;
    input wire                                 m_al_arready,

    input wire [DATA_WIDTH_-1:0]               m_al_rdata,
    input wire                                 m_al_rvalid,
    output wire                                m_al_rready,
    input wire                                 m_al_rid
);

wire can_send_fc = (ULTRA_SCALE) ? !TX_BUF_CTRL || !pcieus_tx_busy : !TX_BUF_CTRL || (pcie7s_tx_buf_av > S7_TX_BUF_AV);

wire [DATA_WIDTH_:0] data_to_pcie;
generate
    if (!ULTRA_SCALE) begin
        assign data_to_pcie[31:0]  = { m_al_rdata[7:0],   m_al_rdata[15:8],  m_al_rdata[23:16], m_al_rdata[31:24] };
        assign data_to_pcie[63:32] = { m_al_rdata[39:32], m_al_rdata[47:40], m_al_rdata[55:48], m_al_rdata[63:56] };
    end else begin
        assign data_to_pcie = m_al_rdata;
    end
endgenerate

wire [6:0]                  cmd_32         = 7'b10_00000;  // MemWr32
wire [6:0]                  cmd_64         = 7'b11_00000;  // MemWr64

wire [10:0]                 pcie_lm_length = { s_tcq_length, {(DATA_BITS - 2){1'b1}} } + 1'b1;

reg   [REQUEST_LEN_BITS:0]  pcie_burst_counter;
wire                        pcie_burst_last        = pcie_burst_counter[REQUEST_LEN_BITS];
wire  [REQUEST_LEN_BITS:0]  pcie_burst_counter_nxt = pcie_burst_counter - 1'b1;
wire                        pcie_burst_last_nxt    = pcie_burst_counter_nxt[REQUEST_LEN_BITS];

wire  [REQUEST_LEN_BITS:0]  pcie_burst_counter_req     = { 1'b0, s_tcq_length };
wire  [REQUEST_LEN_BITS:0]  pcie_burst_counter_req_nxt = pcie_burst_counter_req - 1'b1;

reg [31:0]                  tmp_axis_data_wrap; //7s: DWORD wrap-around
reg                         pcie_64bit;         //7s: Active 64bit memory transaction
reg                         pcie_pkt_last;
reg [1:0]                   dma_state;
localparam [1:0]
    DMA_RAM_LOAD       = 0,
    DMA_FILL_PCIE_HDR  = 1, // Filling PCIe header  (+address on US)
    DMA_FILL_PCIE_ADDR = 2, // Filling PCIe address (data transfer on US)
    DMA_PCIE_TRANSFER  = 3; // Filling PCIe data

wire [63:0] s_tcq_raddr_aligned = { s_tcq_raddr, {DATA_BITS{1'b0}} };
wire pcie_64bit_act = ULTRA_SCALE ? 1'b1 : EN64BIT && pcie_64bit;
wire s7_addr_beat   = !ULTRA_SCALE && pcie_64bit_act && dma_state == DMA_FILL_PCIE_ADDR; // 7S 4DW: DW2/DW3, no payload

assign m_al_rready = (dma_state == DMA_FILL_PCIE_ADDR && !s7_addr_beat || (dma_state == DMA_PCIE_TRANSFER && (ULTRA_SCALE || ~pcie_pkt_last))) && ((m_axis_tx_tready || ~m_axis_tx_tvalid)/*m_axis_tx_tready*/);
wire r_take        = m_al_rvalid && m_al_rready;

// EARLY_CNF: confirm once all RAM reads of the request are issued and the
// request is accepted (s_tcq_ctag latched)
reg  cnf_rd_done, cnf_acc;
wire cnf_rd_now  = cnf_rd_done || m_al_arvalid && m_al_arready && pcie_burst_last;
wire cnf_acc_now = cnf_acc || s_tcq_valid && s_tcq_ready;

always @(posedge clk) begin
    if (ULTRA_SCALE) begin
        m_axis_tx_tkeep          <= {(1<<(DATA_BITS-2)){1'b1}};
        pcie_64bit               <= 1'b1;
    end

  if (rst) begin
    dma_state            <= DMA_RAM_LOAD;
    m_axis_tx_tvalid     <= 1'b0;

    s_tcq_ready          <= 1'b0;
    s_tcq_cvalid         <= 1'b0;

    m_al_arvalid         <= 1'b0;
    cnf_rd_done          <= 1'b0;
    cnf_acc              <= 1'b0;
  end else begin

    if (m_axis_tx_tready && m_axis_tx_tvalid) begin
        m_axis_tx_tvalid     <= 1'b0;
    end

    if (m_al_arvalid && m_al_arready) begin
        pcie_burst_counter   <= pcie_burst_counter_nxt;
        m_al_arvalid         <= !pcie_burst_last;
        m_al_araddr          <= m_al_araddr + 1'b1;
        m_al_arid            <= pcie_burst_last_nxt;

    end

    if (s_tcq_ready && s_tcq_valid) begin
      s_tcq_ready <= 1'b0;
    end

    if (s_tcq_cvalid && s_tcq_cready) begin
      s_tcq_cvalid <= 1'b0;
    end

    if (EARLY_CNF) begin
      if (cnf_rd_now && cnf_acc_now) begin
        s_tcq_cvalid <= 1'b1;
        cnf_rd_done  <= 1'b0;
        cnf_acc      <= 1'b0;
      end else begin
        cnf_rd_done  <= cnf_rd_now;
        cnf_acc      <= cnf_acc_now;
      end
    end

    case (dma_state)
     DMA_RAM_LOAD: begin
      if (s_tcq_valid && ~s_tcq_ready && can_send_fc) begin //do we need ~m_al_arvalid?
        m_al_arvalid         <= 1'b1;
        m_al_araddr          <= s_tcq_laddr;
        m_al_arid            <= pcie_burst_counter_req_nxt[REQUEST_LEN_BITS];
        pcie_burst_counter   <= pcie_burst_counter_req_nxt;
        dma_state            <= DMA_FILL_PCIE_HDR;

        pcie_64bit           <= (ULTRA_SCALE) ? 1'b1 : (s_tcq_raddr_aligned[63:32] != 32'h0000_0000);
        pcie_pkt_last        <= 1'b0;
      end
     end

     DMA_FILL_PCIE_HDR: begin
      if ((m_axis_tx_tready || ~m_axis_tx_tvalid) && (s_tcq_cready || ~s_tcq_cvalid)) begin
        m_axis_tx_tvalid <= 1'b1;
        m_axis_tx_tlast  <= 1'b0;
        dma_state        <= DMA_FILL_PCIE_ADDR;

        if (ULTRA_SCALE) begin
            m_axis_tx_tdata          <= 0;              // 256-bit: [255:128] unused, keep it 0
            m_axis_tx_tdata[63:0]    <= s_tcq_raddr_aligned;
            m_axis_tx_tdata[74:64]   <= pcie_lm_length;
            m_axis_tx_tdata[78:75]   <= 4'b0001;        // MemWR
            m_axis_tx_tdata[79]      <= 1'b0;           // Poisoned Request
            m_axis_tx_tdata[95:80]   <= cfg_pcie_reqid; // Requester ID
            m_axis_tx_tdata[103:96]  <= 8'h00;          // Tag
            m_axis_tx_tdata[119:104] <= 16'h0000;       // Completer ID
            m_axis_tx_tdata[120]     <= 1'b0;           // Request ID Enable (must be 0 for endpoint)
            m_axis_tx_tdata[123:121] <= 3'b000;         // TC
            m_axis_tx_tdata[126:124] <= {1'b0, cfg_pcie_attr};   // Attr
            m_axis_tx_tdata[127]     <= 1'b0;           // Force ECRC

            m_axis_tx_tuser[7:0]     <= 8'hff;
            m_axis_tx_tuser[10:8]    <= 0;
            m_axis_tx_tuser[USER_WIDTH_-1:11] <= 0;

            s_tcq_ready              <= 1'b1;
            s_tcq_ctag               <= s_tcq_tag;
        end else begin
            m_axis_tx_tkeep  <= 2'b11;
            m_axis_tx_tdata  <= {
                cfg_pcie_reqid,
                8'h00, 8'hff,
                1'b0, pcie_64bit_act ? cmd_64 : cmd_32, 8'h00,
                1'b0, 1'b0, cfg_pcie_attr, 2'b00, pcie_lm_length[9:0] };
        end

      end
     end

     DMA_FILL_PCIE_ADDR, DMA_PCIE_TRANSFER: begin
      if ((m_axis_tx_tready || ~m_axis_tx_tvalid)/*m_axis_tx_tready*/ && (m_al_rvalid || !ULTRA_SCALE && pcie_pkt_last || s7_addr_beat)) begin
        if (!ULTRA_SCALE && dma_state == DMA_FILL_PCIE_ADDR) begin
            s_tcq_ready       <= 1'b1;
            s_tcq_ctag         <= s_tcq_tag;
            dma_state          <= DMA_PCIE_TRANSFER;
        end

        m_axis_tx_tvalid   <= 1'b1;
        if (pcie_64bit_act) begin
            m_axis_tx_tdata    <= s7_addr_beat ? { s_tcq_raddr_aligned[31:0], s_tcq_raddr_aligned[63:32] } : data_to_pcie;
            m_axis_tx_tlast    <= !s7_addr_beat && m_al_rid;
        end else begin
            m_axis_tx_tkeep    <= (pcie_pkt_last) ? 2'b01 : 2'b11;
            m_axis_tx_tdata    <= { data_to_pcie[31:0], dma_state == DMA_PCIE_TRANSFER ? tmp_axis_data_wrap : s_tcq_raddr_aligned[31:0] };
            m_axis_tx_tlast    <= pcie_pkt_last;

            tmp_axis_data_wrap <= data_to_pcie[63:32];
            pcie_pkt_last      <= m_al_rid;
        end

        if (!EARLY_CNF && r_take && m_al_rid) begin
            s_tcq_cvalid     <= 1'b1;
        end

        if (pcie_64bit_act && r_take && m_al_rid || (!pcie_64bit_act && pcie_pkt_last)) begin
          if (s_tcq_valid && ~s_tcq_ready && can_send_fc) begin
            m_al_arvalid         <= 1'b1;
            m_al_araddr          <= s_tcq_laddr;
            m_al_arid            <= pcie_burst_counter_req_nxt[REQUEST_LEN_BITS];

            pcie_burst_counter   <= pcie_burst_counter_req_nxt;
            dma_state            <= DMA_FILL_PCIE_HDR;

            pcie_64bit           <= (ULTRA_SCALE) ? 1'b1 : (s_tcq_raddr_aligned[63:32] != 32'h0000_0000);
            pcie_pkt_last        <= 1'b0;
          end else begin
            dma_state          <= DMA_RAM_LOAD;
          end
        end
      end
     end


    endcase

  end
end


endmodule

`default_nettype wire
