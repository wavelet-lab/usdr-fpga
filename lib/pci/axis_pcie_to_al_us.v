// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
// PCIe target (BAR) memory requests to AL bus translator.
//
// Takes memory requests from the PCIe core RX stream, performs them on the
// 32-bit AL bus and returns read data as a completion on the TX stream.
//
//   s_axis_rx_*  PCIe requests in      7-series: TLP stream (PG054), 64-bit
//                                      US+:      Completer reQuest, CQ (PG213), 128/256/512-bit
//   m_axis_tx_*  PCIe completions out  7-series: TLP stream, 64-bit
//                                      US+:      Completer Completion, CC, 128/256/512-bit
//   m_al_w*      AL write (address + data in one channel), 1 DW per transfer
//   m_al_ar*     AL read address, 1 DW per transfer
//   m_al_r*      AL read data, 1 DW per transfer
// All five channels follow AXI-S valid/ready rules.
//
// MemWr: every payload DW becomes one m_al_w* transfer, at the TLP address
//   plus 1 for each following DW.  The burst is split on the AL bus only;
//   nothing is sent back to PCIe.
// MemRd: a Length-DW request becomes Length m_al_ar* transfers at
//   incrementing addresses.  The m_al_r* replies are packed, in order, into a
//   single CplD (Successful Completion) carrying all Length DWs.
//
// TLP formats
//   7-series:  3DW MemRd / MemWr; 4DW (64-bit address) ones only with
//              EN64BIT=1.  Header DW n is in tdata[32*(n%2) +: 32] of beat n/2,
//              byte 0 of each header DW in bits [31:24].  The reply is a 3DW
//              CplD with Completer ID = cfg_completer_id and Lower Address =
//              request address [6:2].
//   US+:       DWORD-aligned CQ / CC.  CQ: 4DW descriptor, payload from DW4;
//              First/Last BE from tuser[7:0].  CC: 3DW descriptor, payload
//              from DW3; Requester ID, Tag, Target Function, TC and Attr are
//              copied from the request, Completer ID is filled in by the
//              PCIe core (cfg_completer_id is not used).
//   US+ 512:   PCIE4 / PCIE4C 512-bit CQ, with or without CQ straddle: a beat
//              may hold the end of one TLP and the start of the next one, or
//              two whole TLPs.  TLPs start at DW0 or DW8 only.  Framing comes
//              from tuser only (tkeep / tlast are not used):
//                tuser[7:0]    first_be  [3:0] first TLP starting in the beat,
//                                        [7:4] second one
//                tuser[81:80]  is_sop    tuser[83:82] is_sop0_ptr (0 or 2)
//                                        tuser[85:84] is_sop1_ptr (2)
//                tuser[87:86]  is_eop    tuser[91:88] is_eop0_ptr (last DW)
//                                        tuser[95:92] is_eop1_ptr
//              The TLPs of a beat are processed one after another, the beat
//              is accepted once the last of them is done.  CC: one TLP per
//              beat (CC straddle not used), tuser[1:0] is_sop, [7:6] is_eop,
//              [11:8] is_eop0_ptr, all other tuser bits 0; tlast is driven too.
//   Only address bits [ADDR_WIDTH-1:2] reach the AL bus (offset in the BAR).
//
// Limitations
//   - Only one completion per MemRd (no split completions), so every MemRd
//     must be <= Max Payload Size and <= 255 DW (8-bit length counter).
//   - First DW BE must be 4'hF; Last DW BE is ignored (whole DWs only).
//   - Requests with First DW BE != 4'hF or poisoned (EP, 7-series) are
//     dropped, as are all other TLP types (IO, Cfg, Msg, Cpl, Atomic, ...,
//     and 64-bit requests on 7-series with EN64BIT=0).  A dropped MemRd gets
//     no completion (no UR), so the requester times out.
//   - One MemRd is processed at a time; the next request waits until the
//     read path is free.
//
// Parameters
//  ADDR_WIDTH:      Byte address width of the AL bus (BAR size)
//  BUS_WIDTH:       512 / 256 / 128 for ULTRA_SCALE, 64 for 7-series
//  CQ_TUSER_WIDTH / CC_TUSER_WIDTH: s_axis_rx_tuser / m_axis_tx_tuser widths,
//                   183 / 81 for 512-bit (PG213), 88 / 33 otherwise
//  ULTRA_SCALE:     1 - UltraScale+, 0 - 7-series
//  SYNC_READ_WRITE: 1 - A new TLP is taken only once the previous write has
//                       been accepted and the previous read has been fully
//                       completed, so AL reads and writes are strictly ordered
//                   0 - Write and read paths run independently; a MemWr may
//                       reach the AL bus while an earlier MemRd is in progress
//  RELAX_TIMING:    1 - Adds bubble cycles in AL bus but relaxes timing in PCIe AXI-S, 0 - no extra bubbles
//  EN64BIT:         1 - Enable MemRd64 & MemWr64 on 7-series, no effect on UltraScale
//  DWISBE:          Byte order of DWs on the AL bus vs PCIe payload (see swap_bdw)
//
// Formal verification: sym/axis_pcie_to_al_us/formal
//
`default_nettype none
module axis_pcie_to_al_us #(
    parameter ADDR_WIDTH = 10,
    parameter BUS_WIDTH = 128,
    parameter ULTRA_SCALE = 1,
    parameter TKEEP_WIDTH = BUS_WIDTH / 32,
    parameter SYNC_READ_WRITE = 1,
    parameter RELAX_TIMING = 0,
    parameter EN64BIT = 0,
    parameter DWISBE = 1'b1,
    parameter CQ_TUSER_WIDTH = (BUS_WIDTH == 512) ? 183 : 88,
    parameter CC_TUSER_WIDTH = (BUS_WIDTH == 512) ? 81 : 33
)(
    input wire        clk,
    input wire        rst_n,

    // Configuration
    input wire  [15:0]                  cfg_completer_id,

    // AXI-S PCIe RX
    input wire  [BUS_WIDTH-1:0]         s_axis_rx_tdata,
    input wire  [TKEEP_WIDTH-1:0]       s_axis_rx_tkeep,
    input wire                          s_axis_rx_tlast,
    input wire                          s_axis_rx_tvalid,
    input wire  [CQ_TUSER_WIDTH-1:0]    s_axis_rx_tuser,
    output wire                         s_axis_rx_tready,

    // AXI-S PCIe TX
    input wire                          m_axis_tx_tready,
    output  reg [BUS_WIDTH-1:0]         m_axis_tx_tdata,
    output  reg [TKEEP_WIDTH-1:0]       m_axis_tx_tkeep,
    output  reg                         m_axis_tx_tlast,
    output  reg                         m_axis_tx_tvalid,
    output wire [CC_TUSER_WIDTH-1:0]    m_axis_tx_tuser,

    // AL Write channel
    output reg [ADDR_WIDTH - 1:2]       m_al_waddr,
    output reg [31:0]                   m_al_wdata,
    output reg                          m_al_wvalid,
    input wire                          m_al_wready,

    // AL Read address channel
    output reg [ADDR_WIDTH - 1:2]       m_al_araddr,
    output reg                          m_al_arvalid,
    input wire                          m_al_arready,

    // AL Read data channel signals
    input wire [31:0]                   m_al_rdata,
    input wire                          m_al_rvalid,
    output wire                         m_al_rready
);

// 7-series AXI-S PCIe bytes are already swapped
function automatic [31:0] swap_bdw;
    input [31:0] indw;
    begin
        swap_bdw = (DWISBE && ULTRA_SCALE || !DWISBE && !ULTRA_SCALE) ? { indw[7:0], indw[15:8], indw[23:16], indw[31:24] } : indw;
    end
endfunction

localparam US512 = ULTRA_SCALE && BUS_WIDTH == 512;

// 512-bit CC: is_sop[0] on the first beat, is_eop[0] / is_eop0_ptr on the last
reg       cc_sop;
reg [3:0] cc_eop_ptr;
generate
if (US512) begin
    assign m_axis_tx_tuser = { {(CC_TUSER_WIDTH-12){1'b0}}, cc_eop_ptr,
                               1'b0, m_axis_tx_tlast, 4'b0000, 1'b0, cc_sop };
end else begin
    assign m_axis_tx_tuser = 0;
end
endgenerate

// US+ CQ descriptor being decoded and its First / Last DW BE
wire [127:0] cq_desc;
wire [3:0]   cq_first_be;
wire [3:0]   cq_last_be;

// 512-bit CQ framing (PG213), see the 512-bit request walker below
wire [1:0] cq_is_sop;
wire [1:0] cq_sop0_ptr;
wire [1:0] cq_is_eop;
wire [3:0] cq_eop0_ptr;
wire [3:0] cq_eop1_ptr;
wire       cq_sop_lo   = cq_is_sop[0] && !cq_sop0_ptr[1];                 // a TLP starts at DW0
wire       cq_sop_hi   = cq_is_sop[1] || cq_is_sop[0] && cq_sop0_ptr[1];  // a TLP starts at DW8
wire       cq_hdr_hi;   // the descriptor being decoded is the one at DW8

generate
if (US512) begin
    assign cq_is_sop   = s_axis_rx_tuser[81:80];
    assign cq_sop0_ptr = s_axis_rx_tuser[83:82];
    assign cq_is_eop   = s_axis_rx_tuser[87:86];
    assign cq_eop0_ptr = s_axis_rx_tuser[91:88];
    assign cq_eop1_ptr = s_axis_rx_tuser[95:92];
    // the DW8 TLP is the second one starting in the beat if one starts at DW0
    assign cq_desc     = cq_hdr_hi ? s_axis_rx_tdata[383:256] : s_axis_rx_tdata[127:0];
    assign cq_first_be = (cq_hdr_hi && cq_sop_lo) ? s_axis_rx_tuser[7:4]   : s_axis_rx_tuser[3:0];
    assign cq_last_be  = (cq_hdr_hi && cq_sop_lo) ? s_axis_rx_tuser[15:12] : s_axis_rx_tuser[11:8];
end else begin
    assign cq_is_sop   = 2'b00;
    assign cq_sop0_ptr = 2'b00;
    assign cq_is_eop   = 2'b00;
    assign cq_eop0_ptr = 4'h0;
    assign cq_eop1_ptr = 4'h0;
    if (ULTRA_SCALE) begin
        assign cq_desc = s_axis_rx_tdata[127:0];
    end else begin
        assign cq_desc = 128'h0;    // 7-series: not used
    end
    assign cq_first_be = s_axis_rx_tuser[3:0];
    assign cq_last_be  = s_axis_rx_tuser[7:4];
end
endgenerate

//UltraScale TLP types
localparam [3:0]
    US_MEM_RD = 4'b000,
    US_MEM_WR = 4'b001;

// 7-Series PCIe TLP types
localparam [6:0]
    MEM_RD32_FMT_TYPE =      7'b00_00000,   // 3DW
    MEM_RD64_FMT_TYPE =      7'b01_00000,   // 4DW
    MEM_WR32_FMT_TYPE =      7'b10_00000,   // 3DW + data
    MEM_WR64_FMT_TYPE =      7'b11_00000,   // 4DW + data
    CPL_FMT_TYPE =           7'b00_01010,   // 3DW
    CPL_DATA_FMT_TYPE =      7'b10_01010;   // 3DW + data

// Common TLP types
localparam [1:0] 
    MEM_RD = 0,
    MEM_WR = 1,
    UNSUPPORTED = 2;

localparam REQA_WIDTH = (ADDR_WIDTH < 7) ? 7 : ADDR_WIDTH;
localparam MAX_BURST_LEN_DW = 8;

reg [15:0]                   pcie_req_id;
reg [7:0]                    pcie_tag;
reg [7:0]                    pcie_trg_func;
reg [2:0]                    pcie_tc;
reg [1:0]                    pcie_attr;
reg [MAX_BURST_LEN_DW-1:0]   pcie_len_dw; // max 128 DW -> 512 bytes
reg [REQA_WIDTH-1:2]         pcie_req_addr;
reg                          pcie_req_valid;
wire                         pcie_req_ready;

wire        tlp_ep;
wire [1:0]  tlp_addr_type;
wire [63:2] tlp_addr;
wire [10:0] tlp_length;
wire [3:0]  tlp_req_type;
wire [15:0] tlp_req_id;
wire [7:0]  tlp_tag;
wire [7:0]  tlp_trg_func;
wire [2:0]  tlp_bar_id;
wire [5:0]  tlp_bar_apr;
wire [2:0]  tlp_tc;
wire [2:0]  tlp_attr;

wire [3:0]  tlp_fdwbe;
wire [3:0]  tlp_ldwbe;

wire [1:0]  tlp_common_type;

wire        tlp64bit;
generate 
if (ULTRA_SCALE) begin
    assign tlp_ep       = 0;
    assign tlp_addr_type= cq_desc[1:0];
    assign tlp_addr     = cq_desc[63:2];
    assign tlp_length   = cq_desc[74:64];
    assign tlp_req_type = cq_desc[78:75];
    assign tlp_req_id   = cq_desc[95:80];
    assign tlp_tag      = cq_desc[103:96];
    assign tlp_trg_func = cq_desc[111:104];
    assign tlp_bar_id   = cq_desc[114:112];
    assign tlp_bar_apr  = cq_desc[120:115];
    assign tlp_tc       = cq_desc[123:121];
    assign tlp_attr     = cq_desc[126:124];

    assign tlp_fdwbe    = cq_first_be;
    assign tlp_ldwbe    = cq_last_be;

    assign tlp_common_type =
        (tlp_req_type == US_MEM_RD) ? MEM_RD :
        (tlp_req_type == US_MEM_WR) ? MEM_WR : UNSUPPORTED;

    assign tlp64bit     = 1'b1;

    if (BUS_WIDTH != 128 && BUS_WIDTH != 256 && BUS_WIDTH != 512) begin
        incorrect_us_bus_width module_error(.width(BUS_WIDTH));
    end
end else begin
    wire [1:0] tlp_fmt;
    wire [4:0] tlp_type;
    wire       tlp_dp;
    
    // Beat 0:
    assign tlp_length    = s_axis_rx_tdata[9:0];
    assign tlp_addr_type = s_axis_rx_tdata[11:10];
    assign tlp_attr   = 
        { s_axis_rx_tdata[18], s_axis_rx_tdata[13:12] };
    assign tlp_ep     = s_axis_rx_tdata[14];
    assign tlp_dp     = s_axis_rx_tdata[15];
    // TH - 16
    // LN - 17
    //  reserved        s_axis_rx_tdata[19]
    assign tlp_tc     = s_axis_rx_tdata[22:20];
    //  reserved        s_axis_rx_tdata[23]
    assign tlp_type   = s_axis_rx_tdata[28:24];
    assign tlp_fmt    = s_axis_rx_tdata[30:29];
    //  reserved        s_axis_rx_tdata[31]
    assign tlp_fdwbe  = s_axis_rx_tdata[35:32];
    assign tlp_ldwbe  = s_axis_rx_tdata[39:36];
    assign tlp_tag    = s_axis_rx_tdata[47:40];
    assign tlp_req_id = s_axis_rx_tdata[63:48];
    
    assign tlp_common_type =
        ({tlp_fmt,tlp_type} == MEM_RD32_FMT_TYPE) ? MEM_RD :
        ({tlp_fmt,tlp_type} == MEM_WR32_FMT_TYPE) ? MEM_WR :
        (({tlp_fmt,tlp_type} == MEM_RD64_FMT_TYPE) && EN64BIT) ? MEM_RD :
        (({tlp_fmt,tlp_type} == MEM_WR64_FMT_TYPE) && EN64BIT) ? MEM_WR : UNSUPPORTED;
    assign tlp64bit   = (EN64BIT && tlp_fmt[0] == 1'b1);
    
    //Beat 1: ADDR32 or ADDR64
       
    if (BUS_WIDTH != 64) begin
        incorrect_7s_bus_width module_error(.width(BUS_WIDTH));
    end
end
endgenerate

// byte_en [23:8] or [39:8]
// sop [40]
// discontinue [41]
// tph_preset
// tph_type[1:0]
// tph_st_tag[7:0]
// parity[31]

localparam [3:0] 
    TX_RESET = 0,
    TX_SKIP = 1,
    TX_HDR2_TX32 = 4,
    TX_HDR2_TX64 = 5,
    TX_HDR2_RX32 = 6,
    TX_HDR2_RX64 = 7,
    TX_DW0 = 8,
    TX_DW1 = 9,
    TX_DW2 = 10,
    TX_DW3 = 11,
    TX_DW4 = 12,
    TX_DW5 = 13,
    TX_DW6 = 14,
    TX_DW7 = 15;
wire pcie_core_rx_ready = (~pcie_req_valid || (!RELAX_TIMING && pcie_req_ready));
wire pcie_core_tx_ready = (~m_al_wvalid    || (!RELAX_TIMING && m_al_wready));
wire pcie_core_ready =
        SYNC_READ_WRITE ? pcie_core_rx_ready && pcie_core_tx_ready :
        (tlp_common_type == MEM_WR) ? pcie_core_tx_ready :
        (tlp_common_type == MEM_RD) ? pcie_core_rx_ready : 1'b1;
        
wire valid32bit_tlp_req = (tlp_ep == 1'b0 && tlp_fdwbe == 4'hF);

reg tx_inc_addr;

generate
if (!US512) begin : g_rq_std
//////////////////////////////////////////////////////////////////////////////
// 64/128/256-bit request state machine
assign cq_hdr_hi = 1'b0;

reg [3:0] state;

wire last_dw_in_transfer = (
    BUS_WIDTH == 256 && (state == TX_DW7 ? 1'b1 : s_axis_rx_tlast && ~s_axis_rx_tkeep[state - TX_DW0 + 1'b1]) ||
    BUS_WIDTH == 128 && (state == TX_DW3 ? 1'b1 : s_axis_rx_tlast && ~s_axis_rx_tkeep[state - TX_DW0 + 1'b1]) ||
    BUS_WIDTH == 64 && (state == TX_DW1 ? 1'b1 : s_axis_rx_tlast && ~s_axis_rx_tkeep[1'b1]));

wire pcie_b256_single_dw = s_axis_rx_tlast && !s_axis_rx_tkeep[5];
// 256-bit: keep the first beat only when its payload DWs are walked lane by
// lane (valid MemWr with more than one DW in it); a dropped / non-MemWr TLP
// must be taken here, otherwise a single-beat one is never consumed
wire pcie_b256_hold_beat = !pcie_b256_single_dw && tlp_common_type == MEM_WR && valid32bit_tlp_req;
assign s_axis_rx_tready = (state == TX_RESET && ((BUS_WIDTH == 256 ? !pcie_b256_hold_beat : 1'b1) && pcie_core_ready)) ||
                          (state == TX_SKIP)   ||
                          (state == TX_HDR2_TX32 || state == TX_HDR2_TX64)   ||
                          (state == TX_HDR2_RX32 || state == TX_HDR2_RX64)   ||
                          ((state >= TX_DW0) && (last_dw_in_transfer) && (!m_al_wvalid || m_al_wready));

if (!ULTRA_SCALE) begin : g_s7_addr
assign tlp_addr     = (EN64BIT && (state == TX_HDR2_TX64 || state == TX_HDR2_RX64)) ?
       { s_axis_rx_tdata[31:0], s_axis_rx_tdata[63:34] } : { 32'h0, s_axis_rx_tdata[31:2] };
end


always @( posedge clk ) begin
  if (!rst_n) begin
    m_al_wvalid      <= 1'b0;
    pcie_req_valid   <= 1'b0;
    
    state            <= TX_RESET;
  end else begin
    if (m_al_wready && m_al_wvalid) begin
      m_al_wvalid <= 1'b0;
    end
    
    if (pcie_req_valid && pcie_req_ready) begin
      pcie_req_valid <= 1'b0;
    end

    case (state)
    TX_RESET: begin
      if (pcie_core_ready && s_axis_rx_tvalid) begin
        case (tlp_common_type)
        MEM_WR: begin
          if (valid32bit_tlp_req) begin           
            if (BUS_WIDTH == 256) begin
                m_al_wdata       <= swap_bdw(s_axis_rx_tdata[159:128]);
                m_al_waddr       <= tlp_addr[ADDR_WIDTH - 1:2];
                m_al_wvalid      <= 1'b1;
                tx_inc_addr      <= 1'b1;
                state            <= (pcie_b256_single_dw) ? TX_RESET : TX_DW5;
            end else if (BUS_WIDTH == 128) begin
                m_al_waddr       <= tlp_addr[ADDR_WIDTH - 1:2];
                tx_inc_addr      <= 1'b0;
                state            <= TX_DW0;
            end else if (BUS_WIDTH == 64) begin
                tx_inc_addr      <= 1'b0;
                state            <= tlp64bit ? TX_HDR2_TX64 : TX_HDR2_TX32;
            end
            
          end else begin
            state <= s_axis_rx_tlast ? TX_RESET : TX_SKIP;
          end
        end
        
        MEM_RD: begin
          pcie_trg_func <= tlp_trg_func;
          pcie_req_id   <= tlp_req_id;
          pcie_tag      <= tlp_tag;
          pcie_tc       <= tlp_tc;
          pcie_attr     <= tlp_attr;
          pcie_len_dw   <= tlp_length[MAX_BURST_LEN_DW-1:0]; // holds up to 128DW == 512 Bytes
            
          if (BUS_WIDTH == 64) begin
            state         <= !valid32bit_tlp_req ? TX_SKIP : tlp64bit ? TX_HDR2_RX64 : TX_HDR2_RX32;
          end else begin
            pcie_req_valid<= valid32bit_tlp_req;
            pcie_req_addr <= tlp_addr[REQA_WIDTH-1:2];
            state         <= s_axis_rx_tlast ? TX_RESET : TX_SKIP;
          end
        end

        default: begin
          state <= s_axis_rx_tlast ? TX_RESET : TX_SKIP;
        end
        
        endcase
      end
    end // TX_RESET

    TX_SKIP: begin
      if (s_axis_rx_tlast && s_axis_rx_tvalid) begin
        state <= TX_RESET;
      end
    end
    
    TX_HDR2_RX32, TX_HDR2_RX64: begin
        if (s_axis_rx_tready && s_axis_rx_tvalid && !ULTRA_SCALE) begin
            pcie_req_valid <= 1'b1;
            pcie_req_addr  <= tlp_addr[REQA_WIDTH - 1:2];
            state          <= TX_RESET;
        end
    end
    
    TX_HDR2_TX32, TX_HDR2_TX64: begin
        if (s_axis_rx_tready && s_axis_rx_tvalid && !ULTRA_SCALE) begin
            m_al_waddr     <= tlp_addr[ADDR_WIDTH - 1:2];
            
            if (state == TX_HDR2_TX64) begin
                tx_inc_addr      <= 1'b0;
                state            <= TX_DW0;
            end else begin
                m_al_wdata       <= swap_bdw(s_axis_rx_tdata[63:32]);
                m_al_wvalid      <= 1'b1;
                tx_inc_addr      <= 1'b1;
                state            <= s_axis_rx_tlast ? TX_RESET : TX_DW0;
            end
        end
    end

    default: begin
      if (s_axis_rx_tvalid && (!m_al_wvalid || m_al_wready)) begin
        tx_inc_addr    <= 1'b1;
        m_al_waddr     <= m_al_waddr + tx_inc_addr;
        
        if (BUS_WIDTH == 256) begin
            m_al_wdata   <= swap_bdw(
                state == TX_DW0 ? s_axis_rx_tdata[31:0] :
                state == TX_DW1 ? s_axis_rx_tdata[63:32] :
                state == TX_DW2 ? s_axis_rx_tdata[95:64] :
                state == TX_DW3 ? s_axis_rx_tdata[127:96] :
                state == TX_DW4 ? s_axis_rx_tdata[159:128] :
                state == TX_DW5 ? s_axis_rx_tdata[191:160] :
                state == TX_DW6 ? s_axis_rx_tdata[223:192] : s_axis_rx_tdata[255:224]);
        end else if (BUS_WIDTH == 128) begin
            m_al_wdata   <= swap_bdw(
                state == TX_DW0 ? s_axis_rx_tdata[31:0] :
                state == TX_DW1 ? s_axis_rx_tdata[63:32] :
                state == TX_DW2 ? s_axis_rx_tdata[95:64] : s_axis_rx_tdata[127:96]);
        end else begin
            m_al_wdata   <=  swap_bdw(state == TX_DW0 ? s_axis_rx_tdata[31:0] : s_axis_rx_tdata[63:32]);
        end
        
        m_al_wvalid <= 1'b1;

        if (last_dw_in_transfer) begin
            state <= s_axis_rx_tlast ? TX_RESET : TX_DW0;
        end else begin
            state <= state + 1'b1;
        end
        
      end
    end
    endcase
    
  end
end

end else begin : g_rq_512
//////////////////////////////////////////////////////////////////////////////
// 512-bit CQ request walker
//
// A beat holds up to two TLPs (A: continued from the previous beat or
// starting at DW0, B: starting at DW8).  They are handled one at a time on
// the same beat, the beat is taken (tready) when its last TLP part is done:
//   P_HDR   decode the descriptor at DW0 (slot 0 with a TLP there) or DW8,
//           start a MemRd (header only) / start walking MemWr payload /
//           skip anything else
//   P_WR    MemWr payload, one DW per AL write, from p5_pos up to the end
//           of the TLP or of the beat
//   P_SKIP  the rest of a dropped TLP that continues past its first beat
// The TLP being handled ends in this beat at is_eop0_ptr if it is the first
// TLP to end in the beat (p5_eop_n = 0), otherwise at is_eop1_ptr.
localparam [1:0]
    P_HDR  = 0,
    P_WR   = 1,
    P_SKIP = 2;
reg [1:0] p5_st;
reg       p5_slot;      // P_HDR: 1 - the part from DW0 has been handled
reg       p5_eop_n;     // a TLP already ended in this beat
reg [3:0] p5_pos;       // P_WR: payload DW lane

wire       p5_hdr_present = (!p5_slot && cq_sop_lo) || cq_sop_hi;
wire       p5_eop  = p5_eop_n ? cq_is_eop[1]   : cq_is_eop[0];   // current TLP ends here
wire [3:0] p5_eptr = p5_eop_n ? cq_eop1_ptr    : cq_eop0_ptr;    // .. at this DW
// another TLP starts at DW8 after the current one ended in DW0..7
wire       p5_more = !p5_eptr[3] && cq_sop_hi;
wire       p5_more_hdr = p5_more && !cq_hdr_hi;
wire       p5_wr_hdr = tlp_common_type == MEM_WR && valid32bit_tlp_req;
wire       p5_wr_free = !m_al_wvalid || m_al_wready;
wire       p5_wr_end = p5_eop && p5_pos == p5_eptr;              // P_WR: last payload DW

assign cq_hdr_hi = p5_slot || !cq_sop_lo;

assign s_axis_rx_tready =
    (p5_st == P_HDR)  ? !p5_hdr_present || pcie_core_ready && !p5_wr_hdr && !(p5_eop && p5_more_hdr) :
    (p5_st == P_WR)   ? p5_wr_free && (p5_pos == 4'd15 || p5_wr_end && !p5_more) :
                        !(p5_eop && p5_more);

always @( posedge clk ) begin
  if (!rst_n) begin
    m_al_wvalid      <= 1'b0;
    pcie_req_valid   <= 1'b0;

    p5_st            <= P_HDR;
    p5_slot          <= 1'b0;
    p5_eop_n         <= 1'b0;
  end else begin
    if (m_al_wready && m_al_wvalid) begin
      m_al_wvalid <= 1'b0;
    end

    if (pcie_req_valid && pcie_req_ready) begin
      pcie_req_valid <= 1'b0;
    end

    case (p5_st)
    P_HDR: begin
      if (s_axis_rx_tvalid && (!p5_hdr_present || pcie_core_ready)) begin
        if (!p5_hdr_present) begin
          // nothing (more) starts in this beat: take it
          p5_slot      <= 1'b0;
          p5_eop_n     <= 1'b0;
        end else if (p5_wr_hdr) begin
          m_al_waddr   <= tlp_addr[ADDR_WIDTH - 1:2];
          tx_inc_addr  <= 1'b0;
          p5_pos       <= { cq_hdr_hi, 3'b100 };    // payload at DW4 / DW12
          p5_st        <= P_WR;
        end else begin
          if (tlp_common_type == MEM_RD) begin
            pcie_trg_func  <= tlp_trg_func;
            pcie_req_id    <= tlp_req_id;
            pcie_tag       <= tlp_tag;
            pcie_tc        <= tlp_tc;
            pcie_attr      <= tlp_attr;
            pcie_len_dw    <= tlp_length[MAX_BURST_LEN_DW-1:0];
            pcie_req_valid <= valid32bit_tlp_req;
            pcie_req_addr  <= tlp_addr[REQA_WIDTH-1:2];
          end

          if (!p5_eop) begin
            // dropped TLP goes on in the next beat
            p5_st      <= P_SKIP;
            p5_slot    <= 1'b0;
            p5_eop_n   <= 1'b0;
          end else if (p5_more_hdr) begin
            p5_slot    <= 1'b1;
            p5_eop_n   <= 1'b1;
          end else begin
            p5_slot    <= 1'b0;
            p5_eop_n   <= 1'b0;
          end
        end
      end
    end

    P_WR: begin
      if (s_axis_rx_tvalid && p5_wr_free) begin
        tx_inc_addr  <= 1'b1;
        m_al_waddr   <= m_al_waddr + tx_inc_addr;
        m_al_wdata   <= swap_bdw(s_axis_rx_tdata[p5_pos*32 +: 32]);
        m_al_wvalid  <= 1'b1;

        if (p5_wr_end) begin
          p5_st      <= P_HDR;
          p5_slot    <= p5_more;
          p5_eop_n   <= p5_more;
        end else begin
          // the beat is taken after lane 15
          p5_pos     <= p5_pos + 1'b1;
          if (p5_pos == 4'd15)
            p5_eop_n <= 1'b0;
        end
      end
    end

    default: begin // P_SKIP
      if (s_axis_rx_tvalid && p5_eop) begin
        p5_st        <= P_HDR;
        p5_slot      <= p5_more;
        p5_eop_n     <= p5_more;
      end
    end
    endcase

  end
end

end
endgenerate

reg [4:0]   rx_state;
localparam [4:0]
    RX_RESET = 0,
    RX_HDR2 = 17,
    RX_DW0 = 1,
    RX_DW1 = 2,
    RX_DW2 = 3,
    RX_DW3 = 4,
    RX_DW4 = 5,
    RX_DW5 = 6,
    RX_DW6 = 7,
    RX_DW7 = 8,
    RX_DW8 = 9,
    RX_DW9 = 10,
    RX_DW10 = 11,
    RX_DW11 = 12,
    RX_DW12 = 13,
    RX_DW13 = 14,
    RX_DW14 = 15,
    RX_DW15 = 16;

reg pcie_req_processed;
assign pcie_req_ready = pcie_req_processed;

reg [MAX_BURST_LEN_DW-1:0]            pcie_len_dw_rd;
reg [MAX_BURST_LEN_DW-1:0]            pcie_len_dw_rb;
wire rx_last_dw_in_lane = (BUS_WIDTH == 512 && rx_state == RX_DW15 || BUS_WIDTH == 256 && rx_state == RX_DW7 || BUS_WIDTH == 128 && rx_state == RX_DW3 || BUS_WIDTH == 64 && rx_state == RX_DW1);
wire rx_last_transfer = (pcie_len_dw_rb == 1);

assign m_al_rready = (~m_axis_tx_tvalid || m_axis_tx_tready);

always @( posedge clk ) begin
  if (!rst_n) begin
    rx_state           <= RX_RESET;
    m_axis_tx_tvalid   <= 1'b0;
    m_al_arvalid       <= 1'b0;
    pcie_req_processed <= 1'b0;
  end else begin
    if (m_al_arvalid && m_al_arready) begin
        pcie_len_dw_rd <= pcie_len_dw_rd - 1'b1;
        m_al_araddr    <= m_al_araddr + 1'b1;
        m_al_arvalid   <= (pcie_len_dw_rd != 1);
    end
    
    if (m_axis_tx_tvalid && m_axis_tx_tready) begin
        m_axis_tx_tvalid <= 1'b0;
        cc_sop           <= 1'b0;
    end
    
    if (pcie_req_processed && pcie_req_valid) begin
        pcie_req_processed <= 1'b0;
    end
  
    case (rx_state)
    RX_RESET: begin
        if (pcie_req_valid && ~pcie_req_processed && (~m_al_arvalid || m_al_arready) && (~m_axis_tx_tvalid || m_axis_tx_tready)) begin
            pcie_len_dw_rd <= pcie_len_dw;
            pcie_len_dw_rb <= pcie_len_dw;
            m_al_araddr    <= pcie_req_addr;
            m_al_arvalid   <= 1'b1;
            
            if (ULTRA_SCALE) begin
                // Completion header (3 DWs)
                m_axis_tx_tdata[6:0]   <= { pcie_req_addr[6:2], 2'b00 };
                m_axis_tx_tdata[7]     <= 1'b0;  //Reserved
                m_axis_tx_tdata[9:8]   <= 2'b00; //Address type
                m_axis_tx_tdata[15:10] <= 6'h0;
                m_axis_tx_tdata[28:16] <= { pcie_len_dw, 2'b00 };
                m_axis_tx_tdata[29]    <= 0;
                m_axis_tx_tdata[30]    <= 0;
                m_axis_tx_tdata[31]    <= 0;
                m_axis_tx_tdata[42:32] <= pcie_len_dw;
                m_axis_tx_tdata[45:43] <= 3'b000; // Successful completion
                m_axis_tx_tdata[46]    <= 1'b0;
                m_axis_tx_tdata[47]    <= 1'b0;
                m_axis_tx_tdata[63:48] <= pcie_req_id;
                m_axis_tx_tdata[71:64] <= pcie_tag;
                m_axis_tx_tdata[79:72] <= pcie_trg_func;
                m_axis_tx_tdata[87:80] <= 0; //Completer Bus Number
                m_axis_tx_tdata[88]    <= 1'b0;
                m_axis_tx_tdata[91:89] <= pcie_tc;
                m_axis_tx_tdata[94:92] <= pcie_attr;
                m_axis_tx_tdata[95]    <= 1'b0;
                
                m_axis_tx_tlast        <= 1'b0;
                cc_sop                 <= 1'b1;
                rx_state               <= RX_DW3;
                pcie_req_processed     <= !SYNC_READ_WRITE;
            end else begin
                m_axis_tx_tdata[63:32] <= { cfg_completer_id, 3'b000, 1'b0, { 2'b0, pcie_len_dw, 2'b0 }};
                m_axis_tx_tdata[31:0]  <= { 1'b0, CPL_DATA_FMT_TYPE, 1'b0, pcie_tc, 4'b0, 1'b0, 1'b0, pcie_attr[1:0], 2'b0, { 2'b0, pcie_len_dw } };
                m_axis_tx_tlast        <= 1'b0;
                m_axis_tx_tkeep   <= 2'b11;
                m_axis_tx_tvalid       <= 1'b1;
                rx_state               <= RX_HDR2;
            end
        end
    end
    
    RX_HDR2: begin
        if (m_al_rvalid && m_al_rready && !ULTRA_SCALE) begin
            m_axis_tx_tdata[63:0]  <= { swap_bdw(m_al_rdata),
                                        pcie_req_id, pcie_tag, 1'b0, pcie_req_addr[6:2], 2'b0 };
            m_axis_tx_tkeep   <= 2'b11;
            m_axis_tx_tvalid       <= 1'b1;
            
            pcie_len_dw_rb         <= pcie_len_dw_rb - 1'b1;
            m_axis_tx_tlast        <= rx_last_transfer;
            
            rx_state               <= rx_last_transfer ? RX_RESET : RX_DW0; 
            pcie_req_processed     <= !SYNC_READ_WRITE ? 1'b1 : rx_last_transfer ? 1'b1 : 1'b0; 
        end
    end
    
    default: begin
        if (m_al_rvalid && m_al_rready) begin
            
            case (rx_state)
            RX_DW0: begin m_axis_tx_tdata[31:0]    <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 1'b1; end
            RX_DW1: begin m_axis_tx_tdata[63:32]   <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 2'b11; end
            endcase
            
            if (BUS_WIDTH >= 128) case (rx_state)
            RX_DW2: begin m_axis_tx_tdata[95:64]   <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 3'b111; end
            RX_DW3: begin m_axis_tx_tdata[127:96]  <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 4'b1111; end
            endcase
            
            if (BUS_WIDTH >= 256) case (rx_state)
            RX_DW4: begin m_axis_tx_tdata[159:128] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 5'b11111; end
            RX_DW5: begin m_axis_tx_tdata[191:160] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 6'b111111; end
            RX_DW6: begin m_axis_tx_tdata[223:192] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 7'b1111111; end
            RX_DW7: begin m_axis_tx_tdata[255:224] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 8'b11111111; end
            endcase

            if (BUS_WIDTH >= 512) case (rx_state)
            RX_DW8:  begin m_axis_tx_tdata[287:256] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h01ff; end
            RX_DW9:  begin m_axis_tx_tdata[319:288] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h03ff; end
            RX_DW10: begin m_axis_tx_tdata[351:320] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h07ff; end
            RX_DW11: begin m_axis_tx_tdata[383:352] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h0fff; end
            RX_DW12: begin m_axis_tx_tdata[415:384] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h1fff; end
            RX_DW13: begin m_axis_tx_tdata[447:416] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h3fff; end
            RX_DW14: begin m_axis_tx_tdata[479:448] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'h7fff; end
            RX_DW15: begin m_axis_tx_tdata[511:480] <= swap_bdw(m_al_rdata); m_axis_tx_tkeep   <= 16'hffff; end
            endcase
            cc_eop_ptr         <= rx_state - RX_DW0;   // 512 CC is_eop0_ptr: last DW in the beat
            
            pcie_len_dw_rb     <= pcie_len_dw_rb - 1'b1;
            m_axis_tx_tlast    <= rx_last_transfer;
            pcie_req_processed <= 1'b0;
            
            if (rx_last_transfer) begin 
                m_axis_tx_tvalid   <= 1'b1;
                rx_state           <= RX_RESET;
                pcie_req_processed <= SYNC_READ_WRITE;
            end else if (rx_last_dw_in_lane) begin
                m_axis_tx_tvalid   <= 1'b1;
                rx_state           <= RX_DW0;
            end else begin
                rx_state           <= rx_state + 1'b1;
            end
        end
    end
    
    endcase

  end
end



endmodule

`default_nettype wire
