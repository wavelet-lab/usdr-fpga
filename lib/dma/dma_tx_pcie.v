// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// dma_tx_pcie: splits TX burst requests into PCIe memory reads (MRd)
//
// Takes one burst request at a time (s_rq, from circ_dma_tx_engine) and
// issues it to the PCIe mover (m_tcq, e.g. pcie_rq_rc_al_mem) as a sequence
// of MRds. Each MRd is at most the max read request size (cfg_max_req_sz),
// and the MRds are back to back in host memory and in the TX RAM. All MRds of
// one burst use one PCIe tag, taken from tag_allocator. When every MRd of a
// burst has terminated (m_tcq_c), the burst is reported done (m_rc) with its
// user tag, and its PCIe tag is returned to the allocator.
//
// Interfaces (addresses and lengths in words of 2^DATA_BITS bytes)
//   s_rq       burst request, AXI-S: valid and data held until ready.
//              s_rq_ready is a one-cycle pulse after the last MRd of the
//              burst was accepted.
//                loc_addr  TX RAM address, with wrap bit
//                bus_addr  host address
//                length    burst length - 1
//                tag       user tag, returned on m_rc
//   m_tcq      MRd to the mover: laddr (TX RAM), raddr (host), length - 1,
//              PCIe tag. AXI-S. m_tcq_valid is combinational.
//   m_tcq_c    termination of one MRd, with its PCIe tag: the mover sends
//              exactly one per accepted MRd, after its last CplD data was
//              written, in any order (also across the MRds of one tag).
//              Ready while no m_rc is waiting.
//   m_rc       burst done, user tag. Registered.
//   cfg_max_req_sz  0: 128 B, 1: 256 B, 2: 512 B, 3: 1 KiB, 4: 2 KiB,
//              5 and above: 4 KiB
//   USE_DATA_CREDITS: an MRd is issued only when the TX RAM has room for it
//              plus one max read request, relative to the FE read pointer
//              s_consume_ram_addr (256-byte units, with wrap bit). fifo_full
//              / fifo_used report it.
//   core_ready the reset sweep finished (tag allocator filled)
//
// Bookkeeping per PCIe tag (LUT RAMs, PCIE_TAG_BITS address):
//   req_progress    written at each MRd accept: { user tag, last MRd of the
//                   burst, MRd index in the burst }
//   req_completion  terminations processed so far for the tag
// A termination completes the burst when the tag's last MRd was issued and
// all of its MRds have terminated (index of the last MRd == terminations
// before this one); req_completion is then cleared, otherwise incremented.
//
// MRds are cut at cfg_max_req_sz from the start of the burst; there is no
// split at 4 KiB boundaries. MRds stay within a 4 KiB page as long as every
// burst starts at a multiple of the max read request size in host memory.
// That holds when a buffer is one burst from a page start (old-style
// interface, TX_EX_CORE = 0).
//
// Reset: rst is synchronous. After it, req_completion is cleared and the
// tag allocator is filled by a sweep of 2^PCIE_TAG_BITS cycles; core_ready
// follows.
//
// Known behaviour / limitations (see sym/dma_tx_wrapper/formal):
//   - rst does not gate m_tcq_valid: an MRd shown to the mover in the cycle
//     rst is set can still be accepted, and a pending one is withdrawn once
//     the registers reset. The 7-series mover allocates its tag and sends DW0
//     on valid alone, so the caller must not assert rst with an MRd pending.
//     (dma_tx_wrapper holds a pending MRd and asserts rst only after it was
//     taken.)
//   - MRds outstanding at rst terminate later with tags the new session may
//     reuse. The caller must not release rst before they all terminated.
//     (dma_tx_wrapper releases rst only once every MRd terminated.)
//   - Termination during the reset sweep is lost. For 2^PCIE_TAG_BITS
//     cycles after rst is released, the sweep owns the req_completion write
//     port, but m_tcq_cready stays set and m_tcq_valid is not held back:
//     the tag allocator offers tags from the first sweep cycles, so an MRd
//     can be issued a few cycles after rst. A termination processed before
//     the sweep ends loses its req_completion update, and the count it reads
//     may be one the sweep has not cleared yet. The burst's termination
//     count is then wrong; typically it stays one short: m_rc never comes
//     for the burst, its tag is never freed, and circ_dma_tx_engine waits
//     for that burst forever (TX stalls until the next stop / start).
//     Not seen in practice: it needs a burst request right after the start
//     (with dma_tx_wrapper: a CNF_T without a CNF_L after the start, since
//     CNF_L stalls until this sweep is done), and the termination to come
//     back within the sweep, 32 cycles with 32 tags, while a PCIe read round
//     trip takes 0.5 .. 1 us. Formal task "early" (completions at any time)
//     shows it and is expected to FAIL. Fix if ever needed: issue no MRd
//     before core_ready (gate m_tcq_valid with the sweep done; the tag
//     allocator fills in the same number of cycles).
//
`default_nettype none
module dma_tx_pcie #(
    parameter RAM_ADDR_WIDTH = 18,
    parameter BUS_ADDR_WIDTH = 32,
    parameter REQUEST_LEN_BITS = 12, //4KiB maximum request
    parameter DATA_BITS = 3,
    parameter USER_TAG_BITS = 6,
    parameter PCIE_TAG_BITS = 4,
    parameter ULTRA_SCALE = 0,
    parameter USE_DATA_CREDITS = 0
) (
    input wire clk,
    input wire rst,

    output wire core_ready,

    // for data credits calculations
    // TODO: add proper interface
    input wire   [RAM_ADDR_WIDTH:8]       s_consume_ram_addr,
    output wire                           fifo_full,
    output wire  [RAM_ADDR_WIDTH:8]       fifo_used,
    output wire  [PCIE_TAG_BITS:0]        pcie_tags_avail,
      
    // request
    input wire [RAM_ADDR_WIDTH  :DATA_BITS]   s_rq_loc_addr,
    input wire [BUS_ADDR_WIDTH-1:DATA_BITS]   s_rq_bus_addr,
    input wire [RAM_ADDR_WIDTH-1:DATA_BITS]   s_rq_length,
    input wire                            s_rq_valid,
    input wire  [USER_TAG_BITS-1:0]       s_rq_tag,
    output reg                            s_rq_ready,

    // competion
    output reg [USER_TAG_BITS-1:0]        m_rc_tag,
    output reg                            m_rc_valid,
    input wire                            m_rc_ready,
    
    input wire  [2:0]                     cfg_max_req_sz,

    // memory op request
    output wire                                 m_tcq_valid,
    input wire                                  m_tcq_ready,
    output wire [RAM_ADDR_WIDTH - 1:DATA_BITS]  m_tcq_laddr,
    output wire [BUS_ADDR_WIDTH - 1:DATA_BITS]  m_tcq_raddr,
    output wire [REQUEST_LEN_BITS - 1:DATA_BITS] m_tcq_length,
    output wire [PCIE_TAG_BITS-1:0]             m_tcq_tag,

    // Request termination, s_tcq_ctag can be reused
    input wire                                  m_tcq_cvalid,
    output wire                                 m_tcq_cready,
    input wire  [PCIE_TAG_BITS-1:0]             m_tcq_ctag
);

// cfg_max_req_sz
// 000 - 128
// 001 - 256
// 010 - 512
// 011 - 1024
// 100 - 2048
// 101 - 4096

wire [2:0]                         cfg_max_req_sz_d = (cfg_max_req_sz > 3'b101) ? 3'b101 : cfg_max_req_sz;
wire [RAM_ADDR_WIDTH-1:DATA_BITS]  pcie_max_req     = (1'b1 << (cfg_max_req_sz_d + 7 - DATA_BITS)) - 1'b1;

reg  [RAM_ADDR_WIDTH:DATA_BITS]    len_requested;
wire [RAM_ADDR_WIDTH:DATA_BITS]    len_requested_plus = len_requested + 1'b1;
wire [RAM_ADDR_WIDTH:DATA_BITS]    len_remaining = s_rq_length - len_requested_plus;
wire [RAM_ADDR_WIDTH-1:DATA_BITS]  len_pcie_req  = (len_remaining > pcie_max_req) ? pcie_max_req : len_remaining;
wire                               last_pcie_req = (len_remaining > pcie_max_req) ? 1'b0 : 1'b1;

reg [RAM_ADDR_WIDTH-1:7]           req_cnt;
wire                               tag_valid;

wire [RAM_ADDR_WIDTH:DATA_BITS]    m_tcq_laddr_e      = s_rq_loc_addr + len_requested_plus;
wire [RAM_ADDR_WIDTH-1:8]          cfg_max_req_sz_e   = (cfg_max_req_sz_d == 0) ? 1 : (1 << (cfg_max_req_sz_d - 1));
wire [RAM_ADDR_WIDTH:8]            loc_addr_available = s_consume_ram_addr - m_tcq_laddr_e[RAM_ADDR_WIDTH:8] - cfg_max_req_sz_e + ((1<<(RAM_ADDR_WIDTH-8)) - 1'b1);
assign                             fifo_full          = loc_addr_available[RAM_ADDR_WIDTH];
assign                             fifo_used          = m_tcq_laddr_e[RAM_ADDR_WIDTH:8] - s_consume_ram_addr;

always @(posedge clk) begin
    if (rst) begin
        s_rq_ready    <= 1'b0;
        len_requested <= ~0;
        req_cnt       <= 0;
    end else begin

        if (m_tcq_valid && m_tcq_ready) begin
            len_requested <= len_requested + len_pcie_req + 1'b1;
            req_cnt       <= req_cnt + 1'b1;
            if (last_pcie_req) begin
                s_rq_ready <= 1'b1;
            end
        end

        if (s_rq_ready) begin
            s_rq_ready    <= 1'b0;
            len_requested <= ~0;
            req_cnt       <= 0;
        end

    end
end

assign m_tcq_valid  = tag_valid && s_rq_valid && !s_rq_ready && (!USE_DATA_CREDITS || !fifo_full);
assign m_tcq_laddr  = m_tcq_laddr_e[RAM_ADDR_WIDTH-1:DATA_BITS];
assign m_tcq_raddr  = s_rq_bus_addr + len_requested_plus[RAM_ADDR_WIDTH-1:DATA_BITS];
assign m_tcq_length = len_pcie_req;

reg [PCIE_TAG_BITS-1:0] free_tag;

// No need to check ready, since we're pushing back allocated values from the pull
tag_allocator #(.PCIE_TAG_BITS(PCIE_TAG_BITS)) tag_alloc (
    .clk(clk),
    .rst(rst),

    .core_ready(core_ready),
    .notags(),
    .tag_fifo_used(pcie_tags_avail),

    .m_tag_alloc_data(m_tcq_tag),
    .m_tag_alloc_ready(s_rq_valid && s_rq_ready),
    .m_tag_alloc_valid(tag_valid),

    .s_tag_free_data(free_tag),
    .s_tag_free_valid(m_rc_valid && m_rc_ready),
    .s_tag_free_ready()
);

wire [RAM_ADDR_WIDTH-1:7] cpl_req_cnt;
wire [RAM_ADDR_WIDTH-1:7] cpl_prc_cnt;
wire                      cpl_req_fin;
wire [USER_TAG_BITS-1:0]  cpl_req_tag;

// Request progress:     f | cnt_req
ram_sxp #(
    .DATA_WIDTH( USER_TAG_BITS + 1 + (RAM_ADDR_WIDTH - 7) ),
    .ADDR_WIDTH(PCIE_TAG_BITS),
    .ULTRA_SCALE(ULTRA_SCALE),
    .MODE_SDP(1)
) req_progress (
   .wclk(clk),
   .we( m_tcq_valid && m_tcq_ready ),
   .waddr( m_tcq_tag ),
   .wdata( { s_rq_tag, last_pcie_req, req_cnt } ),

   .raddr( m_tcq_ctag ),
   .rdata( { cpl_req_tag, cpl_req_fin, cpl_req_cnt } )
);

assign m_tcq_cready = !m_rc_valid;

//Initial reset
reg [PCIE_TAG_BITS:0] reset_idx;
wire                  tag_reset_ready = reset_idx[PCIE_TAG_BITS];
always @(posedge clk) begin
    if (rst) begin
        reset_idx <= 0;
    end else begin
        if (!tag_reset_ready) begin
            reset_idx <= reset_idx + 1'b1;
        end
    end
end

wire completion_done = cpl_req_fin && (cpl_req_cnt == cpl_prc_cnt);

ram_sxp #(
    .DATA_WIDTH((RAM_ADDR_WIDTH - 7)),
    .ADDR_WIDTH(PCIE_TAG_BITS),
    .ULTRA_SCALE(ULTRA_SCALE),
    .MODE_SDP(1)
) req_completion (
   .wclk(clk),
   .we(    !tag_reset_ready || m_tcq_cvalid && m_tcq_cready ),
   .waddr( !tag_reset_ready ? reset_idx[PCIE_TAG_BITS-1:0] : m_tcq_ctag ),
   .wdata( !tag_reset_ready || completion_done ? 1'b0 : cpl_prc_cnt + 1'b1),

   .raddr( m_tcq_ctag ),
   .rdata( cpl_prc_cnt )
);

always @(posedge clk) begin
    if (rst) begin
        m_rc_valid   <= 1'b0;
    end else begin
        if (m_rc_valid && m_rc_ready) begin
            m_rc_valid   <= 1'b0;
        end

        if (m_tcq_cvalid && m_tcq_cready && completion_done) begin
            m_rc_valid <= 1'b1;
            m_rc_tag   <= cpl_req_tag;
            free_tag   <= m_tcq_ctag;
        end
    end
end



endmodule

`default_nettype wire
