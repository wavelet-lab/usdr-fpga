// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2026 Wavelet Lab
//
// USDR PROJECT
//
// Formal model of blk_mem_gen_usb (Xilinx Block Memory Generator, true dual
// port, independent clocks), configured as in the IP (hw/usdr/ip/...xci):
//   port A: 4096 x 8  (phy_clk, usb2_tran_if), read latency 1, WRITE_FIRST
//   port B: 1024 x 32 (clk, alrdwr_to_bram),   read latency 1, WRITE_FIRST
//   one write enable per port (web[0]; usb2_ulpi_usbeps drives 4 equal bits),
//   little endian: byte address 4w + i = bits [8i+7:8i] of word w.
// The output registers hold their value while the port is not enabled.
// Contents start arbitrary (the rings are written before they are read).
//
// Bounded storage (BMC): only 2^WIN_BITS words from the start of each ring
// the harness uses are stored (EP1 / EP3 OUT and IN rings of the
// usb2_ulpi_usbeps endpoint ROM); a read elsewhere returns anything and
// every access outside these windows raises fv_oob, which the harness
// asserts to be 0: a bounded run that would need more storage fails
// instead of passing on a wrong model.
//
// Clocking: the harness runs every flip-flop on the formal global clock with
// a clock enable per domain (formalff -declockgate); this model gets the
// global clock and the two port clock enables through probes connected in
// the .sby (fv_gclk, fv_tick_a, fv_tick_b), the memory array cannot be
// rewritten by -declockgate.
//
// CDC check (assert): with asynchronous clocks the BRAM gives no guarantee
// when both ports access the same location at (almost) the same time and
// one of them writes (collision: the read data, and in WRITE_FIRST mode
// possibly the written word, are undefined). The harness clock model only
// orders the clock edges; two edges in different steps may still be
// arbitrarily close. Two accesses to the same word, at least one a write,
// are safe only if the later one is separated from the earlier one by a
// full period of its own clock, i.e. its clock had an edge strictly between
// them. The check is done for one symbolic word fv_w (anyconst), so it
// covers every word.
module blk_mem_gen_usb #(
    parameter WIN_BITS = 5,                 // 32 words (128 bytes) per ring
    parameter [39:0] WIN_BASE = {10'd704, 10'd512, 10'd192, 10'd48}
    //  word address of: EP3 IN (2816), EP1 IN (2048), EP3 OUT (768), EP1 OUT (192)
) (
    input             clka,
    input             ena,
    input      [0:0]  wea,
    input      [11:0] addra,
    input      [7:0]  dina,
    output reg [7:0]  douta,

    input             clkb,
    input             enb,
    input      [3:0]  web,
    input      [9:0]  addrb,
    input      [31:0] dinb,
    output reg [31:0] doutb
);

(* keep *) wire fv_gclk;     // probes, connected in the .sby
(* keep *) wire fv_tick_a;   // phy_clk edge in this step
(* keep *) wire fv_tick_b;   // clk edge in this step

localparam WN = 1 << WIN_BITS;
reg [31:0] mem [0:4 * WN - 1];

// window index of a word address: {window, offset}, hit
function [WIN_BITS + 2:0] win(input [9:0] a);
  integer i;
  reg [9:0] o;
  begin
    win = 0;
    for (i = 0; i < 4; i = i + 1) begin
      o = a - WIN_BASE[10 * i +: 10];
      if (a >= WIN_BASE[10 * i +: 10] && o < WN)
        win = {1'b1, i[1:0], o[WIN_BITS - 1:0]};
    end
  end
endfunction

(* anyseq *) wire [31:0] fv_any_a, fv_any_b;
wire [9:0]  wa    = addra[11:2];
wire [1:0]  la    = addra[1:0];
wire [WIN_BITS + 2:0] xa = win(wa);
wire [WIN_BITS + 2:0] xb = win(addrb);
wire        we_a  = fv_tick_a && ena && wea[0] && xa[WIN_BITS + 2];
wire        we_b  = fv_tick_b && enb && web[0] && xb[WIN_BITS + 2];
wire [31:0] rd_a  = xa[WIN_BITS + 2] ? mem[xa[WIN_BITS + 1:0]] : fv_any_a;
wire [31:0] rd_b  = xb[WIN_BITS + 2] ? mem[xb[WIN_BITS + 1:0]] : fv_any_b;
(* keep *) wire fv_oob = (fv_tick_a && ena && !xa[WIN_BITS + 2]) ||
                         (fv_tick_b && enb && !xb[WIN_BITS + 2]);

always @(posedge fv_gclk) begin
  if (we_a) mem[xa[WIN_BITS + 1:0]][8 * la +: 8] <= dina;
  if (we_b) mem[xb[WIN_BITS + 1:0]] <= dinb;
  if (fv_tick_a && ena) douta <= wea[0] ? dina : rd_a[8 * la +: 8];
  if (fv_tick_b && enb) doutb <= web[0] ? dinb : rd_b;
end

// ------------------------------------------------------------ collision
(* anyconst *) reg [9:0] fv_w;
wire acc_a = fv_tick_a && ena && (wa == fv_w);
wire acc_b = fv_tick_b && enb && (addrb == fv_w);
reg  pend_a = 1'b0, pend_a_wr = 1'b0;     // A touched fv_w, clk had no edge since
reg  pend_b = 1'b0, pend_b_wr = 1'b0;     // B touched fv_w, phy_clk had no edge since
always @(posedge fv_gclk) begin
  pend_a    <= acc_a || (pend_a && !fv_tick_b);
  pend_a_wr <= (acc_a && wea[0]) || (pend_a && pend_a_wr && !fv_tick_b);
  pend_b    <= acc_b || (pend_b && !fv_tick_a);
  pend_b_wr <= (acc_b && web[0]) || (pend_b && pend_b_wr && !fv_tick_a);
end
(* keep *) wire fv_collision =
    (acc_a && acc_b && (wea[0] || web[0])) ||
    (acc_b && pend_a && (pend_a_wr || web[0])) ||
    (acc_a && pend_b && (pend_b_wr || wea[0]));

endmodule
