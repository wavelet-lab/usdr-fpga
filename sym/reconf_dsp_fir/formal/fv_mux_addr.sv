// SPDX-License-Identifier: CERN-OHL-P
//
// Formal check of the reconf_dsp_elem delay-line addressing with time-multiplexed
// channels (MULTIPLEX_BITS > 0).
//
// DUT: srl_ra of depth 2^AB * NC, addressed {a, load ? '1 : ~ch} exactly as in
// reconf_dsp_elem. Reference: NC independent 2^AB-deep shift registers, one per channel.
// Every instruction (load bit + read address, arbitrary) is issued NC times, once per
// channel in order 0..NC-1, with arbitrary stalls in between. At every issue the
// multiplexed read must equal sample a of the issuing channel's own history.
module fv_mux_addr #(
	parameter MB = 1,     // channels = 2^MB
	parameter AB = 4,     // address bits of one channel's line (PA/PD: 5, PC: 4)
	parameter W  = 2,     // sample width
	parameter MUT = 0     // 1: wrong offset ({a, ch}), must fail (checks the harness is not vacuous)
)(
	input          clk,
	input          issue,     // instruction issued this cycle (one channel)
	input          nxt_load,  // fields of the next instruction
	input [AB-1:0] nxt_addr,
	input [W-1:0]  din        // sample loaded by this issue
);
localparam NC = 1 << MB;
localparam D  = 1 << AB;

// instruction register: fields held for the NC issues of one instruction
reg          ld = 1'b0;
reg [AB-1:0] ad = 0;
reg [MB-1:0] ch = 0;
always @(posedge clk) begin
	if (issue) begin
		ch <= ch + 1'b1;
		if (ch == NC - 1) begin
			ld <= nxt_load;
			ad <= nxt_addr;
		end
	end
end

wire [AB+MB-1:0] addr_x = MUT ? { ad, ch } : { ad, ld ? {MB{1'b1}} : ~ch };
wire [W-1:0]     q;

srl_ra #(.WIDTH(W), .DEEP(D * NC)) dut (
	.clk(clk), .we(issue && ld), .data_i(din),
	.addr_i(addr_x), .data_o(q), .ce(1'b0), .rstq(1'b0), .dataq_o(), .datasrl_o()
);

// reference: one shift register per channel
reg [W*D-1:0] ref_line [0:NC-1];
integer k;
initial for (k = 0; k < NC; k = k + 1) ref_line[k] = 0;
always @(posedge clk) begin
	if (issue && ld)
		ref_line[ch] <= { ref_line[ch][W*(D-1)-1:0], din };
end
wire [W*D-1:0] cur_line = ref_line[ch];
wire [W-1:0]   ref_q    = cur_line[W*ad +: W];

always @(*) begin
	if (issue)
		assert (q == ref_q);
end

endmodule
