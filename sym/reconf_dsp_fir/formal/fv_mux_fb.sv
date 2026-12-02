// SPDX-License-Identifier: CERN-OHL-P
//
// Formal check of the P feedback through CREG in dsp48e1_pipeline / dsp48e2_pipeline
// with time-multiplexed channels (FB_DEPTH = NC > 1).
//
// The wrapper (real RTL) drives a DSP48 stand-in (fv_dsp48_stub.v). Ops are issued with
// arbitrary gaps (NO_STALL=1: pipeline keeps moving, bubbles; NO_STALL=0: pipeline stalls
// with the issue), consecutive ops belong to consecutive channels, and each instruction
// (op type) is issued NC times like in reconf_dsp_fir. A reference with one P register
// per channel computes the expected result of every op; each P capture of the DSP must
// match it.
//   op 0  ADpBx        P = M                       (starts a sum)
//   op 1  CADpBxp      P = C + M                   (C data)
//   op 2  PADpBxp      P = P[ch] + M
//   op 3  PIp          P = P[ch] + PCIN            (7-series)
//         PIADpBxpp    P = P[ch] + PCIN + M        (UltraScale)
// With NC = 1 the wrapper gets the original encodings (Z/X/W = P) and fb = 0.
// FBW = feedback width (FB_WIDTH): the reference keeps full precision and the check is on
// P[FBW-1:0]; a small FBW (e.g. 8) makes the true sums exceed the kept width.
module fv_mux_fb #(
	parameter US = 0,
	parameter NC = 2,
	parameter NO_STALL = 1,
	parameter MUT = 0,        // 1: tap one op off (must fail)
	parameter FBW = 48
)(
	input        clk,
	input        issue,
	input  [1:0] nxt_op,      // op of the next instruction
	input  [3:0] a4, d4, b4,  // operands of this issue
	input [47:0] pcin
);
localparam MB = (NC == 4) ? 2 : (NC == 2) ? 1 : 0;
localparam CW = (MB > 0) ? MB : 1;
(* anyconst *) reg [3:0] c4;
wire [47:0] cdata = {{44{c4[3]}}, c4};

// one reset cycle at the start, as in reconf_dsp_fir (clears the wrapper's stage valids)
reg rst = 1'b1;
always @(posedge clk) rst <= 1'b0;
always @(*) if (rst) assume (!issue);

// instruction register: op held for NC issues; the first instruction starts a sum
reg [1:0]    op = 0;
reg [CW-1:0] ch = 0;
reg          first = 1'b1;
always @(posedge clk) begin
	if (issue) begin
		ch <= (MB == 0) ? 1'b0 : ch + 1'b1;
		if (MB == 0 || ch == NC - 1) begin
			op    <= nxt_op;
			first <= 1'b0;
		end
	end
end
always @(*) if (first) assume (op[1] == 1'b0);

// encodings: elem DSP_ALL_CMDS (NC == 1) / DSP_ALL_CMDS_FB (NC > 1)
localparam [16:0] ADpBx     = 17'b00_0_0000101_0000_010;
localparam [16:0] CADpBxp   = 17'b00_0_0110101_0000_010;
localparam [16:0] PADpBxp   = (NC > 1) ? 17'b00_0_0110101_0000_010 : 17'b00_0_0100101_0000_010;
localparam [16:0] PIp       = (NC > 1) ? 17'b00_0_0011100_0000_001 : 17'b00_0_0010010_0000_001;
localparam [16:0] PIADpBxpp = (NC > 1) ? 17'b11_0_0010101_0000_010 : 17'b01_0_0010101_0000_010;
wire [16:0] cmd = (op == 0) ? ADpBx : (op == 1) ? CADpBxp : (op == 2) ? PADpBxp : (US ? PIADpBxpp : PIp);
wire        fb  = (NC > 1) && op[1];

wire [29:0] a = {{26{a4[3]}}, a4};
wire [26:0] d = {{23{d4[3]}}, d4};
wire [17:0] b = {{14{b4[3]}}, b4};

wire [47:0] p;
wire [3:0]  sv;
generate
if (US) begin : g_e2
	dsp48e2_pipeline #(.NO_STALL(NO_STALL), .FB_DEPTH(NC), .FB_WIDTH(FBW)) dut (
		.clk(clk), .rst(rst), .s_stall_n(issue),
		.s_adb_data({a, d, b}), .s_adb_valid(issue), .s_adb_cmd(cmd), .s_adb_tag(1'b0), .s_adb_fb(fb),
		.s_c_data(cdata), .s_c_valid(sv[2]),
		.m_p_data(p), .m_p_valid(), .m_p_tag(), .m_p_tv(), .m_p_tready(1'b1), .m_p_svalid(sv),
		.dspcasc_p_o(), .dspcasc_p_i(pcin));
end else begin : g_e1
	dsp48e1_pipeline #(.NO_STALL(NO_STALL), .FB_DEPTH(NC), .FB_WIDTH(FBW)) dut (
		.clk(clk), .rst(rst), .s_stall_n(issue),
		.s_adb_data({a, d[24:0], b}), .s_adb_valid(issue), .s_adb_cmd(cmd[14:0]), .s_adb_tag(1'b0), .s_adb_fb(fb),
		.s_c_data(cdata), .s_c_valid(sv[2]),
		.m_p_data(p), .m_p_valid(), .m_p_tag(), .m_p_tv(), .m_p_tready(1'b1), .m_p_svalid(sv),
		.dspcasc_p_o(), .dspcasc_p_i(pcin));
end
endgenerate

// reference: queue of issued ops {op, M}, per-channel P
wire [47:0] m_now = {{44{d4[3]}}, d4} + {{44{a4[3]}}, a4} + {{44{b4[3]}}, b4};
reg  [1:0]  q_op [0:7];
reg  [47:0] q_m  [0:7];
reg  [2:0]  q_wr = 0, q_rd = 0;
reg  [47:0] lastp [0:3];
reg  [CW-1:0] cap_ch = 0;
reg  [47:0] exp_q = 0;
reg         chk = 1'b0;
wire        cap = !rst && (NO_STALL || issue) && sv[3];

wire [1:0]  h_op = q_op[q_rd];
wire [47:0] h_m  = q_m[q_rd];
wire [47:0] prev = MUT ? lastp[(cap_ch + 1) % NC] : lastp[cap_ch];
wire [47:0] expv = (h_op == 0) ? h_m :
                   (h_op == 1) ? cdata + h_m :
                   (h_op == 2) ? prev + h_m :
                   US ? prev + pcin + h_m : prev + pcin;
always @(posedge clk) begin
	chk <= 1'b0;
	if (issue) begin
		q_op[q_wr] <= op;
		q_m[q_wr]  <= m_now;
		q_wr       <= q_wr + 1'b1;
	end
	if (cap) begin
		q_rd          <= q_rd + 1'b1;
		lastp[cap_ch] <= expv;
		cap_ch        <= (MB == 0) ? 1'b0 : cap_ch + 1'b1;
		exp_q         <= expv;
		chk           <= 1'b1;
	end
end
always @(*) if (chk) assert (p[FBW-1:0] == exp_q[FBW-1:0]);

// sanity: at most 4 ops in flight, and a capture never runs ahead of the issues
always @(*) assert ((q_wr - q_rd) <= 3'd5);

endmodule
