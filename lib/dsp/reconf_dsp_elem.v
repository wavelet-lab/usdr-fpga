// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
//
`default_nettype none
module reconf_dsp_elem #(
	parameter CHANS = 1,
	parameter WIDTH = 16,
	parameter OWIDTH = 16,
	parameter WIDTH_B = 18,
	parameter WIDTH_C = 48,
	parameter WIDTH_P = 48,
	parameter FIFO_PA_BITS = 5,
	parameter FIFO_PD_BITS = 5,
	parameter FIFO_PF_BITS = 5,
	parameter DSP_C_P = 1,
	parameter CMD_WIDTH = 3,
	parameter FIFO_PIPELINE = 1,
	parameter C_PIPELINE = 1,
	parameter DSP_ID = 1,
	parameter EXT_STALL = 0,
	parameter BACKPRESSURE = 0,
	parameter LAST = 0,
	parameter ULTRA_SCALE = 0,
	parameter ROUNDING = 0,
	parameter SAT_WIDTH = 0,     // >0: saturate the output to SAT_WIDTH bits (sign-extended back to OWIDTH)
	parameter MUX_BITS = 0,      // 2^MUX_BITS time-multiplexed channels (each instruction issued once per channel)
	parameter MUX_FB_WIDTH = 48, // P feedback width with MUX_BITS > 0 (dsp48e*_pipeline FB_WIDTH)
	parameter MUX_CW = (MUX_BITS > 0) ? MUX_BITS : 1
)(
	input wire rst,
	input wire clk,

	// Data stream input
	input wire [WIDTH * CHANS - 1:0]   din_data,
	input wire                         din_valid,
	output wire                        din_ready,

	// Data stream output
	output wire [OWIDTH * CHANS - 1:0]     dout_data,
	output wire  [MUX_CW - 1:0]        dout_chan,  // channel of dout_data (MUX_BITS > 0)
	output wire                        dout_valid,
	input wire                         dout_ready,

	// Const / Data stream
	input wire [WIDTH_B * CHANS - 1:0] dbin_data,
	//input                            dbin_valid

	// PCIN / PCOUT cascase
	input wire [WIDTH_P * CHANS - 1:0] pcin_data,
	output wire [WIDTH_P * CHANS - 1:0] pcout_data,

	// Execution / control / configuration
	input wire [FIFO_PA_BITS-1:0]  exe_faa,  // Address from PA stack register file
	input wire [FIFO_PD_BITS-1:0]  exe_fad,  // Address from PD stack register file
	input wire [FIFO_PF_BITS-1:0]  exe_fac,  // Address from PC stack register file
	input wire                     exe_pa_l, // Load din_data into PA stack register
	input wire                     exe_pd_l, // Load din_data into PD stack register
	input wire                     exe_pc_l, // Load din_data into PC stack register
	input wire                     exe_pi_r, // Signal to consume ( put ready )
	input wire                     exe_pp_l, // Push data signal to the next stage
	input wire [CMD_WIDTH-1:0]     exe_cmd,
	input wire [MUX_CW-1:0]        exe_sel_ad, // delay-line offset for PA/PD: PADL ? '1 : ~channel (MUX_BITS > 0)
	input wire [MUX_CW-1:0]        exe_sel_c,  // delay-line offset for PC:    PCL  ? '1 : ~channel
	input wire                     exe_cfg_omux,

	input wire                     exe_cin_ready,
	output wire                    exe_cout_ready,

    output wire                    exe_ready, // 1 -- means command accepted and PC need to be updated

	output wire                    alarm_ovf
);

// Overall pipeline stages
localparam C_PIPELINE_NOE2 = 0;
localparam STAGES = 5;

//////////////////////////////
// P = 0    + (A + D) * B
// P = C    + (A + D) * B
// P = P    + (A + D) * B
// P = Pcin + (A + D) * B
// P = P + PCIN             |   Pcin + (A + D) * B + P
// P = 0 + A*B
// P = C + PCIN
// P = P + C
//////////////////////////////

localparam [16:0]
	DSP_OP_ADpBx     = 17'b00_0_0000101_0000_010,
	DSP_OP_CADpBxp   = 17'b00_0_0110101_0000_010 | ((ROUNDING != 0) ? 17'h04000 : 17'h0), // bit 14 = round -> CARRYIN
	DSP_OP_PADpBxp   = 17'b00_0_0100101_0000_010,
	DSP_OP_IADpBxp   = 17'b00_0_0010101_0000_010,
	DSP_OP_PIp       = 17'b00_0_0010010_0000_001,
	DSP_OP_ABx       = 17'b00_0_0000101_0000_000,
	DSP_OP_CIp       = 17'b00_0_0011100_0000_001,
	DSP_OP_PCp       = 17'b00_0_0001110_0000_001,
	DSP_OP_PIADpBxpp = 17'b01_0_0010101_0000_010, //Available only on UltraScale devices
	DSP_OP_RADpBx    = 17'b00_1_0110101_0000_010; // P = RND + (A+D)*B: Z = C with data part zeroed, C[15:0] = FFFF, CARRYIN = 1

// Time-multiplexed channels: ops that accumulate on P (PADpBxp: Z=P, PIp: X=P,
// PIADpBxpp: W=P) take their channel's previous P through C instead (see dsp48e*_pipeline
// FB_DEPTH). Same results, P is just routed through CREG.
localparam [16:0]
	DSP_OP_PADpBxp_FB   = 17'b00_0_0110101_0000_010, // P = C(fb) + (A+D)*B
	DSP_OP_PIp_FB       = 17'b00_0_0011100_0000_001, // P = C(fb) + PCIN       (= CIp)
	DSP_OP_PIADpBxpp_FB = 17'b11_0_0010101_0000_010; // P = C(fb) + PCIN + (A+D)*B, W = C

// ADpBx -> RADpBx overlay: Z mux = C, CARRYIN = 1
localparam [16:0] DSP_OP_RND_OVL = DSP_OP_RADpBx & ~DSP_OP_ADpBx;

localparam CMD_WIDTH_EX = 3;


localparam [17 * (1 << CMD_WIDTH_EX) - 1 : 0] DSP_ALL_CMDS = { DSP_OP_PCp,     DSP_OP_CIp,     DSP_OP_ABx,         ULTRA_SCALE ? DSP_OP_PIADpBxpp : DSP_OP_PIp,
                                                               DSP_OP_IADpBxp, DSP_OP_PADpBxp, DSP_OP_CADpBxp, DSP_OP_ADpBx };

localparam [17 * (1 << CMD_WIDTH_EX) - 1 : 0] DSP_ALL_CMDS_FB = { DSP_OP_PCp,  DSP_OP_CIp,     DSP_OP_ABx,         ULTRA_SCALE ? DSP_OP_PIADpBxpp_FB : DSP_OP_PIp_FB,
                                                               DSP_OP_IADpBxp, DSP_OP_PADpBxp_FB, DSP_OP_CADpBxp, DSP_OP_ADpBx };
localparam [(1 << CMD_WIDTH_EX) - 1 : 0]      DSP_FB_OP    = { 1'b0,           1'b0,           1'b0,           1'b1,
                                                               1'b0,           1'b1,           1'b0,           1'b0  };

localparam [(1 << CMD_WIDTH_EX) - 1 : 0]      DSP_LOAD_C   = { 1'b1,           1'b1,           1'b0,           1'b0,
                                                               1'b0,           1'b0,           1'b1,           1'b0  };
localparam [(1 << CMD_WIDTH_EX) - 1 : 0]      DSP_LOAD_AD  = { 1'b0,           1'b0,           1'b1,           ULTRA_SCALE ? 1'b1             : 1'b0,
                                                               1'b1,           1'b1,           1'b1,           1'b1  };


// Wait for data to be availble
wire wait_data_n  = exe_ready;
wire pa_we        = exe_pa_l;
wire pd_we        = exe_pd_l;
wire pf_we        = exe_pc_l;

//
// pa
// pd
// dsp_cmd
//

// Port A, C, D (FIFO)
wire [WIDTH * CHANS - 1:0]   pa_data_q;
wire [WIDTH * CHANS - 1:0]   pd_data_q;
wire [WIDTH * CHANS - 1:0]   pf_data_q;
wire [WIDTH * CHANS - 1:0]   pa_data_f;
wire [WIDTH * CHANS - 1:0]   pd_data_f;
wire [WIDTH * CHANS - 1:0]   pf_data_f;
wire [WIDTH * CHANS - 1:0]   pa_data = (FIFO_PIPELINE) ? pa_data_q : pa_data_f;
wire [WIDTH * CHANS - 1:0]   pd_data = (FIFO_PIPELINE) ? pd_data_q : pd_data_f;
wire [WIDTH * CHANS - 1:0]   pf_data = (FIFO_PIPELINE) ? pf_data_q : pf_data_f;

// DSP result out (conct.)
wire [WIDTH * CHANS - 1:0]   o_data;

localparam FIFO_PA = 1 << FIFO_PA_BITS;
localparam FIFO_PD = 1 << FIFO_PD_BITS;
localparam FIFO_PF = 1 << FIFO_PF_BITS;

wire [FIFO_PA_BITS-1:0] pa_addr = exe_faa;
wire [FIFO_PD_BITS-1:0] pd_addr = exe_fad;
wire [FIFO_PF_BITS-1:0] pf_addr = exe_fac;

// Delay-line addressing with 2^MUX_BITS interleaved channels. All channels run the same
// instruction, one after the other, so between two loads of one channel every other
// channel loads exactly once: sample k of channel c sits at k * NC + offset. At the read
// (before this instruction's own load) the offset is NC-1 when the instruction loads the
// line (channels 0..c-1 have just loaded, c+1..NC-1 loaded last time) and NC-1-c = ~c
// when it does not. The offsets come registered from the sequencer (exe_sel_*).
localparam NC = 1 << MUX_BITS;
wire [FIFO_PA_BITS+MUX_BITS-1:0] pa_addr_x;
wire [FIFO_PD_BITS+MUX_BITS-1:0] pd_addr_x;
wire [FIFO_PF_BITS+MUX_BITS-1:0] pf_addr_x;
generate
if (MUX_BITS > 0) begin : g_mux_addr
	assign pa_addr_x = { pa_addr, exe_sel_ad[MUX_BITS-1:0] };
	assign pd_addr_x = { pd_addr, exe_sel_ad[MUX_BITS-1:0] };
	assign pf_addr_x = { pf_addr, exe_sel_c[MUX_BITS-1:0] };
end else begin : g_addr
	assign pa_addr_x = pa_addr;
	assign pd_addr_x = pd_addr;
	assign pf_addr_x = pf_addr;
end
endgenerate


wire [CMD_WIDTH_EX - 1:0] exe_cmd_ex = (CMD_WIDTH >= CMD_WIDTH_EX) ? exe_cmd : (exe_cmd != 3 || ~pf_addr[0] ? {1'b0, exe_cmd } : 4);
reg [CMD_WIDTH_EX - 1:0]  dsp_cmd_s0;
always @(posedge clk) begin
  if (wait_data_n) begin
  	dsp_cmd_s0 <= exe_cmd_ex;
  end
end
wire [CMD_WIDTH_EX - 1:0]   dsp_cmd_raw = (FIFO_PIPELINE) ? dsp_cmd_s0 : exe_cmd_ex;
wire [16:0]                 dsp_cmd_tab;

// Rounded ADpBx (RADpBx) is encoded as ADpBx with C address 1; the stock compiler always
// emits C address 0 for ADpBx, so old tables never hit it. Decoded into its own flop so the
// command register and the sequencer outputs keep their original fan-out.
wire                        rnd_cmd = (ROUNDING != 0) && (exe_cmd_ex == 0) && (pf_addr[1:0] == 2'b01);
reg                         rnd_s0;
always @(posedge clk) begin
  if (wait_data_n) begin
  	rnd_s0 <= rnd_cmd;
  end
end
wire                        rnd_raw = (FIFO_PIPELINE) ? rnd_s0 : rnd_cmd;

genvar i;
generate
for (i = 0; i < 17; i = i + 1) begin
	assign dsp_cmd_tab[i] = (MUX_BITS > 0) ? DSP_ALL_CMDS_FB[17 * dsp_cmd_raw + i] : DSP_ALL_CMDS[17 * dsp_cmd_raw + i];
end
endgenerate
wire [16:0]                 dsp_cmd = dsp_cmd_tab | (rnd_raw ? DSP_OP_RND_OVL : 17'h0);
wire                        dsp_fb  = (MUX_BITS > 0) && DSP_FB_OP[dsp_cmd_raw];

localparam LOAD_NCOND = 1'b0;
wire ce_pad = wait_data_n && (LOAD_NCOND || DSP_LOAD_AD[exe_cmd_ex]);
wire ca_pac = wait_data_n && (LOAD_NCOND || DSP_LOAD_C[exe_cmd_ex]);

srl_ra #(.WIDTH(CHANS*WIDTH), .DEEP(FIFO_PA * NC)) in_pa (
	.clk(clk), .we(wait_data_n && pa_we), .data_i(din_data),
	.addr_i(pa_addr_x), .data_o(pa_data_f), .ce(ce_pad), .rstq(1'b0), .dataq_o(pa_data_q), .datasrl_o()
);

srl_ra #(.WIDTH(CHANS*WIDTH), .DEEP(FIFO_PD * NC)) in_pd (
	.clk(clk), .we(wait_data_n && pd_we), .data_i(din_data),
	.addr_i(pd_addr_x), .data_o(pd_data_f), .ce(ce_pad), .rstq(1'b0), .dataq_o(pd_data_q), .datasrl_o()
);


wire [WIDTH * CHANS - 1:0]   pc_data;
wire [4 * CHANS - 1:0]       dsp_p_svalid;
generate
if (DSP_C_P) begin
srl_ra #(.WIDTH(CHANS*WIDTH), .DEEP(FIFO_PF * NC)) in_pf (
	.clk(clk), .we(wait_data_n && pf_we), .data_i(din_data),
	.addr_i(pf_addr_x), .data_o(pf_data_f), .ce(ca_pac), .rstq(1'b0), .dataq_o(pf_data_q), .datasrl_o()
);

reg [WIDTH * CHANS - 1:0]   pc_data_s0;
always @(posedge clk) begin
  if (wait_data_n) begin
  	pc_data_s0 <= pf_data;
  end
end
wire [WIDTH * CHANS - 1:0]  pc_data_l = (C_PIPELINE) ? pc_data_s0 : pf_data;

reg [WIDTH * CHANS - 1:0]   pc_data_d0;
reg [WIDTH * CHANS - 1:0]   pc_data_d1;
// Delay the C operand so it reaches CREG together with its instruction (DSP stage e2).
// d0 captures on issue (same as the A/D/B operand registers). d1 must follow the DSP
// pipeline: with BACKPRESSURE=1 (stalling DSP) it advances only on issue; with
// BACKPRESSURE=0 (NO_STALL DSP) the pipeline advances every clock, so d1 must too.
// Otherwise, when an issue is followed by a stall cycle, svalid[1] and wait_data_n are
// never high together and CREG keeps a stale value.
always @(posedge clk) begin
  if (wait_data_n && dsp_p_svalid[0])
  	pc_data_d0 <= rnd_raw ? {(WIDTH * CHANS){1'b0}} : pf_data;
  if ((wait_data_n || !BACKPRESSURE) && dsp_p_svalid[1])
  	pc_data_d1 <= pc_data_d0;
end
assign pc_data = (C_PIPELINE_NOE2) ? pc_data_l : pc_data_d1;
end else begin
    assign pc_data      = {(WIDTH * CHANS){1'b0}};
end
endgenerate

reg [WIDTH_B * CHANS - 1:0]   pb_data_s0;
always @(posedge clk) begin
  if (wait_data_n) begin
  	pb_data_s0 <= dbin_data;
  end
end
wire [WIDTH_B * CHANS - 1:0]   pb_data = (FIFO_PIPELINE) ? pb_data_s0 : dbin_data;


// Propagation of data output valid signal over the pipeline
reg  data_valid_strobe;
always @(posedge clk) begin
  if (rst) begin
  	data_valid_strobe <= 0;
  end else if (wait_data_n) begin
  	data_valid_strobe <= exe_pp_l;
  end
end

wire dsp_tag =  (FIFO_PIPELINE) ? data_valid_strobe : exe_pp_l;

localparam DSP_WIDTH_PA = 30;
localparam DSP_WIDTH_PD = ULTRA_SCALE ? 27 : 25;
localparam DSP_WIDTH_PB = 18;
localparam DSP_WIDTH_PC = 48;
localparam DSP_WIDTH_PP = 48;

wire [CHANS-1:0] dsp_ovalid_data;
wire [CHANS-1:0] dsp_out_tag;
wire [CHANS-1:0] dsp_ovt;
wire             data_oready;

genvar ch;
generate
for (ch = 0; ch < CHANS; ch = ch + 1) begin: gen_dsp

wire [DSP_WIDTH_PA-1:0] dsp_a = { {(DSP_WIDTH_PA - WIDTH){pa_data[WIDTH * (ch + 1) - 1]}}, pa_data[WIDTH * (ch + 1) - 1:WIDTH * ch] };
wire [DSP_WIDTH_PD-1:0] dsp_d = { {(DSP_WIDTH_PD - WIDTH){pd_data[WIDTH * (ch + 1) - 1]}}, pd_data[WIDTH * (ch + 1) - 1:WIDTH * ch] };
// C = x*2^16 (centre tap 0.5*x); with ROUNDING the free low bits carry 2^16-1, and the
// CARRYIN of the C ops completes it to 2^16 = 0.5 output LSB (round half up at P[16]).
wire [DSP_WIDTH_PC-1:0] dsp_c = (DSP_C_P || ROUNDING || MUX_BITS > 0) ? { {(DSP_WIDTH_PC - WIDTH - WIDTH_B + 2){pc_data[WIDTH * (ch + 1) - 1]}}, pc_data[WIDTH * (ch + 1) - 1:WIDTH * ch], {(WIDTH_B-2){ROUNDING != 0}} } : 48'hxxxx_xxxx_xxxx;

wire [DSP_WIDTH_PB-1:0] dsp_b = { {(DSP_WIDTH_PB - WIDTH_B + 1){pb_data[WIDTH_B * (ch + 1) - 1]}}, pb_data[WIDTH_B * (ch + 1) - 2:WIDTH_B * ch] };
wire [DSP_WIDTH_PP-1:0] dsp_out_data;

// DSP function pipeline:
// 0:
//   tmp_a  <= pa
//   tmp_d  <= pd
//   tmp_b0 <= pb
// 1:
//   tmp_ad <= pa + pd
//   tmp_b1 <= tmp_b0
// 2:
//   tmp_c  <= pc
//   tmp_m  <= tmp_ad * tmp_b1
// 3:
//   tmp_p  <= pcin/c/m

if (ULTRA_SCALE) begin
dsp48e2_pipeline #(.ID(DSP_ID), .NO_STALL(!BACKPRESSURE), .FB_DEPTH(NC), .FB_WIDTH(MUX_FB_WIDTH)) dsp(
	.clk(clk),
	.rst(rst),

	.s_stall_n(wait_data_n),

	.s_adb_data({dsp_a, dsp_d, dsp_b}),
	.s_adb_valid(wait_data_n),
	.s_adb_cmd(dsp_cmd[16:0]),
	.s_adb_tag(dsp_tag),
	.s_adb_fb(dsp_fb),

	// Async C update
	.s_c_data(dsp_c),
	.s_c_valid((DSP_C_P) ? dsp_p_svalid[2] : (ROUNDING != 0)),

	.m_p_data(dsp_out_data),
	.m_p_valid(dsp_ovalid_data[ch]),
	.m_p_tag(dsp_out_tag[ch]),
	.m_p_tv(dsp_ovt[ch]),
	.m_p_tready(data_oready),

	.m_p_svalid(dsp_p_svalid[4 * (ch + 1) - 1 : 4 * ch]),

	// Cascase
	.dspcasc_p_o( pcout_data[WIDTH_P * (ch + 1) - 1 : WIDTH_P * ch] ),
	.dspcasc_p_i( pcin_data[WIDTH_P * (ch + 1) - 1 : WIDTH_P * ch] )
);
end else begin
dsp48e1_pipeline #(.ID(DSP_ID), .NO_STALL(!BACKPRESSURE), .FB_DEPTH(NC), .FB_WIDTH(MUX_FB_WIDTH)) dsp(
	.clk(clk),
	.rst(rst),

	.s_stall_n(wait_data_n),

	.s_adb_data({dsp_a, dsp_d, dsp_b}),
	.s_adb_valid(wait_data_n),
	.s_adb_cmd(dsp_cmd[14:0]),
	.s_adb_tag(dsp_tag),
	.s_adb_fb(dsp_fb),

	// Async C update
	.s_c_data(dsp_c),
	.s_c_valid((DSP_C_P) ? dsp_p_svalid[2] : (ROUNDING != 0)),

	.m_p_data(dsp_out_data),
	.m_p_valid(dsp_ovalid_data[ch]),
	.m_p_tag(dsp_out_tag[ch]),
	.m_p_tv(dsp_ovt[ch]),
	.m_p_tready(data_oready),

	.m_p_svalid(dsp_p_svalid[4 * (ch + 1) - 1 : 4 * ch]),

	// Cascase
	.dspcasc_p_o( pcout_data[WIDTH_P * (ch + 1) - 1 : WIDTH_P * ch] ),
	.dspcasc_p_i( pcin_data[WIDTH_P * (ch + 1) - 1 : WIDTH_P * ch] )
);
end

// signed data, MSB
// FIXME correct OWIDTH ------------------------------------------------@
assign o_data[ OWIDTH * (ch + 1) - 1 : OWIDTH * ch ] = dsp_out_data[ OWIDTH - 1 + WIDTH_B - 1 : WIDTH_B - 1];

end
endgenerate

wire data_ovalid   = (exe_cfg_omux) ? din_valid && exe_pi_r : dsp_ovt[0];
wire cmd_in_ready  = !exe_pi_r || din_valid;           // CMD isn't blocked by lacking of incoming data
assign exe_ready   = cmd_in_ready && exe_cout_ready;
assign din_ready   = exe_pi_r && exe_cout_ready;

generate
if (BACKPRESSURE) begin
    wire cmd_out_ready    = (!data_ovalid || data_oready);   // CMD isn't blocked by output backpressure
    assign exe_cout_ready = (exe_cfg_omux && !LAST) ? exe_cin_ready : cmd_out_ready;
    assign alarm_ovf      = 1'b0;

    `ifdef SYM
    always @(posedge clk) begin
        if (!rst) begin
            if (exe_cout_ready && data_ovalid && !data_oready) begin
                $display("STAGE %d BUFFER VIOLATION!!!!", DSP_ID);
                $finish;
            end
        end
    end
    `endif
end else begin
    reg alarm_ovf_r;
    assign exe_cout_ready = 1'b1;
    assign alarm_ovf = alarm_ovf_r;
    always @(posedge clk) begin
        if (rst) begin
            alarm_ovf_r  <= 1'b0;
        end else begin
            if ((MUX_BITS == 0) ? (data_ovalid && dout_valid && ~dout_ready) : (data_ovalid && !data_oready)) begin
                alarm_ovf_r  <= 1'b1;
            end
        end
    end
end
endgenerate


wire [OWIDTH * CHANS - 1:0] out_mux = (exe_cfg_omux) ? din_data : o_data;
wire [OWIDTH * CHANS - 1:0] out_sat;

generate
if (SAT_WIDTH > 0 && SAT_WIDTH < OWIDTH) begin
	for (ch = 0; ch < CHANS; ch = ch + 1) begin: gen_sat
		wire [OWIDTH - 1:0] x   = out_mux[OWIDTH * (ch + 1) - 1:OWIDTH * ch];
		// in range if all bits from SAT_WIDTH-1 up to the MSB are equal
		wire                inr = (x[OWIDTH - 1:SAT_WIDTH - 1] == {(OWIDTH - SAT_WIDTH + 1){1'b0}}) ||
		                          (x[OWIDTH - 1:SAT_WIDTH - 1] == {(OWIDTH - SAT_WIDTH + 1){1'b1}});
		assign out_sat[OWIDTH * (ch + 1) - 1:OWIDTH * ch] = inr ? x :
		    { {(OWIDTH - SAT_WIDTH + 1){x[OWIDTH - 1]}}, {(SAT_WIDTH - 1){~x[OWIDTH - 1]}} };
	end
end else begin
	assign out_sat = out_mux;
end
endgenerate

generate
if (MUX_BITS > 0) begin : g_out_chan
	// Every producing instruction (and every forwarded sample) comes out once per channel,
	// in channel order, so the channel of an output is the count of outputs mod NC.
	// Counted on the push attempt, so a sample dropped with BACKPRESSURE=0 keeps its slot.
	reg [MUX_BITS-1:0] ocnt;
	always @(posedge clk) begin
		if (rst)
			ocnt <= 0;
		else if (data_ovalid && exe_cout_ready)
			ocnt <= ocnt + 1'b1;
	end

	if (BACKPRESSURE) begin : g_reg
		axis_opt_pipeline #(.WIDTH(OWIDTH * CHANS + MUX_BITS), .PIPELINE(1'b1), .REG_READY(BACKPRESSURE)) out_reg (
		  .clk(clk),
		  .rst(rst),

		  .s_rx_tdata({ ocnt, out_sat }),
		  .s_rx_tvalid(data_ovalid && exe_cout_ready),
		  .s_rx_tready(data_oready),

		  .m_tx_tdata({ dout_chan, dout_data }),
		  .m_tx_tvalid(dout_valid),
		  .m_tx_tready(dout_ready)
		);
	end else begin : g_fifo
		// Without backpressure a producing instruction emits NC results back to back and
		// the next filter takes them only at its consuming instruction: where one sample
		// waited before, up to NC wait now. NC-deep FIFO, output one cycle after the
		// push like out_reg (keeps the column skew). Overflow raises alarm_ovf as before.
		// All outputs are flops, as with out_reg: dout_valid is the next tile's din_valid
		// (drives its issue and every delay-line clock enable) and dout_data feeds its delay
		// lines and bypass path. head holds the oldest entry.
		localparam FW = OWIDTH * CHANS + MUX_BITS;
		reg [FW-1:0]                          fmem [0:NC-1];
		reg [FW-1:0]                          head;
		reg [MUX_BITS-1:0]                    wp, rp;
		reg [MUX_BITS:0]                      used;
		reg                                   f_valid, f_ready;
		wire [FW-1:0]                         f_in = { ocnt, out_sat };
		wire                                  push = data_ovalid && exe_cout_ready && f_ready;
		wire                                  pop  = f_valid && dout_ready;
		wire [MUX_BITS:0]                     used_nxt = used + push - pop;
		wire [MUX_BITS-1:0]                   rp1  = rp + 1'b1;
		assign data_oready = f_ready;
		assign dout_valid  = f_valid;
		assign { dout_chan, dout_data } = head;
		always @(posedge clk) begin
			if (push)
				fmem[wp] <= f_in;
			// next head: the entry pushed now if nothing else remains, else the stored one
			if (used == {1'b0, pop})
				head <= f_in;
			else
				head <= pop ? fmem[rp1] : fmem[rp];
			if (rst) begin
				wp      <= 0;
				rp      <= 0;
				used    <= 0;
				f_valid <= 1'b0;
				f_ready <= 1'b1;
			end else begin
				if (push) wp <= wp + 1'b1;
				if (pop)  rp <= rp + 1'b1;
				used    <= used_nxt;
				f_valid <= (used_nxt != 0);
				f_ready <= (used_nxt != NC);
			end
		end
	end
end else begin : g_out
	assign dout_chan = 1'b0;

	axis_opt_pipeline #(.WIDTH(OWIDTH * CHANS), .PIPELINE(1'b1), .REG_READY(BACKPRESSURE)) out_reg (
	  .clk(clk),
	  .rst(rst),

	  .s_rx_tdata(out_sat),
	  .s_rx_tvalid(data_ovalid && exe_cout_ready),
	  .s_rx_tready(data_oready),

	  .m_tx_tdata(dout_data),
	  .m_tx_tvalid(dout_valid),
	  .m_tx_tready(dout_ready)
	);
end
endgenerate

endmodule

`default_nettype wire
