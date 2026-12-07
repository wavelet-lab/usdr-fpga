// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
//
`default_nettype none
module reconf_dsp_fir #(
	parameter CHANS = 2,
	parameter IN_WIDTH = 16,
	parameter OUT_WIDTH = 16,
	parameter CFG_WIDTH = 32,
	parameter STAGES    = 8,
	parameter SEQUENCER_DEEPBITS = 5,
	parameter BACKPRESSURE = 0,
	parameter HAS_C_PORT = 1,
	parameter EXTERNAL_OMUX = 0,
	parameter ULTRA_SCALE = 0,
	parameter ROUNDING = 1,     // round-half-up at P[16] instead of truncating (CADpBxp, ADpBx with C addr 1)
	parameter EXT_RANGE = 1,    // extra MSBs carried through the chain (input sign-extended); output saturated to OUT_WIDTH; 0 = wrap per stage
	parameter MULTIPLEX_BITS = 0, // 2^MULTIPLEX_BITS channels time-multiplexed on one stream (d0_ch0 d0_ch1 .. d1_ch0 ..), same microcode
	parameter MUX_FB_WIDTH = 36,  // P bits in the per-channel accumulator feedback (MULTIPLEX_BITS > 0); >= IN_WIDTH + EXT_RANGE + 17
	parameter MUX_CW = (MULTIPLEX_BITS > 0) ? MULTIPLEX_BITS : 1
)(
	input wire rst,
	input wire clk,

	input wire                                        in_valid,
	input wire [IN_WIDTH * CHANS - 1:0]               in_data,
	input wire [MUX_CW - 1:0]                         in_channel,   // must follow 0, 1, .. NC-1, 0, .. from reset
	output wire                                       in_ready,

	output wire                                       out_valid,
	output wire [OUT_WIDTH * CHANS - 1:0]             out_data,
	output wire [MUX_CW - 1:0]                        out_channel,
	input wire                                        out_ready,

	// input                                             cfg_rst,
	input wire                                        cfg_valid,
	input wire [CFG_WIDTH-1:0]                        cfg_data,
	input wire [STAGES-1:0]                           cfg_e_omux,

	output wire [STAGES-1:0]                          alarm_ovf
);

localparam CMD_B_W = 18;
localparam CMD_PAD_W = 5;
localparam CMD_PC_W = 4;
localparam CMD_FIFO_CMDS_W = 4;
localparam CMD_OMUX_W = 1;
localparam CMD_DSPC_W = 2;
localparam CMD_RST_W = 1;

localparam CMD_B_OFF         = 0;
localparam CMD_PA_OFF        = CMD_B_OFF    + CMD_B_W;
localparam CMD_PD_OFF        = CMD_PA_OFF   + CMD_PAD_W;
localparam CMD_PC_OFF        = CMD_PD_OFF   + CMD_PAD_W;
localparam CMD_FIFO_CMDS_OFF = CMD_PC_OFF   + CMD_PC_W;
localparam CMD_OMUX_OFF      = CMD_FIFO_CMDS_OFF + CMD_FIFO_CMDS_W;
localparam CMD_DSPC_OFF      = CMD_OMUX_OFF + CMD_OMUX_W;
localparam CMD_RST_OFF       = CMD_DSPC_OFF + CMD_DSPC_W;

localparam CMD_SLICE_WIDTH   = CMD_RST_OFF  + CMD_RST_W;

localparam [127:0] CMD_DUMMY_NO_RST  =                      (1 << CMD_OMUX_OFF) | (1 << (CMD_FIFO_CMDS_OFF + 3));
localparam [127:0] CMD_DUMMY         = (1 << CMD_RST_OFF) | (1 << CMD_OMUX_OFF) | (1 << (CMD_FIFO_CMDS_OFF + 3));

localparam WIDTH_P = 48;
// Internal sample width: tiles, delay lines and the sample cascade run at DW bits, so an
// intermediate stage may exceed the IN_WIDTH range by a factor of 2^EXT_RANGE without wrapping. The
// last tile saturates to OUT_WIDTH.
localparam DW = IN_WIDTH + EXT_RANGE;

// Time multiplexing: every tile issues each instruction NC times, once per channel, before
// moving to the next one (seq_ch counts the issues). Delay lines are NC times deeper and
// addressed {addr, channel offset}; accumulating ops take their channel's previous P via
// CREG. The microcode is unchanged; a program compiled for f_in runs NC channels of
// f_in / NC each.
localparam NC = 1 << MULTIPLEX_BITS;
wire [MUX_CW * STAGES - 1:0] elem_chan;
assign out_channel = elem_chan[MUX_CW * (STAGES - 1) +: MUX_CW];

`ifdef SYM
generate
if (MULTIPLEX_BITS > 0) begin : g_chk_in_chan
	reg [MULTIPLEX_BITS-1:0] exp_in_chan;
	always @(posedge clk) begin
		if (rst)
			exp_in_chan <= 0;
		else if (in_valid && in_ready) begin
			if (in_channel != exp_in_chan)
				$display("%t: reconf_dsp_fir: in_channel %0d, expected %0d", $time, in_channel, exp_in_chan);
			exp_in_chan <= exp_in_chan + 1'b1;
		end
	end
end
endgenerate
`endif

wire  [WIDTH_P * CHANS * (STAGES + 1) - 1:0]  pc_cascade;

wire  [DW * CHANS * (STAGES + 1) - 1:0]       cascade_data;
wire  [STAGES:0]                              csscade_data_v;
wire  [STAGES:0]                              csscade_data_r;

assign csscade_data_v[0] = in_valid;
assign in_ready = csscade_data_r[0];

genvar i;
generate
if (EXT_RANGE == 0) begin
	assign cascade_data[IN_WIDTH * CHANS - 1:0] = in_data;
	assign out_data = cascade_data[IN_WIDTH * CHANS * (STAGES + 1) - 1:IN_WIDTH * CHANS * STAGES];
end else begin
	for (i = 0; i < CHANS; i = i + 1) begin: ext_ch
		assign cascade_data[DW * (i + 1) - 1:DW * i] = { {EXT_RANGE{in_data[IN_WIDTH * (i + 1) - 1]}}, in_data[IN_WIDTH * (i + 1) - 1:IN_WIDTH * i] };
		// already saturated to OUT_WIDTH by the last tile
		assign out_data[OUT_WIDTH * (i + 1) - 1:OUT_WIDTH * i] = cascade_data[DW * CHANS * STAGES + DW * i + OUT_WIDTH - 1:DW * CHANS * STAGES + DW * i];
	end
end
endgenerate

assign out_valid = csscade_data_v[STAGES];
assign csscade_data_r[STAGES] = out_ready;

wire  [STAGES-1:0] elem_omux;
wire  [STAGES  :0] exe_cready;
assign exe_cready[STAGES] = out_ready;

localparam SLICE_CFG_W = CFG_WIDTH / STAGES;

generate
for (i = 0; i < STAGES; i = i + 1) begin: dsp_stage
	reg [SEQUENCER_DEEPBITS-1:0]    seq_pc_reg;
	wire                            pipe_stall_n;
	reg  [MUX_CW-1:0]               seq_ch;      // channel of the issued instruction
	wire                            seq_last_ch = (MULTIPLEX_BITS == 0) || (seq_ch == NC - 1);
	wire                            seq_next    = pipe_stall_n && seq_last_ch;
	reg  [MUX_CW-1:0]               seq_sel_ad;  // delay-line offsets (see reconf_dsp_elem), registered
	reg  [MUX_CW-1:0]               seq_sel_c;

	wire [CMD_SLICE_WIDTH-1:0]      seq_ucode_s;
	wire [CMD_SLICE_WIDTH-1:0]      seq_ucode;

	wire [CMD_B_W - 1:0]            seq_cmd_b   = seq_ucode[CMD_B_W - 1 + CMD_B_OFF:CMD_B_OFF];
	wire [CMD_PAD_W - 1:0]          seq_cmd_pa  = seq_ucode[CMD_PAD_W - 1 + CMD_PA_OFF:CMD_PA_OFF];
	wire [CMD_PAD_W - 1:0]          seq_cmd_pd  = seq_ucode[CMD_PAD_W - 1 + CMD_PD_OFF:CMD_PD_OFF];
	wire [CMD_PC_W - 1:0]           seq_cmd_pc  = seq_ucode[CMD_PC_W - 1 + CMD_PC_OFF:CMD_PC_OFF];

	wire [CMD_DSPC_W - 1:0]         seq_cmd_dsp   = seq_ucode[CMD_DSPC_W - 1 + CMD_DSPC_OFF:CMD_DSPC_OFF];
	wire                            seq_cmd_dspex = (seq_cmd_dsp == 2'b00) && (seq_cmd_pc[1:0] == 2'b11); // ISA compression to fit PIp instruction
	wire                            seq_omux      = EXTERNAL_OMUX ? cfg_e_omux[i] : seq_ucode[CMD_OMUX_OFF];

	wire                            seq_fifo_padl = seq_ucode[CMD_FIFO_CMDS_OFF + 0];
	wire                            seq_fifo_pcl  = seq_ucode[CMD_FIFO_CMDS_OFF + 1];
	wire                            seq_fifo_ppl  = seq_ucode[CMD_FIFO_CMDS_OFF + 2];
	wire                            seq_fifo_pir  = seq_ucode[CMD_FIFO_CMDS_OFF + 3];

	wire [SLICE_CFG_W-1:0]          cfg_s_data = cfg_data[SLICE_CFG_W * (i + 1) - 1:SLICE_CFG_W * i];

	wire [DW * CHANS - 1:0]         pdata_in   = cascade_data[DW * CHANS * (i + 1) - 1:DW * CHANS * i];
	wire [DW * CHANS - 1:0]         pdata_out;

	// seq_omux is constant after reconfiguration, pipeline to relax timing
    reg                             seq_omux_r;

	assign cascade_data[DW * CHANS * (i + 2) - 1:DW * CHANS * (i + 1)] = pdata_out;
    assign elem_omux[i] = seq_omux_r;

	srl_ra #(
		.WIDTH(CMD_SLICE_WIDTH), .IN_WIDTH(SLICE_CFG_W), .DEEP(1 << SEQUENCER_DEEPBITS),
		.INIT_POS1(CMD_DUMMY),
		.INIT_POS0(CMD_DUMMY_NO_RST),
		.INIT_REG(CMD_DUMMY),
		.RST_REG(CMD_DUMMY)
	) sequencer_fifo(
	 	.clk(clk), .we(cfg_valid), .data_i(cfg_s_data), .addr_i(seq_pc_reg), .data_o(seq_ucode_s), .ce(seq_next), .rstq(rst /*cfg_rst*/), .dataq_o(seq_ucode)
	);

	always @(posedge clk) begin
	    // With multiplexing, update only between instructions so that every channel of an
	    // instruction sees the same value (otherwise the first issue after reset forwards a
	    // sample for channel 0 only and the channel order of the stream slips).
	    if (MULTIPLEX_BITS == 0 || rst || seq_next)
	        seq_omux_r <= seq_omux;

		if (/*cfg_rst ||*/ rst) begin
			seq_pc_reg <= 0;
			seq_ch     <= 0;
		end else begin
			if (pipe_stall_n && MULTIPLEX_BITS > 0)
				seq_ch <= seq_ch + 1'b1;
			if (seq_next) begin
				seq_pc_reg <= seq_pc_reg + 1'b1;
				if (seq_ucode_s[CMD_RST_OFF])
					seq_pc_reg <= 1'b0;
			end
		end
	end

	// Offsets for the instruction issued in the next cycle: its load bits (the next
	// instruction after the last channel) and the next channel.
	wire [MUX_CW-1:0] seq_ch_nxt   = (MULTIPLEX_BITS == 0) ? 1'b0 : pipe_stall_n ? seq_ch + 1'b1 : seq_ch;
	wire              seq_padl_nxt = seq_next ? seq_ucode_s[CMD_FIFO_CMDS_OFF + 0] : seq_fifo_padl;
	wire              seq_pcl_nxt  = seq_next ? seq_ucode_s[CMD_FIFO_CMDS_OFF + 1] : seq_fifo_pcl;
	always @(posedge clk) begin
		if (rst) begin
			// after reset: CMD_DUMMY (no loads), channel 0
			seq_sel_ad <= {MUX_CW{1'b1}};
			seq_sel_c  <= {MUX_CW{1'b1}};
		end else begin
			seq_sel_ad <= seq_padl_nxt ? {MUX_CW{1'b1}} : ~seq_ch_nxt;
			seq_sel_c  <= seq_pcl_nxt  ? {MUX_CW{1'b1}} : ~seq_ch_nxt;
		end
	end

	reconf_dsp_elem #(
		.CHANS(CHANS),
		.WIDTH(DW),
		.OWIDTH(DW),
		.SAT_WIDTH((EXT_RANGE != 0 && i == STAGES - 1) ? OUT_WIDTH : 0),
		.FIFO_PA_BITS(CMD_PAD_W),
		.FIFO_PD_BITS(CMD_PAD_W),
		.FIFO_PF_BITS(CMD_PC_W),
		.CMD_WIDTH(3),
		.C_PIPELINE(1), // FIXME: !!!!
		.DSP_C_P(HAS_C_PORT),
		.DSP_ID(i),
		.EXT_STALL(1),
		.BACKPRESSURE(BACKPRESSURE),
		.LAST(i == STAGES - 1),
		.ULTRA_SCALE(ULTRA_SCALE),
		.ROUNDING(ROUNDING),
		.MUX_BITS(MULTIPLEX_BITS),
		.MUX_FB_WIDTH(MUX_FB_WIDTH)
	) element (
		.rst(rst /* cfg_rst */),
		.clk(clk),

		// Data stream input
		.din_data(pdata_in),
		.din_valid(csscade_data_v[i]),
		.din_ready(csscade_data_r[i]),

		// Data stream output
		.dout_data(pdata_out),
		.dout_chan(elem_chan[MUX_CW * i +: MUX_CW]),
		.dout_valid(csscade_data_v[i + 1]),
		.dout_ready(csscade_data_r[i + 1]),

		// Const / Data stream
		.dbin_data({CHANS{seq_cmd_b}}),

		// PCIN / PCOUT cascase
		.pcin_data(pc_cascade[WIDTH_P * CHANS * (i + 1) - 1:WIDTH_P * CHANS * i]),
		.pcout_data(pc_cascade[WIDTH_P * CHANS * (i + 2) - 1:WIDTH_P * CHANS * (i + 1)]),

		// Execution / control / configuration
		.exe_faa(seq_cmd_pa),
		.exe_fad(seq_cmd_pd),
		.exe_fac(seq_cmd_pc),
		.exe_pa_l(seq_fifo_padl),
		.exe_pd_l(seq_fifo_padl),
		.exe_pc_l(seq_fifo_pcl),
		.exe_pi_r(seq_fifo_pir),
		.exe_pp_l(seq_fifo_ppl), // Push data signal to the next stage
		.exe_cmd({ seq_cmd_dspex, seq_cmd_dsp }),
		.exe_sel_ad(seq_sel_ad),
		.exe_sel_c(seq_sel_c),
		.exe_cfg_omux(elem_omux[i]),
        .exe_ready(pipe_stall_n),

        .exe_cin_ready(exe_cready[i+1]),
        .exe_cout_ready(exe_cready[i]),

		.alarm_ovf(alarm_ovf[i])
	);

end

endgenerate




endmodule

`default_nettype wire
