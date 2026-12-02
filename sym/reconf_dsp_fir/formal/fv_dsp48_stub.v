// SPDX-License-Identifier: CERN-OHL-P
//
// DSP48E1 / DSP48E2 stand-ins for the fv_mux_fb harness.

// Formal stand-in for DSP48E1: the same registers and clock enables as the
// configuration used by the wrapper (AREG=1 on A2, BREG=2, DREG, ADREG, MREG, CREG,
// PREG, OPMODEREG, ALUMODEREG, CARRYINREG, INMODEREG all 1), but M = AD + B instead of
// AD * B: the harness checks the routing of operands and of P, not the multiplier.
module DSP48E1 #(
	parameter A_INPUT="DIRECT",
	parameter B_INPUT="DIRECT",
	parameter USE_DPORT="TRUE",
	parameter USE_MULT="MULTIPLY",
	parameter USE_SIMD="ONE48",
	parameter AUTORESET_PATDET="NO_RESET",
	parameter MASK=48'hffffffffffff,
	parameter PATTERN=48'h0,
	parameter SEL_MASK="MASK",
	parameter SEL_PATTERN="PATTERN",
	parameter USE_PATTERN_DETECT="NO_PATDET",
	parameter ACASCREG=1,
	parameter ADREG=1,
	parameter ALUMODEREG=1,
	parameter AREG=1,
	parameter BCASCREG=1,
	parameter BREG=2,
	parameter CARRYINREG=1,
	parameter CARRYINSELREG=1,
	parameter CREG=1,
	parameter DREG=1,
	parameter INMODEREG=1,
	parameter MREG=1,
	parameter OPMODEREG=1,
	parameter PREG=1
)(
	output [29:0] ACOUT, output [17:0] BCOUT, output CARRYCASCOUT, output MULTSIGNOUT,
	output [47:0] PCOUT, output OVERFLOW, output PATTERNBDETECT, output PATTERNDETECT,
	output UNDERFLOW, output [3:0] CARRYOUT, output [47:0] P,
	input [29:0] ACIN, input [17:0] BCIN, input CARRYCASCIN, input MULTSIGNIN, input [47:0] PCIN,
	input [3:0] ALUMODE, input [2:0] CARRYINSEL, input CLK, input [4:0] INMODE, input [6:0] OPMODE,
	input [29:0] A, input [17:0] B, input [47:0] C, input CARRYIN, input [24:0] D,
	input CEA1, input CEA2, input CEAD, input CEALUMODE, input CEB1, input CEB2, input CEC,
	input CECARRYIN, input CECTRL, input CED, input CEINMODE, input CEM, input CEP,
	input RSTA, input RSTALLCARRYIN, input RSTALUMODE, input RSTB, input RSTC, input RSTCTRL,
	input RSTD, input RSTINMODE, input RSTM, input RSTP
);
reg [29:0] A2 = 0; reg [17:0] B1 = 0, B2 = 0; reg [24:0] Dr = 0; reg [4:0] INM = 0;
reg [47:0] AD = 0, Mr = 0, Cr = 0, Pr = 0; reg [6:0] OPM = 0; reg CIN = 0;
wire [47:0] a_s = {{18{A2[29]}}, A2};
wire [47:0] d_s = {{23{Dr[24]}}, Dr};
wire [47:0] b_s = {{30{B2[17]}}, B2};
wire [47:0] xv = (OPM[1:0] == 2'b01) ? Mr : (OPM[1:0] == 2'b10) ? Pr : 48'd0;
wire [47:0] yv = (OPM[3:2] == 2'b11) ? Cr : (OPM[3:2] == 2'b10) ? ~48'd0 : 48'd0;
wire [47:0] zv = (OPM[6:4] == 3'b001) ? PCIN : (OPM[6:4] == 3'b010) ? Pr : (OPM[6:4] == 3'b011) ? Cr : 48'd0;
wire [47:0] wv = 48'd0;
always @(posedge CLK) begin
	if (CEA2) A2 <= A;
	if (CEB1) B1 <= B;
	if (CEB2) B2 <= B1;
	if (CED) Dr <= D;
	if (CEINMODE) INM <= INMODE;
	if (CEAD) AD <= (INM[2] ? d_s : 48'd0) + (INM[1] ? 48'd0 : a_s);
	if (CEM) Mr <= AD + b_s;
	if (CEC) Cr <= C;
	if (CECTRL) OPM <= OPMODE;
	if (CECARRYIN) CIN <= CARRYIN;
	if (CEP) Pr <= wv + zv + xv + yv + {47'd0, CIN};
end
assign P = Pr;
assign PCOUT = Pr;
assign ACOUT = 0; assign BCOUT = 0; assign CARRYCASCOUT = 0; assign MULTSIGNOUT = 0;
assign OVERFLOW = 0; assign PATTERNBDETECT = 0; assign PATTERNDETECT = 0; assign UNDERFLOW = 0; assign CARRYOUT = 0;
endmodule

// Formal stand-in for DSP48E2: the same registers and clock enables as the
// configuration used by the wrapper (AREG=1 on A2, BREG=2, DREG, ADREG, MREG, CREG,
// PREG, OPMODEREG, ALUMODEREG, CARRYINREG, INMODEREG all 1), but M = AD + B instead of
// AD * B: the harness checks the routing of operands and of P, not the multiplier.
module DSP48E2 #(
	parameter A_INPUT="DIRECT",
	parameter B_INPUT="DIRECT",
	parameter AMULTSEL="AD",
	parameter USE_MULT="MULTIPLY",
	parameter USE_SIMD="ONE48",
	parameter AUTORESET_PATDET="NO_RESET",
	parameter MASK=48'hffffffffffff,
	parameter PATTERN=48'h0,
	parameter SEL_MASK="MASK",
	parameter SEL_PATTERN="PATTERN",
	parameter USE_PATTERN_DETECT="NO_PATDET",
	parameter ACASCREG=1,
	parameter ADREG=1,
	parameter ALUMODEREG=1,
	parameter AREG=1,
	parameter BCASCREG=1,
	parameter BREG=2,
	parameter CARRYINREG=1,
	parameter CARRYINSELREG=1,
	parameter CREG=1,
	parameter DREG=1,
	parameter INMODEREG=1,
	parameter MREG=1,
	parameter OPMODEREG=1,
	parameter PREG=1
)(
	output [29:0] ACOUT, output [17:0] BCOUT, output CARRYCASCOUT, output MULTSIGNOUT,
	output [47:0] PCOUT, output OVERFLOW, output PATTERNBDETECT, output PATTERNDETECT,
	output UNDERFLOW, output [3:0] CARRYOUT, output [47:0] P,
	input [29:0] ACIN, input [17:0] BCIN, input CARRYCASCIN, input MULTSIGNIN, input [47:0] PCIN,
	input [3:0] ALUMODE, input [2:0] CARRYINSEL, input CLK, input [4:0] INMODE, input [8:0] OPMODE,
	input [29:0] A, input [17:0] B, input [47:0] C, input CARRYIN, input [26:0] D,
	input CEA1, input CEA2, input CEAD, input CEALUMODE, input CEB1, input CEB2, input CEC,
	input CECARRYIN, input CECTRL, input CED, input CEINMODE, input CEM, input CEP,
	input RSTA, input RSTALLCARRYIN, input RSTALUMODE, input RSTB, input RSTC, input RSTCTRL,
	input RSTD, input RSTINMODE, input RSTM, input RSTP
);
reg [29:0] A2 = 0; reg [17:0] B1 = 0, B2 = 0; reg [26:0] Dr = 0; reg [4:0] INM = 0;
reg [47:0] AD = 0, Mr = 0, Cr = 0, Pr = 0; reg [8:0] OPM = 0; reg CIN = 0;
wire [47:0] a_s = {{18{A2[29]}}, A2};
wire [47:0] d_s = {{21{Dr[26]}}, Dr};
wire [47:0] b_s = {{30{B2[17]}}, B2};
wire [47:0] xv = (OPM[1:0] == 2'b01) ? Mr : (OPM[1:0] == 2'b10) ? Pr : 48'd0;
wire [47:0] yv = (OPM[3:2] == 2'b11) ? Cr : (OPM[3:2] == 2'b10) ? ~48'd0 : 48'd0;
wire [47:0] zv = (OPM[6:4] == 3'b001) ? PCIN : (OPM[6:4] == 3'b010) ? Pr : (OPM[6:4] == 3'b011) ? Cr : 48'd0;
wire [47:0] wv = (OPM[8:7] == 2'b01) ? Pr : (OPM[8:7] == 2'b11) ? Cr : 48'd0;
always @(posedge CLK) begin
	if (CEA2) A2 <= A;
	if (CEB1) B1 <= B;
	if (CEB2) B2 <= B1;
	if (CED) Dr <= D;
	if (CEINMODE) INM <= INMODE;
	if (CEAD) AD <= (INM[2] ? d_s : 48'd0) + (INM[1] ? 48'd0 : a_s);
	if (CEM) Mr <= AD + b_s;
	if (CEC) Cr <= C;
	if (CECTRL) OPM <= OPMODE;
	if (CECARRYIN) CIN <= CARRYIN;
	if (CEP) Pr <= wv + zv + xv + yv + {47'd0, CIN};
end
assign P = Pr;
assign PCOUT = Pr;
assign ACOUT = 0; assign BCOUT = 0; assign CARRYCASCOUT = 0; assign MULTSIGNOUT = 0;
assign OVERFLOW = 0; assign PATTERNBDETECT = 0; assign PATTERNDETECT = 0; assign UNDERFLOW = 0; assign CARRYOUT = 0;
endmodule
