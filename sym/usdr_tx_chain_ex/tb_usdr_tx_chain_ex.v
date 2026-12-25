// usdr_tx_chain (L_TX_CHANS=2, o_clk/2 DSP, CLK_D2 output) vs usdr_tx_chain_ex (o_clk DSP,
// time-multiplexed FIR/CORDIC) equivalence testbench.
//
// Both DUTs get the same o_clk and configuration writes (host sequence of usdr_ctrl.c:
// resets, FIR microcode, IQ/DC correction, NCO0/NCO1, release). Each DUT has its own
// AXI-S source on its own i_clk sending the same word sequence (always valid). The NCO
// phase a sample gets depends on when it leaves the FIR relative to the NCO reset (absolute
// time, startup gaps included), so each source can start +dly_old / +dly_new i_clk cycles
// late; run_tx_sim.sh finds the same FIR output sample in both DUTs in a first pass and
// sets the delay so that it gets the same NCO tick. FIR outputs are compared too.
// The interleaved DAC streams (I with SEL=1, Q with SEL=0) are dumped as I/Q pairs and
// compared by cmp_out.py.
//
// Plusargs: +ucode=<file.mem>  +nout=N  +dly_old=N +dly_new=N  +outdir=<dir>  +vcd
`timescale 1ns/1ps

module tb_usdr_tx_chain_ex;

localparam L_CHANS = 2;
localparam IW      = 32 * L_CHANS;

// o_clk: 200 MHz interleaved I/Q, cfg: 125 MHz
reg o_clk = 1'b0;
always #2.5 o_clk = ~o_clk;
reg cfg_clk = 1'b0;
always #4 cfg_clk = ~cfg_clk;

reg cfg_rst  = 1'b1;
reg i_enable = 1'b0;
reg src_go   = 1'b0;

localparam [31:0] NCO0 = 32'h0B851EB9;   // odd: the tick count is recoverable from the phase
localparam [31:0] NCO1 = 32'hE6666667;

integer nout, dly_old, dly_new;
reg [1023:0] ucode_file;
reg [1023:0] outdir;
reg [7:0]  ucode [0:1279];

// ---------------------------------------------------------------- stimulus
function integer noise(input integer k);
  reg [31:0] h;
  begin
    h = k * 32'h9E3779B1 + 32'h1234;
    h = h ^ (h >> 15);
    h = h * 32'h85EBCA77;
    h = h ^ (h >> 13);
    noise = $signed({1'b0, h[9:0]}) - 512;
  end
endfunction

function [15:0] s16(input real v);
  integer x;
  begin
    x = $rtoi(v);
    s16 = x[15:0];
  end
endfunction

// word k: { ch1 Q, ch1 I, ch0 Q, ch0 I }
function [IW-1:0] word(input integer k);
  real ph;
  begin
    ph = 6.283185307179586 * 0.0211 * k;
    word = { s16(9000.0 * $sin(ph * 2.3) + noise(4*k+3)), s16(9000.0 * $cos(ph * 2.3) + noise(4*k+2)),
             s16(12000.0 * $sin(ph) + noise(4*k+1)),      s16(12000.0 * $cos(ph) - 3000.0 * $sin(ph * 4.1) + noise(4*k)) };
  end
endfunction

// ---------------------------------------------------------------- DUTs
wire          i_clk_old, i_clk_new;
reg  [IW-1:0] i_data_old, i_data_new;
reg           i_valid_old = 1'b0, i_valid_new = 1'b0;
wire          i_ready_old, i_ready_new;
wire [11:0]   o_data_old, o_data_new;
wire          o_sel_old, o_sel_new;

reg        cfg_wvalid = 1'b0;
reg [31:0] cfg_wdata  = 32'h0;

usdr_tx_chain #(.L_TX_CHANS(L_CHANS)) dut_old (
  .o_clk(o_clk), .o_data(o_data_old), .o_sel(o_sel_old), .o_clk_fwd(),
  .i_clk(i_clk_old), .i_data(i_data_old), .i_valid(i_valid_old), .i_ready(i_ready_old), .i_rst(), .i_enable(i_enable),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(cfg_wvalid), .cfg_wready(), .cfg_wdata(cfg_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(), .cfg_tx_rst());

usdr_tx_chain_ex #(.L_TX_CHANS(L_CHANS)) dut_new (
  .o_clk(o_clk), .o_data(o_data_new), .o_sel(o_sel_new), .o_clk_fwd(),
  .i_clk(i_clk_new), .i_data(i_data_new), .i_valid(i_valid_new), .i_ready(i_ready_new), .i_rst(), .i_enable(i_enable),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(cfg_wvalid), .cfg_wready(), .cfg_wdata(cfg_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(), .cfg_tx_rst());

// sources: start dly_* i_clk cycles after src_go, then always valid
integer k_old = 0, k_new = 0, w_old = 0, w_new = 0;
always @(posedge i_clk_old) begin
  if (src_go) begin
    if (w_old < dly_old) w_old <= w_old + 1;
    else begin
      if (i_valid_old && i_ready_old) k_old = k_old + 1;
      i_valid_old <= 1'b1;
      i_data_old  <= word(k_old);
    end
  end
end
always @(posedge i_clk_new) begin
  if (src_go) begin
    if (w_new < dly_new) w_new <= w_new + 1;
    else begin
      if (i_valid_new && i_ready_new) k_new = k_new + 1;
      i_valid_new <= 1'b1;
      i_data_new  <= word(k_new);
    end
  end
end

// ---------------------------------------------------------------- monitors
integer f_old, f_new, f_al;
integer n_old = 0, n_new = 0;
reg     p_old = 1'b0, p_new = 1'b0;
reg [11:0] i_old, i_new;

// output pairs: I (SEL=1) then Q (SEL=0)
always @(negedge o_clk) begin
  if (o_sel_old) begin i_old <= o_data_old; p_old <= 1'b1; end
  else if (p_old) begin
    p_old <= 1'b0;
    if (n_old < nout) begin $fdisplay(f_old, "%h%h", i_old, o_data_old); n_old <= n_old + 1; end
  end
  if (o_sel_new) begin i_new <= o_data_new; p_new <= 1'b1; end
  else if (p_new) begin
    p_new <= 1'b0;
    if (n_new < nout) begin $fdisplay(f_new, "%h%h", i_new, o_data_new); n_new <= n_new + 1; end
  end
end

// FIR outputs with the NCO0 value they are rotated with (alignment + FIR-level comparison)
// fir_*.txt: "<nco0 hex> <{ch1 Q, ch1 I, ch0 Q, ch0 I} hex>"
integer f_fo, f_fn;
integer a_old = 0, a_new = 0, duty_cyc = 0, duty_v = 0;
localparam NFIR = 3000;
always @(posedge dut_old.dac_clk) if (dut_old.duc_valid && a_old < NFIR) begin
  $fdisplay(f_fo, "%h %h", dut_old.ncos[0].nco_value, dut_old.duc_data);
  a_old <= a_old + 1;
end
reg [31:0] fn_ch0;
reg [31:0] fn_nco;
always @(posedge dut_new.clk) if (dut_new.duc_valid && a_new < NFIR) begin
  if (!dut_new.duc_chan) begin
    fn_ch0 <= dut_new.duc_data;
    fn_nco <= dut_new.nco_acc0;
  end else begin
    $fdisplay(f_fn, "%h %h%h", fn_nco, dut_new.duc_data, fn_ch0);
    a_new <= a_new + 1;
  end
end
always @(posedge dut_old.dac_clk) if (a_old > 0 && duty_cyc < 2000) begin
  duty_cyc <= duty_cyc + 1;
  duty_v   <= duty_v + dut_old.duc_valid;
end

// ---------------------------------------------------------------- config
task wr(input [31:0] v);
  begin
    @(posedge cfg_clk);
    cfg_wvalid <= 1'b1;
    cfg_wdata  <= v;
    @(posedge cfg_clk);
    cfg_wvalid <= 1'b0;
    repeat (2) @(posedge cfg_clk);
  end
endtask

localparam [6:0] R_RESET = 0, R_DCCTRL = 1, R_IQ0 = 2, R_IQ1 = 3, R_IQ2 = 4, R_IQ3 = 5, R_DC_GEN = 7,
                 R_NCO0_L = 8, R_NCO0_H = 9, R_NCO1_L = 10, R_NCO1_H = 11, R_DSP_LD = 64;

integer i, t;
initial begin
  if (!$value$plusargs("nout=%d", nout))       nout = 400;
  if (!$value$plusargs("dly_old=%d", dly_old)) dly_old = 0;
  if (!$value$plusargs("dly_new=%d", dly_new)) dly_new = 0;
  if (!$value$plusargs("ucode=%s", ucode_file)) begin
    $display("FATAL: +ucode=<file> required"); $finish;
  end
  if (!$value$plusargs("outdir=%s", outdir))   outdir = ".";
  $readmemh(ucode_file, ucode);
  f_old = $fopen({outdir, "/out_old.txt"});
  f_new = $fopen({outdir, "/out_new.txt"});
  f_fo  = $fopen({outdir, "/fir_old.txt"});
  f_fn  = $fopen({outdir, "/fir_new.txt"});
  if ($test$plusargs("vcd")) begin
    $dumpfile({outdir, "/tb.vcd"});
    $dumpvars(0, tb_usdr_tx_chain_ex);
  end

  repeat (20) @(posedge cfg_clk);
  cfg_rst <= 1'b0;
  repeat (20) @(posedge cfg_clk);

  // usdr_ctrl.c: reset pulse, program load, then reset pulse again
  wr({1'b0, R_RESET, 24'd7});
  wr({1'b0, R_RESET, 24'd0});
  for (i = 0; i < 1280; i = i + 1)
    wr({1'b0, R_DSP_LD, 16'h0, ucode[i]});

  wr({1'b0, R_DC_GEN, 8'd0, 16'd0});  // DC test generator off (power-up 0 on HW, X in sim)
  wr({1'b0, R_IQ0, 24'h7FFFFF});    // amp I
  wr({1'b0, R_IQ1, 24'h7C0000});    // amp Q
  wr({1'b0, R_IQ2, 24'h030000});    // tan I
  wr({1'b0, R_IQ3, 24'hFD8000});    // tan Q
  wr({1'b0, R_DCCTRL, 12'hFE7, 12'h019});
  wr({1'b0, R_NCO0_L, 8'h0, NCO0[15:0]});
  wr({1'b0, R_NCO0_H, 8'h0, NCO0[31:16]});
  wr({1'b0, R_NCO1_L, 8'h0, NCO1[15:0]});
  wr({1'b0, R_NCO1_H, 8'h0, NCO1[31:16]});

  wr({1'b0, R_RESET, 24'd7});
  repeat (10) @(posedge cfg_clk);
  wr({1'b0, R_RESET, 24'd0});
  repeat (40) @(posedge cfg_clk);

  i_enable <= 1'b1;
  src_go   <= 1'b1;

  for (t = 0; t < 5000 && !(n_old >= nout && n_new >= nout); t = t + 1)
    #1000;
  if (n_old >= nout && n_new >= nout)
    $display("DONE: %0d pairs from each DUT", nout);
  else
    $display("TIMEOUT: old %0d new %0d pairs", n_old, n_new);
  $display("old FIR output duty: %0d valid in %0d o_clk/2 cycles", duty_v, duty_cyc);
  $fclose(f_old); $fclose(f_new); $fclose(f_fo); $fclose(f_fn);
  $finish;
end

endmodule
