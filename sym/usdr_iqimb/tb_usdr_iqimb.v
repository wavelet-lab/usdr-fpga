// IQ imbalance correction test for the uSDR RX/TX chains: usdr_rx_chain, usdr_rx_chain_ex,
// usdr_tx_chain, usdr_tx_chain_ex (L_*_CHANS = 2) in one bench.
//
// Each chain gets the host configuration sequence of usdr_ctrl.c with a bypass FIR program,
// both NCOs at 0 Hz (CORDIC rotates by 0), DC correction off and the IQ imbalance registers
// CFG_REG_IQIMB_0..3 (AMP_I, AMP_Q, TAN_I, TAN_Q) from plusargs. Stimulus is two complex
// tones plus a little noise on RX ADC I/Q and on TX channel 0 (channel 1 = 0). Every input
// sample and every output sample is dumped; iqimb_check.py fits the 2x2 matrix
// [I'; Q'] = M [I; Q] + offset and compares it with the matrix the host intends.
//
// Plusargs: +ucode=<bp.mem>  +rxiq0..3=<hex24>  +txiq0..3=<hex24>  +nout=N
//           +outdir=<dir>  +vcd
`timescale 1ns/1ps

module tb_usdr_iqimb;

localparam L_CHANS = 2;
localparam W       = 32 * L_CHANS;

reg clk = 1'b0;           // RX i_clk and TX o_clk: 200 MHz interleaved I/Q
always #2.5 clk = ~clk;
reg cfg_clk = 1'b0;       // 125 MHz
always #4 cfg_clk = ~cfg_clk;

reg cfg_rst  = 1'b1;
reg i_enable = 1'b0;
reg go       = 1'b0;

integer nout;
reg [1023:0] ucode_file, outdir;
reg [7:0]  ucode [0:1279];
reg [23:0] rxiq [0:3];
reg [23:0] txiq [0:3];

// ---------------------------------------------------------------- stimulus
function integer noise(input integer k);
  reg [31:0] h;
  begin
    h = k * 32'h9E3779B1 + 32'h55AA;
    h = h ^ (h >> 15);
    h = h * 32'h85EBCA77;
    h = h ^ (h >> 13);
    noise = $signed({1'b0, h[5:0]}) - 32;
  end
endfunction

// complex stimulus z(k) = a1 exp(j w1 k) + a2 exp(-j w2 k), scaled to full scale fs
function [31:0] tone(input integer k, input real fs);   // { Q[15:0], I[15:0] }
  real p1, p2, vi, vq;
  integer ii, qq;
  begin
    p1 = 6.283185307179586 * 0.0371 * k;
    p2 = 6.283185307179586 * 0.1137 * k;
    vi = fs * (0.55 * $cos(p1) + 0.25 * $cos(p2));
    vq = fs * (0.55 * $sin(p1) - 0.25 * $sin(p2));
    ii = $rtoi(vi) + noise(2 * k);
    qq = $rtoi(vq) + noise(2 * k + 1);
    tone = { qq[15:0], ii[15:0] };
  end
endfunction

// ---------------------------------------------------------------- RX DUTs
// interleaved ADC stream: even samples I (i_sel = 0), odd samples Q; 12 bit
integer    cyc = 0;
reg [11:0] adc_d;
reg        adc_s;
reg [31:0] rx_pair;
integer    f_rxin, n_rxin = 0;
always @(posedge clk) begin
  cyc <= cyc + 1;
  if (cyc[0] == 1'b0) rx_pair = tone(cyc / 2, 1900.0);
  adc_d <= #1.25 (cyc[0] ? rx_pair[27:16] : rx_pair[11:0]);
  adc_s <= #1.25 cyc[0];
  if (go && cyc[0] == 1'b0 && n_rxin < 4 * nout) begin
    $fdisplay(f_rxin, "%0d %0d", $signed(rx_pair[11:0]), $signed(rx_pair[27:16]));
    n_rxin <= n_rxin + 1;
  end
end

reg        rx_wvalid = 1'b0;
reg [31:0] rx_wdata  = 32'h0;
wire       rxo_clk_old, rxo_clk_new;
wire [W-1:0] rxo_old, rxo_new;
wire       rxv_old, rxv_new;

usdr_rx_chain #(.L_RX_CHANS(L_CHANS)) rx_old (
  .i_clk(clk), .i_data(adc_d), .i_sel(adc_s),
  .o_clk(rxo_clk_old), .o_data(rxo_old), .o_valid(rxv_old), .o_ready(1'b1), .o_rst(),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(rx_wvalid), .cfg_wready(), .cfg_wdata(rx_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(), .cfg_rx_rst());

usdr_rx_chain_ex #(.L_RX_CHANS(L_CHANS)) rx_new (
  .i_clk(clk), .i_data(adc_d), .i_sel(adc_s),
  .o_clk(rxo_clk_new), .o_data(rxo_new), .o_valid(rxv_new), .o_ready(1'b1), .o_rst(),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(rx_wvalid), .cfg_wready(), .cfg_wdata(rx_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(), .cfg_rx_rst());

// rx_*.txt: "ch0_I ch0_Q ch1_I ch1_Q" per output word
integer f_rxo, f_rxn, n_rxo = 0, n_rxn = 0;
always @(posedge rxo_clk_old) if (go && rxv_old && n_rxo < nout) begin
  $fdisplay(f_rxo, "%0d %0d %0d %0d", $signed(rxo_old[15:0]), $signed(rxo_old[31:16]), $signed(rxo_old[47:32]), $signed(rxo_old[63:48]));
  n_rxo <= n_rxo + 1;
end
always @(posedge rxo_clk_new) if (go && rxv_new && n_rxn < nout) begin
  $fdisplay(f_rxn, "%0d %0d %0d %0d", $signed(rxo_new[15:0]), $signed(rxo_new[31:16]), $signed(rxo_new[47:32]), $signed(rxo_new[63:48]));
  n_rxn <= n_rxn + 1;
end

// ---------------------------------------------------------------- TX DUTs
reg        tx_wvalid = 1'b0;
reg [31:0] tx_wdata  = 32'h0;
wire       txi_clk_old, txi_clk_new;
reg [W-1:0] txd_old, txd_new;
reg        txv_old = 1'b0, txv_new = 1'b0;
wire       txr_old, txr_new;
wire [11:0] dac_old, dac_new;
wire       sel_old, sel_new;

usdr_tx_chain #(.L_TX_CHANS(L_CHANS)) tx_old (
  .o_clk(clk), .o_data(dac_old), .o_sel(sel_old), .o_clk_fwd(),
  .i_clk(txi_clk_old), .i_data(txd_old), .i_valid(txv_old), .i_ready(txr_old), .i_rst(), .i_enable(i_enable),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(tx_wvalid), .cfg_wready(), .cfg_wdata(tx_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(), .cfg_tx_rst());

usdr_tx_chain_ex #(.L_TX_CHANS(L_CHANS)) tx_new (
  .o_clk(clk), .o_data(dac_new), .o_sel(sel_new), .o_clk_fwd(),
  .i_clk(txi_clk_new), .i_data(txd_new), .i_valid(txv_new), .i_ready(txr_new), .i_rst(), .i_enable(i_enable),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(tx_wvalid), .cfg_wready(), .cfg_wdata(tx_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(), .cfg_tx_rst());

// sources: always valid, word k = { ch1 = 0, ch0 = tone(k) }; tx*_in.txt "I Q" per accepted word
integer k_old = 0, k_new = 0, f_txio, f_txin;
always @(posedge txi_clk_old) if (go) begin
  if (txv_old && txr_old) begin
    if (k_old < 4 * nout) $fdisplay(f_txio, "%0d %0d", $signed(txd_old[15:0]), $signed(txd_old[31:16]));
    k_old = k_old + 1;
  end
  txv_old <= 1'b1;
  txd_old <= { 32'h0, tone(k_old, 24000.0) };
end
always @(posedge txi_clk_new) if (go) begin
  if (txv_new && txr_new) begin
    if (k_new < 4 * nout) $fdisplay(f_txin, "%0d %0d", $signed(txd_new[15:0]), $signed(txd_new[31:16]));
    k_new = k_new + 1;
  end
  txv_new <= 1'b1;
  txd_new <= { 32'h0, tone(k_new, 24000.0) };
end

// DAC pairs: I (SEL = 1) then Q (SEL = 0); tx*_out.txt "I Q" (12-bit signed)
integer f_txoo, f_txon, n_txo = 0, n_txn = 0;
reg     p_old = 1'b0, p_new = 1'b0;
reg [11:0] di_old, di_new;
always @(negedge clk) begin
  if (sel_old) begin di_old <= dac_old; p_old <= 1'b1; end
  else if (p_old) begin
    p_old <= 1'b0;
    if (n_txo < nout) begin $fdisplay(f_txoo, "%0d %0d", $signed(di_old), $signed(dac_old)); n_txo <= n_txo + 1; end
  end
  if (sel_new) begin di_new <= dac_new; p_new <= 1'b1; end
  else if (p_new) begin
    p_new <= 1'b0;
    if (n_txn < nout) begin $fdisplay(f_txon, "%0d %0d", $signed(di_new), $signed(dac_new)); n_txn <= n_txn + 1; end
  end
end

// ---------------------------------------------------------------- config
task wr_rx(input [31:0] v);
  begin
    @(posedge cfg_clk); rx_wvalid <= 1'b1; rx_wdata <= v;
    @(posedge cfg_clk); rx_wvalid <= 1'b0;
    repeat (2) @(posedge cfg_clk);
  end
endtask
task wr_tx(input [31:0] v);
  begin
    @(posedge cfg_clk); tx_wvalid <= 1'b1; tx_wdata <= v;
    @(posedge cfg_clk); tx_wvalid <= 1'b0;
    repeat (2) @(posedge cfg_clk);
  end
endtask

localparam [6:0] R_RESET = 0, R_DCCTRL = 1, R_IQ0 = 2, R_DC_GEN = 7,
                 R_NCO0_L = 8, R_NCO0_H = 9, R_NCO1_L = 10, R_NCO1_H = 11, R_DSP_LD = 64;


integer i, t;
reg [23:0] a, b, c, d;
initial begin
  if (!$value$plusargs("nout=%d", nout)) nout = 1500;
  if (!$value$plusargs("ucode=%s", ucode_file)) begin $display("FATAL: +ucode=<file> required"); $finish; end
  if (!$value$plusargs("outdir=%s", outdir)) outdir = ".";
  if (!$value$plusargs("rxiq0=%h", a) || !$value$plusargs("rxiq1=%h", b) ||
      !$value$plusargs("rxiq2=%h", c) || !$value$plusargs("rxiq3=%h", d)) begin $display("FATAL: +rxiq0..3=<hex>"); $finish; end
  rxiq[0] = a; rxiq[1] = b; rxiq[2] = c; rxiq[3] = d;
  if (!$value$plusargs("txiq0=%h", a) || !$value$plusargs("txiq1=%h", b) ||
      !$value$plusargs("txiq2=%h", c) || !$value$plusargs("txiq3=%h", d)) begin $display("FATAL: +txiq0..3=<hex>"); $finish; end
  txiq[0] = a; txiq[1] = b; txiq[2] = c; txiq[3] = d;
  $display("RX IQIMB %h %h %h %h  TX IQIMB %h %h %h %h", rxiq[0], rxiq[1], rxiq[2], rxiq[3], txiq[0], txiq[1], txiq[2], txiq[3]);
  $readmemh(ucode_file, ucode);
  f_rxin = $fopen({outdir, "/rx_in.txt"});
  f_rxo  = $fopen({outdir, "/rx_old.txt"});
  f_rxn  = $fopen({outdir, "/rx_new.txt"});
  f_txio = $fopen({outdir, "/tx_old_in.txt"});
  f_txin = $fopen({outdir, "/tx_new_in.txt"});
  f_txoo = $fopen({outdir, "/tx_old.txt"});
  f_txon = $fopen({outdir, "/tx_new.txt"});
  if ($test$plusargs("vcd")) begin $dumpfile({outdir, "/tb.vcd"}); $dumpvars(0, tb_usdr_iqimb); end

  repeat (20) @(posedge cfg_clk);
  cfg_rst <= 1'b0;
  repeat (20) @(posedge cfg_clk);

  // RX, usdr_ctrl.c order: reset, FIR program, NCOs, corrections, release
  wr_rx({1'b0, R_RESET, 24'd15});
  wr_rx({1'b0, R_RESET, 24'd9});
  for (i = 0; i < 1280; i = i + 1) wr_rx({1'b0, R_DSP_LD, 16'h0, ucode[i]});
  wr_rx({1'b0, R_NCO0_L, 24'd0}); wr_rx({1'b0, R_NCO0_H, 24'd0});
  wr_rx({1'b0, R_NCO1_L, 24'd0}); wr_rx({1'b0, R_NCO1_H, 24'd0});
  wr_rx({1'b0, R_DCCTRL, 24'd0});
  for (i = 0; i < 4; i = i + 1) wr_rx({1'b0, R_IQ0 + i[6:0], rxiq[i]});
  wr_rx({1'b0, R_RESET, 24'd1});
  repeat (50) @(posedge cfg_clk);
  wr_rx({1'b0, R_RESET, 24'd0});

  // TX: reset, FIR program, corrections, NCOs, reset pulse, release
  wr_tx({1'b0, R_RESET, 24'd7});
  wr_tx({1'b0, R_RESET, 24'd0});
  for (i = 0; i < 1280; i = i + 1) wr_tx({1'b0, R_DSP_LD, 16'h0, ucode[i]});
  wr_tx({1'b0, R_DC_GEN, 24'd0});
  for (i = 0; i < 4; i = i + 1) wr_tx({1'b0, R_IQ0 + i[6:0], txiq[i]});
  wr_tx({1'b0, R_DCCTRL, 24'd0});
  wr_tx({1'b0, R_NCO0_L, 24'd0}); wr_tx({1'b0, R_NCO0_H, 24'd0});
  wr_tx({1'b0, R_NCO1_L, 24'd0}); wr_tx({1'b0, R_NCO1_H, 24'd0});
  wr_tx({1'b0, R_RESET, 24'd7});
  repeat (10) @(posedge cfg_clk);
  wr_tx({1'b0, R_RESET, 24'd0});
  repeat (40) @(posedge cfg_clk);

  i_enable <= 1'b1;
  go       <= 1'b1;

  for (t = 0; t < 10000 && !(n_rxo >= nout && n_rxn >= nout && n_txo >= nout && n_txn >= nout); t = t + 1)
    #1000;
  $display("%s: rx old %0d new %0d, tx old %0d new %0d samples",
           (n_rxo >= nout && n_rxn >= nout && n_txo >= nout && n_txn >= nout) ? "DONE" : "TIMEOUT",
           n_rxo, n_rxn, n_txo, n_txn);
  $fclose(f_rxin); $fclose(f_rxo); $fclose(f_rxn); $fclose(f_txio); $fclose(f_txin); $fclose(f_txoo); $fclose(f_txon);
  $finish;
end

endmodule
