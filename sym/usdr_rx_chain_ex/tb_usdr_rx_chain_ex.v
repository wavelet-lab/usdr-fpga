// usdr_rx_chain (L_RX_CHANS=2, ISERDES, i_clk/2 DSP) vs usdr_rx_chain_ex (i_clk DSP,
// time-multiplexed CORDIC/FIR) equivalence testbench.
//
// Both DUTs get the same interleaved I/Q stream and the same configuration writes (host
// sequence of usdr_ctrl.c: resets, FIR microcode, NCO0/NCO1, release). The stream to the
// new DUT can be delayed by +dly_new clocks so that both DUTs start on the same ADC sample
// (reset release vs. data alignment differs between the two clock schemes); run_sim.sh
// measures that delay in a first pass. Output words of both DUTs are dumped to files and
// compared by cmp_out.py.
//
// Plusargs: +ucode=<file.mem> (1280 bytes, hex per line)  +nout=N  +dly_new=N (clocks)
//           +nco0=<hex> +nco1=<hex>  +seed=N  +outdir=<dir>  +vcd
`timescale 1ns/1ps

module tb_usdr_rx_chain_ex;

localparam L_CHANS = 2;
localparam OW      = 32 * L_CHANS;

// i_clk: 200 MHz interleaved I/Q, cfg: 125 MHz
reg i_clk = 1'b0;
always #2.5 i_clk = ~i_clk;
reg cfg_clk = 1'b0;
always #4 cfg_clk = ~cfg_clk;

reg cfg_rst = 1'b1;

integer nout, dly_new, seed;
reg [31:0] nco0, nco1;
reg [1023:0] ucode_file;
reg [1023:0] outdir;
reg [7:0]  ucode [0:1279];

// ---------------------------------------------------------------- stimulus
// sample k of the interleaved stream: k even = I, k odd = Q of pair k/2 (I on i_sel = 0)
function integer noise(input integer k);
  reg [31:0] h;
  begin
    h = k * 32'h9E3779B1 + seed;
    h = h ^ (h >> 15);
    h = h * 32'h85EBCA77;
    h = h ^ (h >> 13);
    noise = $signed({1'b0, h[7:0]}) - 128;
  end
endfunction

function [11:0] sample(input integer k);
  integer p, v;
  real ph;
  begin
    if (k < 0) begin
      sample = 12'h0;
    end else begin
      p  = k / 2;
      ph = 6.283185307179586 * 0.0123 * p;
      v  = (k % 2) ? $rtoi(1400.0 * $sin(ph) + 600.0 * $cos(ph * 3.7)) :
                     $rtoi(1400.0 * $cos(ph) - 500.0 * $sin(ph * 5.1));
      v  = v + noise(k);
      sample = v[11:0];
    end
  end
endfunction

integer    cyc = 0;
reg [11:0] d_old, d_new;
reg        s_old, s_new;
always @(posedge i_clk) begin
  cyc   <= cyc + 1;
  d_old <= #1.25 sample(cyc);
  s_old <= #1.25 cyc[0];
  d_new <= #1.25 sample(cyc - dly_new);
  s_new <= #1.25 (cyc - dly_new) & 1;
end

// ---------------------------------------------------------------- config bus
reg        cfg_wvalid = 1'b0;
reg [31:0] cfg_wdata  = 32'h0;

task wr(input [31:0] v);
  begin
    @(posedge cfg_clk);
    cfg_wvalid <= 1'b1;
    cfg_wdata  <= v;
    @(posedge cfg_clk);
    cfg_wvalid <= 1'b0;
    @(posedge cfg_clk);   // FIR cfg FIFO (32 deep) drains faster than this
  end
endtask

localparam [6:0] R_RESET = 0, R_DCCTRL = 1, R_NCO0_L = 8, R_NCO0_H = 9, R_NCO1_L = 10, R_NCO1_H = 11, R_DSP_LD = 64;

// ---------------------------------------------------------------- DUTs
wire          o_clk_old, o_clk_new;
wire [OW-1:0] o_data_old, o_data_new;
wire          o_valid_old, o_valid_new;
wire          o_rst_old, o_rst_new;
wire [31:0]   rdata_old, rdata_new;

usdr_rx_chain #(.L_RX_CHANS(L_CHANS)) dut_old (
  .i_clk(i_clk), .i_data(d_old), .i_sel(s_old),
  .o_clk(o_clk_old), .o_data(o_data_old), .o_valid(o_valid_old), .o_ready(1'b1), .o_rst(o_rst_old),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(cfg_wvalid), .cfg_wready(), .cfg_wdata(cfg_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(rdata_old),
  .cfg_rx_rst());

usdr_rx_chain_ex #(.L_RX_CHANS(L_CHANS)) dut_new (
  .i_clk(i_clk), .i_data(d_new), .i_sel(s_new),
  .o_clk(o_clk_new), .o_data(o_data_new), .o_valid(o_valid_new), .o_ready(1'b1), .o_rst(o_rst_new),
  .cfg_clk(cfg_clk), .cfg_rst(cfg_rst),
  .cfg_wvalid(cfg_wvalid), .cfg_wready(), .cfg_wdata(cfg_wdata),
  .cfg_rvalid(), .cfg_rready(1'b1), .cfg_rdata(rdata_new),
  .cfg_rx_rst());

// ---------------------------------------------------------------- monitors
integer f_old, f_new, f_al;
integer n_old = 0, n_new = 0;
integer a_old = 0, a_new = 0;

always @(posedge o_clk_old) if (o_valid_old && n_old < nout) begin
  $fdisplay(f_old, "%h", o_data_old);
  n_old <= n_old + 1;
end
always @(posedge o_clk_new) if (o_valid_new && n_new < nout) begin
  $fdisplay(f_new, "%h", o_data_new);
  n_new <= n_new + 1;
end

// first DC-corrected samples entering the CORDIC: used to align the input streams
always @(posedge dut_old.adc_clk) if (dut_old.adc_dccorr_valid && a_old < 16) begin
  $fdisplay(f_al, "old %0d %h %h", a_old, dut_old.adc_dccorr_i, dut_old.adc_dccorr_q);
  a_old <= a_old + 1;
end
always @(posedge dut_new.clk) if (dut_new.adc_dccorr_valid && a_new < 16) begin
  $fdisplay(f_al, "new %0d %h %h", a_new, dut_new.adc_dccorr_i, dut_new.adc_dccorr_q);
  a_new <= a_new + 1;
end

// ---------------------------------------------------------------- sequence
integer i;
initial begin
  if (!$value$plusargs("nout=%d", nout))       nout = 400;
  if (!$value$plusargs("dly_new=%d", dly_new)) dly_new = 0;
  if (!$value$plusargs("seed=%d", seed))       seed = 1;
  if (!$value$plusargs("nco0=%h", nco0))       nco0 = 32'h0B851EB8;   // +0.045 fs
  if (!$value$plusargs("nco1=%h", nco1))       nco1 = 32'hE6666666;   // -0.1 fs
  if (!$value$plusargs("ucode=%s", ucode_file)) begin
    $display("FATAL: +ucode=<file> required"); $finish;
  end
  if (!$value$plusargs("outdir=%s", outdir))   outdir = ".";
  $readmemh(ucode_file, ucode);
  f_old = $fopen({outdir, "/out_old.txt"});
  f_new = $fopen({outdir, "/out_new.txt"});
  f_al  = $fopen({outdir, "/align.txt"});
  if ($test$plusargs("vcd")) begin
    $dumpfile({outdir, "/tb.vcd"});
    $dumpvars(0, tb_usdr_rx_chain_ex);
  end

  repeat (20) @(posedge cfg_clk);
  cfg_rst <= 1'b0;
  repeat (20) @(posedge cfg_clk);

  // usdr_ctrl.c: reset everything, release the FIR cfg FIFO, load the program
  wr({1'b0, R_RESET, 24'd15});
  wr({1'b0, R_RESET, 24'd9});
  for (i = 0; i < 1280; i = i + 1)
    wr({1'b0, R_DSP_LD, 16'h0, ucode[i]});

  wr({1'b0, R_NCO0_L, 8'h0, nco0[15:0]});
  wr({1'b0, R_NCO0_H, 8'h0, nco0[31:16]});
  wr({1'b0, R_NCO1_L, 8'h0, nco1[15:0]});
  wr({1'b0, R_NCO1_H, 8'h0, nco1[31:16]});

  wr({1'b0, R_RESET, 24'd1});
  repeat (50) @(posedge cfg_clk);
  wr({1'b0, R_RESET, 24'd0});

  begin : waitdone
    integer t;
    for (t = 0; t < 5000 && !(n_old >= nout && n_new >= nout); t = t + 1)
      #1000;
  end
  if (n_old >= nout && n_new >= nout)
    $display("DONE: %0d words from each DUT", nout);
  else
    $display("TIMEOUT: old %0d new %0d words", n_old, n_new);
  $fclose(f_old); $fclose(f_new); $fclose(f_al);
  $finish;
end

endmodule
