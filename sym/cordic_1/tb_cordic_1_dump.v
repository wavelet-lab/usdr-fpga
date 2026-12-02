`timescale 1ns / 1ps
// Drives cordic_1 (netlist or model) with random vectors, dumps "phase x y" per input and
// "x y" per output valid. Valid pattern: mostly continuous with random gaps.
module tb_cordic_1_dump;
reg clk = 0;
always #2.5 clk = ~clk;
reg rstn = 0;
reg        v = 0;
reg [23:0] ph = 0;
reg [47:0] xy = 0;
wire       ov;
wire [47:0] od;
cordic_1 dut(.aclk(clk), .aresetn(rstn),
  .s_axis_phase_tvalid(v), .s_axis_phase_tdata(ph),
  .s_axis_cartesian_tvalid(v), .s_axis_cartesian_tdata(xy),
  .m_axis_dout_tvalid(ov), .m_axis_dout_tdata(od));
integer fi, fo, n, first_in, first_out, N, seed, mode;
integer cyc = 0;   // clock edge counter (NBA, no race with the stimulus / monitor)
always @(posedge clk) cyc <= cyc + 1;
reg signed [16:0] x, y, p;
initial begin
  if (!$value$plusargs("n=%d", N)) N = 20000;
  if (!$value$plusargs("seed=%d", seed)) seed = 1;
  fi = $fopen("in.txt", "w"); fo = $fopen("out.txt", "w");
  n = 0; first_in = -1; first_out = -1;
  repeat (20) @(posedge clk);
  rstn <= 1;
  repeat (5) @(posedge clk);
  while (n < N) begin
    @(posedge clk);
    if (($random(seed) & 7) != 0 || n < 64) begin
      mode = $random(seed) & 15;
      // phase: full valid range [-1, 1] * pi in 2Q14 (sign extended to 17 bits)
      p = $random(seed) % 16385;
      if (mode == 0) p = 16384; else if (mode == 1) p = -16384; else if (mode == 2) p = 0;
      else if (mode == 3) p = 8192; else if (mode == 4) p = -8192;
      x = $random(seed) % 32769; y = $random(seed) % 32769;
      if (mode == 5) begin x = 32767; y = 32767; end
      if (mode == 6) begin x = -32768; y = -32768; end
      if (mode == 7) begin x = 32768; y = 0; end
      v <= 1; ph <= {7'h0, p}; xy <= {7'h0, y, 7'h0, x};
      $fdisplay(fi, "%0d %0d %0d %0d", cyc, p, x, y);
      if (first_in < 0) first_in = cyc;
      n = n + 1;
    end else begin
      v <= 0; ph <= 24'hx; xy <= 48'hx;
    end
  end
  @(posedge clk); v <= 0;
  repeat (60) @(posedge clk);
  $fclose(fi); $fclose(fo);
  $display("first_in %0d first_out %0d", first_in, first_out);
  $finish;
end
always @(posedge clk) if (rstn && ov) begin
  if (first_out < 0) first_out = cyc;
  $fdisplay(fo, "%0d %0d %0d %h", cyc, $signed(od[16:0]), $signed(od[40:24]), od);
end
endmodule
