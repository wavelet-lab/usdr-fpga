// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2026 Wavelet Lab
//
// reconf_dsp_fir handshake testbench (BACKPRESSURE=1).
//
// Two identical DUTs are loaded with the same microcode program:
//   ref - input always valid, out_ready always high (reference stream)
//   dut - input gaps and out_ready patterns selected by plusargs
// Both see the same input sample sequence, so the dut output stream must be
// identical to the ref stream, independent of handshake timing.
//
// Checks:
//   - dut output equals ref output (after a constant startup offset, see below)
//   - ref interpolation ratio matches the program (catches samples lost even at
//     full rate, which a ref/dut comparison alone cannot see)
//   - AXI-S rules on every inter-stage link of the dut: tvalid is not dropped
//     and tdata does not change while stalled
//   - no deadlock
//
// Startup offset: after reset every sequencer holds the dummy command (omux and
// consume-input set), so each stage passes a few raw input samples through
// before its program starts. How many depends on input arrival time, which
// shifts the whole dut stream by a constant number of samples. The comparison
// finds that offset and checks the steady-state stream bit-exactly.
//
// Parameters:  UCODE  0:int(x2) 1:x2_S 2:x2_7 3:x4 4:x8 5:x16 6:x32 7:x64
//              RATIO  expected interpolation ratio of the program
//              EXT_RANGE  passed to both instances (extra internal MSBs, default 1)
//              MULTIPLEX_BITS  passed to both instances (2^n channels interleaved on the
//                     stream; input k is channel k % 2^n, out_channel is checked)
// Plusargs:    +omode=N  0 always ready, 1 random (+opct), 2 periodic
//                        (+pon/+poff), 3 random bursts, 4 periodic/free phases
//              +imode=N  0 always valid, 1 random gaps (+ipct = % valid)
//              +seed=N +nout=N +vcd
`timescale 1ns/100ps

module tb_reconf_dsp_fir;

parameter UCODE = 7;
parameter RATIO = 64;
parameter EXT_RANGE = 1;
parameter MULTIPLEX_BITS = 0;
localparam NC = 1 << MULTIPLEX_BITS;
localparam CW = (MULTIPLEX_BITS > 0) ? MULTIPLEX_BITS : 1;

localparam STAGES   = 8;
localparam CHK_FROM = 700;   // first dut output index compared (past startup)
localparam MAX_OFF  = 600;   // startup offset search range, in samples
localparam DW       = 16 + EXT_RANGE;  // width of one sample on the inter-stage links

reg clk = 1'b0;
always #4 clk = ~clk;
reg rst = 1'b1;

`include "reconf_dsp_fir_ucode.vh"

wire [10240-1:0] rdump =
    (UCODE == 0) ? rdump_int      :
    (UCODE == 1) ? rdump_int_x2_S :
    (UCODE == 2) ? rdump_int_x2_7 :
    (UCODE == 3) ? rdump_int_x4   :
    (UCODE == 4) ? rdump_int_x8   :
    (UCODE == 5) ? rdump_int_x16  :
    (UCODE == 6) ? rdump_int_x32  : rdump_int_x64;

integer   cfg_idx;
reg       cfg_valid = 1'b0;
reg [7:0] cfg_data;

integer seed, omode, imode, nout, opct, ipct, pon, poff;

// Input sample k: sine table + small ramp, so samples are mostly distinct
function [15:0] sample(input integer k);
  reg [15:0] v;
  begin
    case (k % 6)
      0: v = 16'h61a8; 1: v = 16'hab6d; 2: v = 16'hcf2c;
      3: v = 16'h0000; 4: v = 16'h30d4; default: v = 16'h5493;
    endcase
    sample = ($signed(v) >>> 2) + (k % 61);
  end
endfunction

// ---------------------------------------------------------------- ref
integer    ref_icnt = 0, ref_ocnt = 0;
wire       ref_ivalid = !rst;
wire       ref_iready;
wire       ref_ovalid;
wire [15:0] ref_odata;

reconf_dsp_fir #(.IN_WIDTH(16), .CHANS(1), .OUT_WIDTH(16), .CFG_WIDTH(8), .STAGES(STAGES),
                 .BACKPRESSURE(1), .HAS_C_PORT(1), .EXT_RANGE(EXT_RANGE), .MULTIPLEX_BITS(MULTIPLEX_BITS)) ref_fir (
  .rst(rst), .clk(clk),
  .in_valid(ref_ivalid), .in_data(sample(ref_icnt)), .in_channel(ref_icnt % NC), .in_ready(ref_iready),
  .out_valid(ref_ovalid), .out_data(ref_odata), .out_ready(1'b1),
  .cfg_valid(cfg_valid), .cfg_data(cfg_data), .cfg_e_omux({STAGES{1'b0}}), .alarm_ovf());

reg [15:0] ref_out [0:200000];
always @(posedge clk) if (!rst) begin
  if (ref_ivalid && ref_iready) ref_icnt <= ref_icnt + 1;
  if (ref_ovalid) begin ref_out[ref_ocnt] <= ref_odata; ref_ocnt <= ref_ocnt + 1; end
end

// ---------------------------------------------------------------- dut
integer    dut_icnt = 0, dut_ocnt = 0;
reg        dut_ivalid;
reg [15:0] dut_idata;
reg [CW-1:0] dut_ichan;
wire [CW-1:0] dut_ochan;
wire       dut_iready;
wire       dut_ovalid;
wire [15:0] dut_odata;
reg        dut_oready;

reconf_dsp_fir #(.IN_WIDTH(16), .CHANS(1), .OUT_WIDTH(16), .CFG_WIDTH(8), .STAGES(STAGES),
                 .BACKPRESSURE(1), .HAS_C_PORT(1), .EXT_RANGE(EXT_RANGE), .MULTIPLEX_BITS(MULTIPLEX_BITS)) dut (
  .rst(rst), .clk(clk),
  .in_valid(dut_ivalid), .in_data(dut_idata), .in_channel(dut_ichan), .in_ready(dut_iready),
  .out_valid(dut_ovalid), .out_data(dut_odata), .out_channel(dut_ochan), .out_ready(dut_oready),
  .cfg_valid(cfg_valid), .cfg_data(cfg_data), .cfg_e_omux({STAGES{1'b0}}), .alarm_ovf());

// AXI-S source with optional gaps
reg ivgo;
always @(posedge clk) begin
  if (rst) begin
    dut_ivalid <= 1'b0;
    dut_idata  <= 16'h0;
  end else if (!dut_ivalid || dut_iready) begin
    if (dut_ivalid && dut_iready) dut_icnt = dut_icnt + 1;
    ivgo = (imode == 0) ? 1'b1 : (($urandom(seed) % 100) < ipct);
    dut_ivalid <= ivgo;
    dut_idata  <= ivgo ? sample(dut_icnt) : 16'hxxxx;
    dut_ichan  <= dut_icnt % NC;
  end
end

// Sink ready patterns
integer cyc = 0;
always @(posedge clk) begin
  cyc <= cyc + 1;
  case (omode)
    0:       dut_oready <= 1'b1;
    1:       dut_oready <= ($urandom(seed) % 100) < opct;
    2:       dut_oready <= (cyc % (pon + poff)) < pon;
    3:       dut_oready <= (((cyc / pon) % 7) < 3) ? (($urandom(seed) % 100) < opct) : 1'b1;
    default: dut_oready <= ((cyc / 997) % 2) ? 1'b1 : ((cyc % (pon + poff)) < pon);
  endcase
end

integer errs = 0;
reg [15:0] dut_out [0:200000];
always @(posedge clk) if (!rst && dut_ovalid && dut_oready) begin
  dut_out[dut_ocnt] <= dut_odata;
  dut_ocnt <= dut_ocnt + 1;
  if (MULTIPLEX_BITS > 0 && dut_ochan != dut_ocnt % NC) begin
    errs = errs + 1;
    if (errs < 6) $display("ERROR %0t: out_channel %0d for output %0d, expected %0d", $time, dut_ochan, dut_ocnt, dut_ocnt % NC);
  end
end

// ---------------------------------------------------------------- AXI-S monitors

genvar g;
generate for (g = 0; g <= STAGES; g = g + 1) begin : axis_mon
  wire        v = dut.csscade_data_v[g];
  wire        r = dut.csscade_data_r[g];
  wire [DW-1:0] d = dut.cascade_data[DW * g +: DW];
  reg         pv = 1'b0, pr = 1'b0;
  reg  [DW-1:0] pd;
  always @(posedge clk) begin
    if (!rst && pv && !pr) begin
      if (!v) begin
        $display("ERROR %0t: link %0d tvalid dropped without handshake", $time, g);
        errs = errs + 1;
      end else if (d !== pd) begin
        $display("ERROR %0t: link %0d tdata changed while stalled", $time, g);
        errs = errs + 1;
      end
    end
    pv <= v; pr <= r; pd <= d;
  end
end endgenerate

// ---------------------------------------------------------------- final checks
task check_ratio;
  integer exp_out, tol;
  begin
    // pipeline latency is a few input samples; a lost-sample bug is far off
    exp_out = ref_icnt * RATIO;
    tol     = 16 * RATIO + 64;
    if (ref_ocnt < exp_out - tol || ref_ocnt > exp_out + tol) begin
      $display("ERROR: ref ratio: %0d in -> %0d out, expected about x%0d", ref_icnt, ref_ocnt, RATIO);
      errs = errs + 1;
    end
  end
endtask

task check_stream;
  integer off, k, m, n, nz, found, last;
  begin
    last  = dut_ocnt - 1;
    found = 0;
    // locate the startup offset with a 64-sample window, then check everything
    for (off = -MAX_OFF; off <= MAX_OFF && !found; off = off + 1) begin
      m = 0;
      for (k = CHK_FROM; k < CHK_FROM + 64 && m == 0; k = k + 1)
        if (ref_out[k + off] !== dut_out[k]) m = 1;
      if (m == 0) begin
        found = 1;
        n = 0; nz = 0;
        for (k = CHK_FROM; k <= last; k = k + 1) begin
          if (dut_out[k] !== 16'h0) nz = nz + 1;
          if (k + off >= ref_ocnt) begin
            $display("ERROR: ref stream too short for dut[%0d]", k); errs = errs + 1; k = last + 1;
          end else if (ref_out[k + off] !== dut_out[k]) begin
            if (n < 6) $display("ERROR: out[%0d] = %h, expected %h", k, dut_out[k], ref_out[k + off]);
            n = n + 1;
          end
        end
        errs = errs + n;
        if (nz < (last - CHK_FROM) / 2) begin
          $display("ERROR: output mostly zero, comparison is not meaningful"); errs = errs + 1;
        end
        if (off != 0) $display("note: startup offset %0d samples", off);
      end
    end
    if (!found) begin
      $display("ERROR: dut stream does not match ref at any offset within +-%0d", MAX_OFF);
      errs = errs + 1;
    end
  end
endtask

integer timeout;
initial begin
  if (!$value$plusargs("seed=%d", seed)) seed = 1;
  if (!$value$plusargs("omode=%d", omode)) omode = 0;
  if (!$value$plusargs("imode=%d", imode)) imode = 0;
  if (!$value$plusargs("opct=%d", opct))   opct  = 50;
  if (!$value$plusargs("ipct=%d", ipct))   ipct  = 70;
  if (!$value$plusargs("pon=%d", pon))     pon   = 1;
  if (!$value$plusargs("poff=%d", poff))   poff  = 1;
  if (!$value$plusargs("nout=%d", nout))   nout  = 2000;
  if ($test$plusargs("vcd")) begin
    $dumpfile("tb_reconf_dsp_fir.vcd");
    $dumpvars(0, tb_reconf_dsp_fir);
  end

  // load microcode while in reset
  @(posedge clk);
  for (cfg_idx = 0; cfg_idx < 1280; cfg_idx = cfg_idx + 1) begin
    #1;
    cfg_data  = rdump[8 * cfg_idx +: 8];
    cfg_valid = 1'b1;
    @(posedge clk);
  end
  #1 cfg_valid = 1'b0;
  #41 rst = 1'b0;

  timeout = 0;
  while (dut_ocnt < nout && timeout < 400000) begin
    @(posedge clk);
    timeout = timeout + 1;
  end
  if (dut_ocnt < nout) begin
    $display("ERROR: deadlock/timeout: dut produced %0d of %0d outputs (%0d inputs taken)", dut_ocnt, nout, dut_icnt);
    errs = errs + 1;
  end else begin
    check_ratio;
    check_stream;
  end

  $display("ucode=%0d ref %0d->%0d dut %0d->%0d omode=%0d imode=%0d opct=%0d ipct=%0d pon=%0d poff=%0d",
           UCODE, ref_icnt, ref_ocnt, dut_icnt, dut_ocnt, omode, imode, opct, ipct, pon, poff);
  if (errs == 0) $display("PASS");
  else           $display("FAIL errors=%0d", errs);
  $finish;
end

endmodule
