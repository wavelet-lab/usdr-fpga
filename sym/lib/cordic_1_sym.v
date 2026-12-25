`timescale 1ns / 1ps
`default_nettype none

// Simulation model of the cordic_1 IP (hw/usdr/ip/cordic_1/cordic_1.xci, CORDIC v6.0):
//   Rotate, Parallel, Maximum pipelining, SignedFraction X/Y 17 bit in / 17 bit out,
//   Scaled_Radians 17-bit phase, coarse rotation, Embedded_Multiplier compensation,
//   Truncate, NonBlocking, aresetn. AXIS layout as the IP:
//     s_axis_phase_tdata     [16:0]  phase, 2Q14 in units of pi
//     s_axis_cartesian_tdata [16:0]  X (1Q15),  [40:24] Y
//     m_axis_dout_tdata      [16:0]  X,         [40:24] Y   (sign extended to byte lanes)
//   Latency 24 clocks (input sampled at edge n, output sampled downstream at edge n + 24),
//   one sample per clock, as the IP netlist.
//
// Two implementations:
//   default             integer replica of the core's datapath (exact quadrant pre-rotation,
//                       15 micro-rotations i = 1..15 with 21-bit internal precision, 20-bit
//                       compensation multiplier). Not bit exact: about 8% of output words
//                       differ from the IP by 1 LSB in X or Y. Pure Verilog (iverilog / xsim).
//   `define CORDIC_1_DPI bit exact, calls the Xilinx bit-accurate C model through DPI-C
//                       (cordic_1_dpi.c, xsim only; build helper sym/lib/cordic_1_dpi.sh).
//
// Check against the IP netlist: sym/cordic_1/run_dump.sh (the C model matches the netlist
// bit for bit on 20000 random vectors).

module cordic_1 (
    input  wire        aclk,
    input  wire        aresetn,
    input  wire        s_axis_phase_tvalid,
    input  wire [23:0] s_axis_phase_tdata,
    input  wire        s_axis_cartesian_tvalid,
    input  wire [47:0] s_axis_cartesian_tdata,
    output wire        m_axis_dout_tvalid,
    output wire [47:0] m_axis_dout_tdata
);

localparam LATENCY = 24;   // input register to output register, as the IP netlist

`ifdef CORDIC_1_DPI
import "DPI-C" function longint cordic_1_dpi_rotate(input int phase, input int x, input int y);  // {y[16:0], x[16:0]}
`endif

function [33:0] rotate;   // {y[16:0], x[16:0]}
    input [16:0] phase;
    input [16:0] xin;
    input [16:0] yin;
    reg signed [63:0] x, y, t, z;
    reg signed [63:0] atan;
    reg [1:0] q;
    integer i;
    begin
        x = $signed(xin);
        y = $signed(yin);
        z = $signed(phase);
        // coarse rotation by multiples of pi/2 into [-pi/4, pi/4] (exact in the IP)
        q = 2'd0;
        if (z > 4096)  begin z = z - 8192; q = 2'd1; end
        if (z > 4096)  begin z = z - 8192; q = 2'd2; end
        if (z < -4096) begin z = z + 8192; q = 2'd3; end
        if (z < -4096) begin z = z + 8192; q = 2'd2; end
        case (q)
            2'd1: begin t = x; x = -y; y = t;  end
            2'd2: begin x = -x; y = -y;        end
            2'd3: begin t = x; x = y;  y = -t; end
            default: ;
        endcase
        // 4 guard bits (19 fractional), phase 18 fractional bits (units of pi)
        x = x * 16;
        y = y * 16;
        z = z * 16;
        for (i = 1; i <= 15; i = i + 1) begin
            case (i)
                1: atan = 38688;  2: atan = 20442;  3: atan = 10377;  4: atan = 5208;
                5: atan = 2607;   6: atan = 1304;   7: atan = 652;    8: atan = 326;
                9: atan = 163;   10: atan = 81;    11: atan = 41;    12: atan = 20;
               13: atan = 10;    14: atan = 5;     default: atan = 3;
            endcase
            if (z >= 0) begin
                t = x - tz_shift(y, i);
                y = y + tz_shift(x, i);
                z = z - atan;
            end else begin
                t = x + tz_shift(y, i);
                y = y - tz_shift(x, i);
                z = z + atan;
            end
            x = t;
        end
        // compensation 1 / prod(sqrt(1 + 2^-2i)), i = 1..15, Q20
        x = (x * 900502) >>> 24;
        y = (y * 900502) >>> 24;
        rotate = { y[16:0], x[16:0] };
    end
endfunction

// arithmetic shift truncating toward zero (closest fit to the core's internal rounding)
function signed [63:0] tz_shift;
    input signed [63:0] v;
    input integer       s;
    begin
        if (v < 0) tz_shift = -((-v) >>> s);
        else       tz_shift = v >>> s;
    end
endfunction

wire        in_valid = s_axis_phase_tvalid && s_axis_cartesian_tvalid;
reg  [33:0] in_res;

always @(*) begin
`ifdef CORDIC_1_DPI
    in_res = cordic_1_dpi_rotate($signed(s_axis_phase_tdata[16:0]),
                                 $signed(s_axis_cartesian_tdata[16:0]),
                                 $signed(s_axis_cartesian_tdata[40:24]));   // low 34 bits
`else
    in_res = rotate(s_axis_phase_tdata[16:0], s_axis_cartesian_tdata[16:0], s_axis_cartesian_tdata[40:24]);
`endif
end

reg  [33:0]        pipe_d [0:LATENCY-1];
reg  [LATENCY-1:0] pipe_v = {LATENCY{1'b0}};
integer k;

always @(posedge aclk) begin
    pipe_v <= { pipe_v[LATENCY-2:0], aresetn && in_valid };
    if (!aresetn) pipe_v <= {LATENCY{1'b0}};
    pipe_d[0] <= in_valid ? in_res : pipe_d[0];
    for (k = 1; k < LATENCY; k = k + 1)
        pipe_d[k] <= pipe_d[k - 1];
end

wire [16:0] out_x = pipe_d[LATENCY-1][16:0];
wire [16:0] out_y = pipe_d[LATENCY-1][33:17];

assign m_axis_dout_tvalid = pipe_v[LATENCY-1];
assign m_axis_dout_tdata  = { {7{out_y[16]}}, out_y, {7{out_x[16]}}, out_x };

endmodule

`default_nettype wire
