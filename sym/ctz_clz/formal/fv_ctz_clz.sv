// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for ctz_clz (SymbiYosys).
//
// ctz_clz is purely combinational, so a single-step proof over a free input
// is exhaustive: the solver checks every possible data_i value.
//
// The top level instantiates ctz_clz for every width BITS_MIN..BITS_MAX and
// every mode (CLZ = 0/1, ZERO_IF_NONE = 0/1); all instances share the free
// input vector (each uses its low BITS bits).
//
// Specification (written independently of the reduction-tree RTL; p = num_o):
//   S1  zero_o == (data_i == 0)
//   S2  data_i == 0: num_o == (ZERO_IF_NONE ? 0 : BITS-1)
//   data_i != 0:
//   S3  p < BITS
//   S4  CTZ: data_i[p] == 1             CLZ: data_i[BITS-1-p] == 1
//   S5  CTZ: data_i[p-1:0] == 0         CLZ: data_i[BITS-1 -: p] == 0
//       (no set bit before the reported one)
//   S3..S5 define p uniquely, so together they are a complete functional
//   specification.
//
// Defines:
//   FV_COVER  - cover statements only (every index and the empty input are
//               reachable in every instance)
//   FV_BAD    - S5 replaced by its mirror ("no set bit AFTER the reported
//               one", i.e. the wrong priority direction). Must FAIL; shows
//               the harness is not vacuous.
`default_nettype none

module fv_ctz_clz_chk #(
    parameter integer BITS         = 8,
    parameter integer CLZ          = 0,
    parameter integer ZERO_IF_NONE = 0
) (
    input wire [BITS-1:0] data_i
);

localparam integer LOG_BITS = (BITS > 1) ? $clog2(BITS) : 1;

wire [LOG_BITS-1:0] num_o;
wire                zero_o;

ctz_clz #(
    .BITS(BITS), .CLZ(CLZ), .ZERO_IF_NONE(ZERO_IF_NONE)
) dut (
    .data_i(data_i), .num_o(num_o), .zero_o(zero_o)
);

`ifdef FORMAL
// 64-bit working copies keep shifts well defined for any p <= BITS <= 32
wire [63:0] f_d    = {{(64-BITS){1'b0}}, data_i};
wire [63:0] f_p    = {{(64-LOG_BITS){1'b0}}, num_o};
wire [63:0] f_lo_p = (64'd1 << f_p) - 64'd1;       // p ones at the bottom
// bit position of the reported bit, and "before it" / "after it" masks
wire [63:0] f_pos    = CLZ ? (BITS - 1 - f_p) : f_p;
wire [63:0] f_before = CLZ ? (f_lo_p << (BITS - f_p)) : f_lo_p;
wire [63:0] f_after  = ((64'd1 << BITS) - 64'd1) & ~f_before & ~(64'd1 << f_pos);

`ifdef FV_COVER
genvar c;
generate
for (c = 0; c < BITS; c = c + 1) begin : g_cov
    always @(*) cover(!zero_o && num_o == c);
end
endgenerate
always @(*) cover(zero_o);
`else
always @(*) begin
    // S1
    assert(zero_o == (data_i == {BITS{1'b0}}));

    if (data_i == {BITS{1'b0}}) begin
        // S2
        assert(num_o == (ZERO_IF_NONE ? 0 : BITS - 1));
    end else begin
        // S3
        assert(f_p < BITS);
        // S4
        assert(f_d[f_pos[5:0]]);
`ifdef FV_BAD
        assert((f_d & f_after) == 64'd0);
`else
        // S5
        assert((f_d & f_before) == 64'd0);
`endif
    end
end
`endif
`endif

endmodule


module fv_ctz_clz #(
    parameter integer BITS_MIN = 1,
    parameter integer BITS_MAX = 8
) (
    input wire [BITS_MAX-1:0] data_i
);

genvar w, m;
generate
for (w = BITS_MIN; w <= BITS_MAX; w = w + 1) begin : g_w
    for (m = 0; m < 4; m = m + 1) begin : g_m
        fv_ctz_clz_chk #(
            .BITS(w), .CLZ(m & 1), .ZERO_IF_NONE(m >> 1)
        ) chk (
            .data_i(data_i[w-1:0])
        );
    end
end
endgenerate

endmodule
