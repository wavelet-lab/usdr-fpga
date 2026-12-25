// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
// CLEAN
//
// Count trailing zeros (CLZ=0) or leading zeros (CLZ=1), i.e. index of the
// first set bit counted from LSB (CTZ) or from MSB (CLZ). Typical use is a
// fixed-priority arbiter / encoder: lowest (CTZ) or highest (CLZ) request wins.
//
// If no bit is set, zero_o=1 and num_o is 0 (ZERO_IF_NONE=1) or BITS-1
// (ZERO_IF_NONE=0); num_o is not a valid index in that case, use zero_o.
//
// Algorithm
// ---------
// 1. Input conditioning. For CLZ the input is bit-reversed, so both modes
//    reduce to "find the lowest set bit". The vector is then zero-padded to
//    F_BITS = 2^LOG_BITS (padding sits above the real bits, so it never wins).
//
// 2. Binary reduction tree. Level k (k = 0..LOG_BITS) has F_BITS/2^k nodes;
//    node n covers the 2^k input bits [n*2^k +: 2^k] and carries:
//      v  - at least one bit in the range is set
//      ix - k-bit offset of the lowest set bit within the range
//    Level 0 is the input itself (v = bit, ix is empty). A node at level k
//    merges its low child L and high child H (both level k-1):
//      v  = L.v | H.v
//      ix = L.v ? {1'b0, L.ix}      // first set bit is in the low half
//               : {1'b1, H.ix}      // otherwise it is in the high half
//    i.e. each level decides one more index bit, MSB of the index last
//    (at the root). The root (level LOG_BITS, single node) gives
//    zero_o = ~v and the full index ix.
//
//    Example, BITS=8, CTZ, data_i = 8'b0110_1000 (lowest set bit = 3):
//
//      level 0  bit:   7   6   5   4   3   2   1   0
//                      0   1   1   0   1   0   0   0
//      level 1  v/ix:   1/0     1/1     1/1     0/1
//      level 2  v/ix:       1/01            1/11
//      level 3  v/ix:               1/011           -> num_o = 3
//
// 3. Empty input. When no bit is set every node takes the "high half" branch,
//    so ix ends up all ones = F_BITS-1. For power-of-2 BITS that already
//    equals BITS-1, otherwise a final mux substitutes BITS-1 (or 0 for
//    ZERO_IF_NONE).
//
// Cost: LOG_BITS levels of 2:1 muxes, roughly BITS LUTs, versus a linear
// priority chain. Vivado flattens either form well up to ~32 bits; the tree
// uses ~25-30% fewer LUTs at 32/64 bits and is faster at 64 bits.
//
`default_nettype none
module ctz_clz #(
    parameter BITS = 32,
    parameter CLZ  =  0,
    parameter LOG_BITS = (BITS > 1) ? $clog2(BITS) : 1,
    parameter ZERO_IF_NONE = 0
) (
    input wire [BITS-1:0]     data_i,
    output wire [LOG_BITS-1:0] num_o,
    output wire           zero_o
);

localparam F_BITS = 1 << LOG_BITS;

// Bit-reverse for CLZ, zero-pad up to power of 2
wire [F_BITS-1:0] d;

genvar i, k, n;
generate
for (i = 0; i < F_BITS; i = i + 1) begin : g_in
    if (i < BITS) begin : g_bit
        assign d[i] = CLZ ? data_i[BITS - 1 - i] : data_i[i];
    end else begin : g_pad
        assign d[i] = 1'b0;
    end
end

// Level k has F_BITS>>k nodes; node n covers bits [n*2^k +: 2^k] and holds
// v  - any bit set in the range
// ix - k-bit offset of the lowest set bit inside the range (all ones if none)
for (k = 0; k <= LOG_BITS; k = k + 1) begin : lv
    localparam N = F_BITS >> k;
    wire [N-1:0]               v;
    wire [N*(k > 0 ? k : 1)-1:0] ix;

    if (k == 0) begin : g_leaf
        assign v  = d;
        assign ix = {N{1'b0}};
    end else begin : g_node
        for (n = 0; n < N; n = n + 1) begin : nd
            wire vl = lv[k-1].v[2*n];
            assign v[n] = vl | lv[k-1].v[2*n+1];

            if (k == 1) begin : g_l1
                assign ix[n] = ~vl;
            end else begin : g_lk
                assign ix[n*k +: k] = vl ? { 1'b0, lv[k-1].ix[(2*n)  *(k-1) +: k-1] } :
                                           { 1'b1, lv[k-1].ix[(2*n+1)*(k-1) +: k-1] };
            end
        end
    end
end
endgenerate

wire [LOG_BITS-1:0] idx = lv[LOG_BITS].ix[LOG_BITS-1:0];

assign zero_o = ~lv[LOG_BITS].v[0];
// With no bit set idx is all ones == BITS-1 when BITS is a power of 2
assign num_o  = ~zero_o              ? idx :
                ZERO_IF_NONE         ? {LOG_BITS{1'b0}} :
                (BITS == F_BITS)     ? idx : BITS - 1;

endmodule

`default_nettype wire
