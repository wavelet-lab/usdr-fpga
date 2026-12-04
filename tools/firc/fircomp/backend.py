"""Backend: turns a compiled Program into bits.

    encode()          one instruction -> instruction word
    image()           microcode image, row-major (the format of prog.bin)
    load_stream()     bit-serial configuration stream, the order the tiles shift it in
    rle_encode()      compression of the configuration stream
    emit_*()          C and Verilog text

All sizes come from the Target of the program.
"""
from .ir import Op, MNEMONIC, LOAD_A, LOAD_D, LOAD_C
from .target import EncodeError

# FIFO flag bits inside the FIFO field
FIFO_FL_PADL = 0    # load the A and D delay lines
FIFO_FL_PCL = 1     # load the C delay line
FIFO_FL_PPL = 2     # produce: push the result
FIFO_FL_PIR = 3     # consume: pop the input

# Compressed opcode group: DSPC = 0 and ADDR_C selects the operation (C is not used by them)
SUBOP_RND = 1       # OP_RADpBx
SUBOP_PIP = 3       # OP_PIp, and OP_IPADpBxpp on UltraScale (same DSP mode, B = 0 gives OP_PIp)

RLE_REP_MAX = 128
RLE_CPY_MAX = 127


def rle_encode(data):
    """Minimal-size RLE of a byte sequence.

        0x80 | n, b0 .. b(n-1)   copy n literal bytes,    n = 1..127
        n, b                     repeat byte b n+1 times, n = 0..127 (1..128 copies)

    Dynamic programming over the suffix: best[i] = size of the shortest encoding of data[i:],
    choice[i] = (is_repeat, length) of its first block.
    """
    total = len(data)
    best = [0] * (total + 1)
    choice = [None] * total
    for i in range(total - 1, -1, -1):
        c = None
        for l in range(1, min(RLE_CPY_MAX, total - i) + 1):
            s = 1 + l + best[i + l]
            if c is None or s < c[0]:
                c = (s, False, l)
        l = 1
        while l < RLE_REP_MAX and i + l < total and data[i + l] == data[i]:
            l += 1
        for k in range(1, l + 1):
            s = 2 + best[i + k]
            if s < c[0]:
                c = (s, True, k)
        best[i] = c[0]
        choice[i] = c[1:]

    out = []
    i = 0
    while i < total:
        rep, l = choice[i]
        if rep:
            out += [l - 1, data[i]]
        else:
            out += [0x80 | l] + list(data[i:i + l])
        i += l
    return out


def rle_decode(enc):
    out = []
    i = 0
    while i < len(enc):
        cmd = enc[i]
        ln = cmd & 0x7f
        if cmd >> 7:
            out += list(enc[i + 1:i + 1 + ln])
            i += ln + 1
        else:
            out += [enc[i + 1]] * (ln + 1)
            i += 2
    return out


class Backend:
    def __init__(self, target):
        self.t = target

    # ------------------------------------------------------------------ instruction word
    def encode(self, ins):
        t = self.t
        ad_max = t.ad_depth - 1
        c_max = t.c_depth - 1
        name = MNEMONIC[ins.op]
        if not (0 <= ins.a <= ad_max and 0 <= ins.d <= ad_max and 0 <= ins.c <= c_max):
            raise EncodeError("delay-line address out of range in %s: a=%d d=%d (max %d), c=%d (max %d)" %
                              (name, ins.a, ins.d, ad_max, ins.c, c_max))
        if not (t.b_min <= ins.b <= t.b_max):
            raise EncodeError("coefficient %d out of range in %s" % (ins.b, name))

        if ins.op in (Op.ADpBx, Op.CADpBxp, Op.PADpBxp, Op.IADpBxp):
            if ins.op == Op.ADpBx and ins.c != 0:
                raise EncodeError("OP_ADpBx with ADDR_C=%d would decode as another operation" % ins.c)
            dspc = int(ins.op)
            c_field = ins.c
        else:
            if ins.op == Op.IPADpBxpp and not t.ultrascale:
                raise EncodeError("OP_IPADpBxpp needs an UltraScale target")
            if ins.c != 0:
                raise EncodeError("%s cannot use the C delay line (ADDR_C=%d)" % (name, ins.c))
            dspc = 0
            c_field = SUBOP_RND if ins.op == Op.RADpBx else SUBOP_PIP

        w = (ins.b & ((1 << t.b_width) - 1)) << t.b_off
        w |= ins.a << t.a_off
        w |= ins.d << t.d_off
        w |= c_field << t.c_off
        w |= dspc << t.dspc_off
        if (ins.load & (LOAD_A | LOAD_D)) == (LOAD_A | LOAD_D):
            w |= 1 << (t.fifo_off + FIFO_FL_PADL)
        if ins.load & LOAD_C:
            w |= 1 << (t.fifo_off + FIFO_FL_PCL)
        if ins.produce:
            w |= 1 << (t.fifo_off + FIFO_FL_PPL)
        if ins.consume:
            w |= 1 << (t.fifo_off + FIFO_FL_PIR)
        if ins.bypass:
            w |= 1 << t.omux_off
        if ins.rst:
            w |= 1 << t.rst_off
        return w

    def words(self, program):
        """words[tile][row]"""
        return [[self.encode(ins) for ins in tile.cells] for tile in program.tiles]

    # ------------------------------------------------------------------ binary streams
    def image(self, program):
        """Microcode image: for every row, the instruction of every tile (tile 0 first),
        each word big-endian in instr_bytes bytes."""
        t = self.t
        w = self.words(program)
        out = bytearray()
        for r in range(t.cmd_depth):
            for tile in w:
                out += tile[r].to_bytes(t.instr_bytes, "big")
        return bytes(out)

    def load_words(self, program):
        """Configuration stream as the tiles shift it in: instruction bit planes from the MSB
        down, inside a plane rows from the last down to 0; one word per (bit, row) with bit s
        belonging to tile s."""
        t = self.t
        w = self.words(program)
        out = []
        for b in range(t.instr_width - 1, -1, -1):
            for r in range(t.cmd_depth - 1, -1, -1):
                v = 0
                for s, tile in enumerate(w):
                    v |= ((tile[r] >> b) & 1) << s
                out.append(v)
        return out

    @property
    def load_word_bytes(self):
        return (self.t.stages + 7) // 8

    def load_stream(self, program):
        """load_words() as bytes; with more than 8 tiles a word takes several bytes, LSB first."""
        n = self.load_word_bytes
        out = []
        for v in self.load_words(program):
            out += list(v.to_bytes(n, "little"))
        return out

    def config_stream(self, program, encode=True):
        """The stream to ship: RLE-compressed (verified by decoding) or raw."""
        raw = self.load_stream(program)
        if not encode:
            return raw
        enc = rle_encode(raw)
        if rle_decode(enc) != raw:
            raise EncodeError("internal error: RLE round trip failed")
        return enc

    # ------------------------------------------------------------------ text emitters
    def emit_c(self, data, name):
        """C array, cmd_depth bytes per line."""
        per = self.t.cmd_depth
        s = "static const uint8_t %s[%d] = {" % (name, len(data))
        for i in range(0, len(data), per):
            s += "\n    " + "".join("0x%02x, " % v for v in data[i:i + per])
        return s + "\n};"

    def emit_verilog(self, data, name):
        """Verilog vector, byte 0 in the least significant bits, '_' every cmd_depth bytes."""
        per = self.t.cmd_depth
        hx = ";"
        for i, v in enumerate(data):
            hx = ("%02x" % v) + hx
            if i % per == per - 1:
                hx = "_" + hx
        bits = len(data) * 8
        return "wire [%d-1:0] %s = %d'h0%s" % (bits, name, bits, hx)

    def emit_verilog_ucode(self, program, name="ucode_dat"):
        """Microcode image as a Verilog concatenation, row 0 first (most significant); inside a
        row the last tile is the most significant word."""
        t = self.t
        w = self.words(program)
        row_bits = 8 * t.instr_bytes * len(w)
        fmt = "%%0%dx" % (2 * t.instr_bytes)
        lines = []
        for r in range(t.cmd_depth):
            lines.append("%d'h" % row_bits + "_".join(fmt % tile[r] for tile in reversed(w)))
        return "wire [%d:0] %s = {\n%s\n};" % (row_bits * t.cmd_depth - 1, name, ",\n".join(lines))

    def listing(self, program):
        """Human readable program, one block per stage and tile."""
        t = self.t
        fmt = "%%0%dx" % ((t.instr_width + 3) // 4)
        s = ""
        for g, lay in enumerate(program.layouts):
            s += "GROUP%d: " % g
            for c, column in enumerate(lay.columns):
                s += "DSP%d: \n" % c
                for r, ins in enumerate(column.cells):
                    if not ins.valid:
                        break
                    s += "%02d: %-12s [%2d], [%2d], [%2d], %6d, (%5s %5s)0x%x, %d:%d, %d ;; %s\n" % (
                        r, MNEMONIC[ins.op], ins.a, ins.d, ins.c, ins.b,
                        "LD_AB" if ins.load & (LOAD_A | LOAD_D) else "", "LD_C" if ins.load & LOAD_C else "",
                        ins.load, ins.consume, ins.produce, ins.bypass, fmt % self.encode(ins))
            s += "\n"
        return s
