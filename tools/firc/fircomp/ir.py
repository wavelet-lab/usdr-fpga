"""Instruction model: what one DSP tile does in one clock cycle. Pure data, no bit encoding
(see backend.py) and no scheduling (see layout.py)."""
import enum


class Op(enum.IntEnum):
    """DSP operation. P is the tile accumulator, PCIN the P of the tile to the left,
    A and D taps of the two sample delay lines (pre-adder), C a tap of the third delay line."""
    ADpBx = 0      # P = (A + D) * B
    CADpBxp = 1    # P = C + (A + D) * B
    PADpBxp = 2    # P = P + (A + D) * B
    IADpBxp = 3    # P = PCIN + (A + D) * B
    PIp = 4        # P = P + PCIN
    IPADpBxpp = 8  # P = P + PCIN + (A + D) * B          (UltraScale only)
    RADpBx = 9     # P = (A + D) * B + rounding constant


MNEMONIC = {
    Op.ADpBx: "OP_ADpBx",
    Op.CADpBxp: "OP_CADpBxp",
    Op.PADpBxp: "OP_PADpBxp",
    Op.IADpBxp: "OP_IADpBxp",
    Op.PIp: "OP_PIp",
    Op.IPADpBxpp: "OP_IPADpBxpp",
    Op.RADpBx: "OP_RADpBx",
}

# Short names for the schedule grid print-out
SHORT = {
    Op.ADpBx: "AD*B",
    Op.CADpBxp: "C+AD*B",
    Op.PADpBxp: "P+AD*B",
    Op.IADpBxp: "I+AD*B",
    Op.PIp: "P+I",
    Op.IPADpBxpp: "P+I+AD*B",
    Op.RADpBx: "R+AD*B",
}

LOAD_A = 1
LOAD_D = 2
LOAD_C = 4


class Instr:
    """One program cell (one tile, one row)."""
    __slots__ = ("op", "b", "a", "d", "c", "load", "consume", "produce", "bypass", "rst", "valid")

    def __init__(self):
        self.op = Op.ADpBx
        self.b = 0          # coefficient
        self.a = 0          # A delay line address
        self.d = 0          # D delay line address
        self.c = 0          # C delay line address
        self.load = 0       # LOAD_* mask: delay lines shifting in the consumed sample
        self.consume = 0    # take one sample from the input FIFO
        self.produce = 0    # push the result to the output FIFO
        self.bypass = 0     # forward the input stream to the next tile instead of the result
        self.rst = 0        # last instruction, wrap the program counter
        self.valid = 0      # the cell is part of the program

    def short(self):
        """Compact cell text for the schedule grid."""
        if not self.valid:
            return "."
        s = SHORT[self.op]
        if self.b == 0 and self.op in (Op.ADpBx, Op.PADpBxp, Op.IADpBxp, Op.IPADpBxpp, Op.RADpBx):
            s = {Op.ADpBx: "0", Op.PADpBxp: "P", Op.IADpBxp: "I", Op.IPADpBxpp: "P+I", Op.RADpBx: "R"}[self.op]
        fl = ""
        if self.consume:
            fl += "<"
        if self.load & (LOAD_A | LOAD_D):
            fl += "L"
        if self.load & LOAD_C:
            fl += "c"
        if self.bypass:
            fl += ">"
        if self.produce:
            fl += "!"
        return s + (" " + fl if fl else "")
