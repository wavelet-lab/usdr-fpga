"""Hardware description. Everything the scheduler and the backend know about the RTL build
comes from a Target instance; nothing else in the compiler carries a hardware constant."""
from dataclasses import dataclass


class FirError(Exception):
    """Base class of all compiler errors."""


class LayoutError(FirError):
    """The filter cannot be scheduled on the target at the requested rates."""


class AddressError(LayoutError):
    """A tap lies outside the delay lines in the layout that was tried."""


class EncodeError(FirError):
    """An instruction cannot be represented in the target instruction word."""


class DataError(FirError):
    """Bad filter data file or unknown filter / configuration name."""


@dataclass(frozen=True)
class Target:
    """One RTL build of the filter chain.

    stages         number of DSP tiles in the row (program columns)
    cmd_depth      instructions per tile (program rows), also the longest schedule period
    b_width        width of the signed multiplier coefficient B
    addr_ad_width  address width of the A and D delay lines (2^n samples deep)
    addr_c_width   address width of the C delay line
    ultrascale     the DSP can add P + PCIN + product in one cycle (OP_IPADpBxpp)
    rounding       RTL adds the rounding constant on OP_RADpBx (ROUNDING=1 build)
    """
    stages: int = 8
    cmd_depth: int = 32
    b_width: int = 18
    addr_ad_width: int = 5
    addr_c_width: int = 4
    ultrascale: bool = True
    rounding: bool = True

    # Fixed part of the instruction word: FIFO flag bits, output mux, DSP opcode, counter reset
    FIFO_W = 4
    OMUX_W = 1
    DSPC_W = 2
    RST_W = 1

    def __post_init__(self):
        if self.stages < 1:
            raise FirError("target: stages must be >= 1")
        if self.cmd_depth < 2:
            raise FirError("target: cmd_depth must be >= 2")
        if self.b_width < 3:
            raise FirError("target: b_width must be >= 3")
        if self.addr_ad_width < 1:
            raise FirError("target: addr_ad_width must be >= 1")
        if self.addr_c_width < 2:
            # ADDR_C doubles as the sub-opcode of the compressed DSPC=0 group (values 1 and 3)
            raise FirError("target: addr_c_width must be >= 2")

    # ---- instruction word layout (LSB first) ----
    @property
    def b_off(self):
        return 0

    @property
    def a_off(self):
        return self.b_off + self.b_width

    @property
    def d_off(self):
        return self.a_off + self.addr_ad_width

    @property
    def c_off(self):
        return self.d_off + self.addr_ad_width

    @property
    def fifo_off(self):
        return self.c_off + self.addr_c_width

    @property
    def omux_off(self):
        return self.fifo_off + self.FIFO_W

    @property
    def dspc_off(self):
        return self.omux_off + self.OMUX_W

    @property
    def rst_off(self):
        return self.dspc_off + self.DSPC_W

    @property
    def instr_width(self):
        """Instruction width in bits."""
        return self.rst_off + self.RST_W

    @property
    def instr_bytes(self):
        return (self.instr_width + 7) // 8

    # ---- numeric ranges ----
    @property
    def b_min(self):
        return -(1 << (self.b_width - 1))

    @property
    def b_max(self):
        return (1 << (self.b_width - 1)) - 1

    @property
    def unity(self):
        """B of a product with A = D that passes the sample unchanged: (x + x) * unity >> out_shift = x."""
        return 1 << (self.b_width - 2)

    @property
    def out_shift(self):
        """Right shift applied to P at the tile output."""
        return self.b_width - 1

    @property
    def ad_depth(self):
        return 1 << self.addr_ad_width

    @property
    def c_depth(self):
        return 1 << self.addr_c_width

    @property
    def family(self):
        return "UltraScale" if self.ultrascale else "7-series"

    def describe(self):
        return ("%d tiles x %d instructions, %d-bit word (B %d bits, A/D delay %d, C delay %d), %s, rounding %s" %
                (self.stages, self.cmd_depth, self.instr_width, self.b_width, self.ad_depth, self.c_depth,
                 self.family, "on" if self.rounding else "off"))
