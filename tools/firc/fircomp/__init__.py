"""fircomp - microcode compiler for the reconfigurable DSP-tile FIR chain.

Modules
    target    hardware description (number of tiles, program depth, field widths, family)
    ir        instruction / opcode model shared by the scheduler and the backend
    filters   filter stage model and the filter data file loader
    layout    universal Layout class and the scheduling strategies
    compiler  chains several stages into one program for the tile row
    backend   binary encoders (microcode image, bit-serial load stream, RLE) and C / Verilog emitters

See doc/firc.md for the description of every layout strategy.
"""
from .target import Target, FirError, LayoutError, EncodeError, DataError
from .ir import Op, Instr
from .filters import Stage, Config, FilterLibrary, load_library, HALFBAND, SYMMETRIC, NYQUIST, POLYPHASE
from .layout import Layout
from .compiler import Program, compile_chain
from .backend import Backend, rle_encode, rle_decode

__all__ = [
    "Target", "FirError", "LayoutError", "EncodeError", "DataError",
    "Op", "Instr",
    "Stage", "Config", "FilterLibrary", "load_library", "HALFBAND", "SYMMETRIC", "NYQUIST", "POLYPHASE",
    "Layout", "Program", "compile_chain",
    "Backend", "rle_encode", "rle_decode",
]
