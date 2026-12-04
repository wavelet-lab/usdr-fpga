"""Default filter data for firc.py: coefficient sets, filter stages and chain configurations.

Plain data, see fircomp/filters.py for the format. Coefficients are B values of the tile
multiplier: signed 18 bits (-131072 .. 131071); the tile output is P >> 17.
"""

# ---------------------------------------------------------------------------------------------
# Coefficient sets
# ---------------------------------------------------------------------------------------------

def _scale(coeffs, k):
    return [v * k for v in coeffs]

# Half-bands: first half of the impulse response up to and including the centre tap. The centre
# tap is listed for reference only, it fixes the scale (side taps sum to half of it); the
# compiler adds the centre sample through C (decimator) or copies it (interpolator).
fir2x_0  = [ 6, 0, -19, 0, 47, 0, -100, 0, 192, 0, -342, 0, 572, 0, -914, 0, 1409, 0, -2119, 0, 3152, 0, -4728, 0, 7420, 0, -13334, 0, 41527, 65536 ]
fir2x_0c = [ -7, 0, 26, 0, -66, 0, 142, 0, -274, 0, 487, 0, -813, 0, 1297, 0, -2003, 0, 3039, 0, -4628, 0, 7341, 0, -13283, 0, 41510, 65536 ]  # 55-tap minimax HB (pass 0.2, stop 0.3 fs; 89 dB), side sum 32768 -> DC = 1
fir2x_1  = _scale([ -12, 0, 84, 0, -336, 0, 1006, 0, -2691, 0, 10141, 16384 ], 4)
fir2x_2a = [ -327, 0, 2231, 0, -8881, 0, 39742, 65536 ]
fir2x_2b = [ 109, 0, -837, 0, 4824, 8192 ]                     # not used by any filter
fir2x_2  = _scale([ 29, 0, -214, 0, 1209, 2048 ], 32)
fir2x_3  = _scale([ -65, 0, 577, 1024 ], 64)
fir2x_4  = _scale([ 1, 2 ], 32768)

# Even-length symmetric decimators: first half of the impulse response.
fir5x_0 = [ -6, -22, -51, -89, -117, -106, -18, 171, 449, 745, 930, 841, 338, -618, -1892, -3147, -3872, -3500, -1564, 2121, 7336, 13430, 19426, 24231, 26904 ]
fir3x_0 = [ -14, -61, -125, -95, 181, 681, 972, 347, -1475, -3519, -3528, 707, 9337, 19445, 26299 ]
fir3x_1 = [ 25, 88, 22, -576, -1764, -2263, 491, 8139, 18625, 26365 ]
fir3x_i = [ 73, 369, 955, 1494, 1152, -837, -4025, -6037, -3470, 5594, 19222, 31720, 36796 ]   # not used by any filter

# Pre-filters for decimation by 512 and above (Q1.17, exact DC gain 1, sum|h| = 1).
# The half-band chain ends at /256 in 8 tiles, so the first half-bands are replaced by one
# short symmetric /4, /8 or /16 stage in a single tile. Such a stage only has to reject
# +-0.4 of the final output rate around multiples of its own output rate, where a
# boxcar-type response has its nulls (worst alias after the whole chain stays 90.7 dB,
# set by fir2x_0). 32 taps (fir16x_p) is the delay-line limit.
fir4x_p  = [ i * 4096 for i in ( 1, 3, 5, 7 ) ]                # 8 taps:  box4^2  * [1, 1]
fir8x_p  = [ i * 1024 for i in range(1, 16, 2) ]               # 16 taps: box8^2  * [1, 1]
fir16x_p = [ i * 256  for i in range(1, 32, 2) ]               # 32 taps: box16^2 * [1, 1]
fir4x_p3 = [ i * 2048 for i in ( 1, 3, 6, 10, 12 ) ]           # 10 taps: box4^3, second stage of /4096

# x3 interpolators: third-band (Nyquist) prototypes, full impulse response, gain 3.
# Units: B value of a single-tap product (A = D), i.e. Q16; the centre tap 65536 is the
# input sample itself and each of the three phases sums to 65536 (exact DC, no images of DC).
# Minimax stopband from 0.6 to 1.5 of the input rate (signal within +-40 %), integer-optimised.
# Image rejection: fir3x_i81 87.8 dB, fir3x_i65 75.6 dB, fir3x_i59 70.0 dB, fir3x_i47 58.3 dB
fir3x_i81 = [ -4, 0, 13, 19, 0, -39, -53, 0, 92, 118, 0, -191, -236, 0, 353, 426, 0, -610, -722, 0, 997, 1163, 0, -1568, -1812, 0, 2409, 2774, 0, -3687, -4269, 0, 5819, 6893, 0, -10218, -13047, 0, 26845, 54071, 65536, 54071, 26845, 0, -13047, -10218, 0, 6893, 5819, 0, -4269, -3687, 0, 2774, 2409, 0, -1812, -1568, 0, 1163, 997, 0, -722, -610, 0, 426, 353, 0, -236, -191, 0, 118, 92, 0, -53, -39, 0, 19, 13, 0, -4 ]
fir3x_i65 = [ 41, 52, 0, -101, -135, 0, 226, 286, 0, -450, -550, 0, 806, 963, 0, -1361, -1602, 0, 2195, 2565, 0, -3492, -4084, 0, 5656, 6747, 0, -10110, -12959, 0, 26798, 54045, 65536, 54045, 26798, 0, -12959, -10110, 0, 6747, 5656, 0, -4084, -3492, 0, 2565, 2195, 0, -1602, -1361, 0, 963, 806, 0, -550, -450, 0, 286, 226, 0, -135, -101, 0, 52, 41 ]
fir3x_i59 = [ -78, -92, 0, 175, 229, 0, -369, -464, 0, 715, 868, 0, -1250, -1489, 0, 2089, 2459, 0, -3384, -3981, 0, 5575, 6673, 0, -10046, -12908, 0, 26777, 54037, 65536, 54037, 26777, 0, -12908, -10046, 0, 6673, 5575, 0, -3981, -3384, 0, 2459, 2089, 0, -1489, -1250, 0, 868, 715, 0, -464, -369, 0, 229, 175, 0, -92, -78 ]
fir3x_i47 = [ -275, -286, 0, 519, 652, 0, -983, -1217, 0, 1831, 2198, 0, -3113, -3721, 0, 5367, 6483, 0, -9885, -12774, 0, 26724, 54016, 65536, 54016, 26724, 0, -12774, -9885, 0, 6483, 5367, 0, -3721, -3113, 0, 2198, 1831, 0, -1217, -983, 0, 652, 519, 0, -286, -275 ]

# Linear interpolators xL: h[n] = (L - |n|) / L, two taps per output phase, same units as the
# x3 prototypes. Last stage of x512 and up, where the signal is already oversampled by 64:
# images of a +-40 % signal are below -87 dB, passband droop 0.001 dB.
fir_lin8  = [ (8 - abs(n)) * 8192 for n in range(-7, 8) ]
fir_lin16 = [ (16 - abs(n)) * 4096 for n in range(-15, 16) ]
fir_lin32 = [ (32 - abs(n)) * 2048 for n in range(-31, 32) ]

# ---------------------------------------------------------------------------------------------
# Filter stages
# ---------------------------------------------------------------------------------------------
# Interpolating half-bands use the decimator coefficients times 2 (gain 2 at x2).

FILTERS = {
    # /2 half-bands, widest passband first
    "dec2_0":   dict(kind="halfband", decim=2, coeffs=fir2x_0,  doc="59-tap half-band, last stage of a /2^n chain"),
    "dec2_0c":  dict(kind="halfband", decim=2, coeffs=fir2x_0c, doc="55-tap minimax half-band, 89 dB"),
    "dec2_1":   dict(kind="halfband", decim=2, coeffs=fir2x_1,  doc="23-tap half-band, signal oversampled by 2"),
    "dec2_2a":  dict(kind="halfband", decim=2, coeffs=fir2x_2a, doc="15-tap half-band"),
    "dec2_2":   dict(kind="halfband", decim=2, coeffs=fir2x_2,  doc="11-tap half-band, signal oversampled by 4 and more"),
    "dec2_3":   dict(kind="halfband", decim=2, coeffs=fir2x_3,  doc="7-tap half-band, first stage of /256"),

    # /3 and /5
    "dec3_0":   dict(kind="symmetric", decim=3, coeffs=fir3x_0, doc="30-tap /3"),
    "dec3_1":   dict(kind="symmetric", decim=3, coeffs=fir3x_1, doc="20-tap /3, oversampled signal"),
    "dec5_0":   dict(kind="symmetric", decim=5, coeffs=fir5x_0, doc="50-tap /5; needs delay lines deeper than 32 (addr_ad_width >= 6)"),

    # boxcar-type pre-filters, one tile each
    "dec4_p":   dict(kind="symmetric", decim=4,  coeffs=fir4x_p,  doc="8-tap /4 pre-filter"),
    "dec8_p":   dict(kind="symmetric", decim=8,  coeffs=fir8x_p,  doc="16-tap /8 pre-filter"),
    "dec16_p":  dict(kind="symmetric", decim=16, coeffs=fir16x_p, doc="32-tap /16 pre-filter"),
    "dec4_p3":  dict(kind="symmetric", decim=4,  coeffs=fir4x_p3, doc="10-tap /4 pre-filter, second stage of /4096"),

    # x2 half-bands
    "int2_0":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_0, 2),  doc="59-tap half-band, first stage of a x2^n chain"),
    "int2_0c":  dict(kind="halfband", interp=2, coeffs=_scale(fir2x_0c, 2), doc="55-tap minimax half-band"),
    "int2_1":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_1, 2),  doc="23-tap half-band, second stage"),
    "int2_2":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_2, 2),  doc="11-tap half-band, third stage and on"),
    "int2_3":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_3, 2),  doc="7-tap half-band"),
    "int2_4":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_4, 2),  doc="3-tap half-band (linear), last stage of x256"),

    # x3 third-band
    "int3_81":  dict(kind="nyquist", interp=3, coeffs=fir3x_i81, doc="81-tap x3, 87.8 dB"),
    "int3_65":  dict(kind="nyquist", interp=3, coeffs=fir3x_i65, doc="65-tap x3, 75.6 dB"),
    "int3_59":  dict(kind="nyquist", interp=3, coeffs=fir3x_i59, doc="59-tap x3, 70.0 dB"),
    "int3_47":  dict(kind="nyquist", interp=3, coeffs=fir3x_i47, doc="47-tap x3, 58.3 dB"),

    # linear
    "int8_lin":  dict(kind="nyquist", interp=8,  coeffs=fir_lin8,  doc="linear x8"),
    "int16_lin": dict(kind="nyquist", interp=16, coeffs=fir_lin16, doc="linear x16"),
    "int32_lin": dict(kind="nyquist", interp=32, coeffs=fir_lin32, doc="linear x32"),
}

# ---------------------------------------------------------------------------------------------
# Configurations: chain of stages, first stage first; ratio = default fdsp / fin
# ---------------------------------------------------------------------------------------------

_d64  = [ "dec2_2" ] * 4 + [ "dec2_1", "dec2_0" ]
_d128 = [ "dec2_2" ] * 5 + [ "dec2_1", "dec2_0" ]
_i64  = [ "int2_0", "int2_1" ] + [ "int2_2" ] * 4

def _dec(chain, doc=""):
    return dict(chain=chain, ratio=1, doc=doc)

def _int(chain, ratio, doc=""):
    return dict(chain=chain, ratio=ratio, doc=doc)

CONFIGS = {
    "bp":     _dec([], "bypass"),

    # ---- decimators (fin up to fdsp) ----
    "2x":     _dec([ "dec2_0" ]),
    "3x":     _dec([ "dec3_0" ]),
    "5x":     _dec([ "dec5_0" ], "needs addr_ad_width >= 6"),
    "4x":     _dec([ "dec2_1", "dec2_0" ]),
    "4xS":    _dec([ "dec2_2a", "dec2_0" ]),
    "4xSS":   _dec([ "dec2_1", "dec2_0c" ]),
    "d2x":    _dec([ "dec2_0", "dec2_0" ]),
    "8x":     _dec([ "dec2_2", "dec2_1", "dec2_0" ]),
    "16x":    _dec([ "dec2_2" ] * 2 + [ "dec2_1", "dec2_0" ]),
    "32x":    _dec([ "dec2_2" ] * 3 + [ "dec2_1", "dec2_0" ]),
    "64x":    _dec(_d64),
    "128x":   _dec(_d128),
    "256x":   _dec([ "dec2_3" ] + _d128),
    # pre-filter (one tile each) -> half-band chain
    "512x":   _dec([ "dec4_p" ] + _d128,             "/4 -> /128"),
    "1024x":  _dec([ "dec8_p" ] + _d128,             "/8 -> /128"),
    "2048x":  _dec([ "dec16_p" ] + _d128,            "/16 -> /128"),
    "4096x":  _dec([ "dec16_p", "dec4_p3" ] + _d64,  "/16 -> /4 -> /64"),

    "6x":     _dec([ "dec3_0", "dec2_0" ]),
    "6xS":    _dec([ "dec3_1", "dec2_0" ]),
    "12x":    _dec([ "dec3_1", "dec2_1", "dec2_0" ]),
    "18x":    _dec([ "dec3_1", "dec2_1", "dec2_0" ],                       "historical name: this chain is /12"),
    "24x":    _dec([ "dec3_1", "dec2_2", "dec2_1", "dec2_0" ],             "not optimal"),
    "48x":    _dec([ "dec3_1", "dec2_2", "dec2_1", "dec2_0" ],             "historical name: this chain is /24"),
    "96x":    _dec([ "dec3_1", "dec2_2", "dec2_2", "dec2_1", "dec2_0" ],   "historical name: this chain is /48"),
    "36x":    _dec([ "dec3_1", "dec3_0", "dec2_1", "dec2_0" ]),
    "72x":    _dec([ "dec3_1", "dec3_1", "dec2_2", "dec2_1", "dec2_0" ]),
    "54x":    _dec([ "dec3_1", "dec3_1", "dec3_0", "dec2_0" ],             "not optimal"),

    # ---- interpolators (fin = fdsp / N) ----
    "i2x":    _int([ "int2_0" ], 2),
    "i2xS":   _int([ "int2_0c" ], 2),
    "i2x7":   _int([ "int2_1" ], 2),
    "i2x8":   _int([ "int2_2" ], 2),
    "i4x":    _int([ "int2_0", "int2_1" ], 4),
    "i4xS":   _int([ "int2_0", "int2_2" ], 4),
    "i4xSS":  _int([ "int2_0c", "int2_1" ], 4),
    "i8x":    _int([ "int2_0", "int2_1", "int2_2" ], 8),
    "i8xS":   _int([ "int2_0c", "int2_1", "int2_2" ], 8),
    "i16x":   _int([ "int2_0", "int2_1" ] + [ "int2_2" ] * 2, 16),
    "i32x":   _int([ "int2_0", "int2_1" ] + [ "int2_2" ] * 3, 32),
    "i64x":   _int(_i64, 64),
    "i128x":  _int([ "int2_0", "int2_1" ] + [ "int2_2" ] * 5, 128),
    "i256x":  _int([ "int2_0", "int2_1" ] + [ "int2_2" ] * 5 + [ "int2_4" ], 256),

    # x3 polyphase stage first, then half-bands
    "i3x":    _int([ "int3_65" ], 6,                                "needs fin <= fdsp / 6"),
    "i12x":   _int([ "int3_59", "int2_1", "int2_2" ], 12,           "8 tiles"),
    "i12xS":  _int([ "int3_47", "int2_1", "int2_2" ], 12,           "7 tiles"),
    "i24x":   _int([ "int3_81", "int2_1" ] + [ "int2_2" ] * 2, 24,  "7 tiles"),
    "i48x":   _int([ "int3_81", "int2_1" ] + [ "int2_2" ] * 3, 48,  "8 tiles"),
    "i96x":   _int([ "int3_59", "int2_1" ] + [ "int2_2" ] * 4, 96,  "8 tiles"),

    # x64 half-band chain followed by a linear x8 / x16 / x32 stage, 8 tiles each.
    # One instruction per output sample in the last stage, so x32 (x2048 in total) is the limit.
    "i512x":  _int(_i64 + [ "int8_lin" ], 512),
    "i1024x": _int(_i64 + [ "int16_lin" ], 1024),
    "i2048x": _int(_i64 + [ "int32_lin" ], 2048),
}
