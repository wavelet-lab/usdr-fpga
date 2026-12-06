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
# 59-tap half-band, last stage of every decimator chain: side taps sum to exactly half of the
# centre tap (DC gain 1, where fir2x_0 has 1.000015), 92.2 dB anywhere above 0.6 of the output rate.
fir2x_d59 = [ 4, 0, -15, 0, 41, 0, -91, 0, 180, 0, -326, 0, 553, 0, -893, 0, 1387, 0, -2097, 0, 3131, 0, -4711, 0, 7406, 0, -13325, 0, 41524, 65536 ]
fir2x_0c = [ -7, 0, 26, 0, -66, 0, 142, 0, -274, 0, 487, 0, -813, 0, 1297, 0, -2003, 0, 3039, 0, -4628, 0, 7341, 0, -13283, 0, 41510, 65536 ]  # 55-tap minimax HB (pass 0.2, stop 0.3 fs; 89 dB), side sum 32768 -> DC = 1
fir2x_1  = _scale([ -12, 0, 84, 0, -336, 0, 1006, 0, -2691, 0, 10141, 16384 ], 4)
fir2x_2a = [ -327, 0, 2231, 0, -8881, 0, 39742, 65536 ]
fir2x_2b = [ 109, 0, -837, 0, 4824, 8192 ]                     # not used by any filter
fir2x_2  = _scale([ 29, 0, -214, 0, 1209, 2048 ], 32)
fir2x_3  = _scale([ -65, 0, 577, 1024 ], 64)
fir2x_4  = _scale([ 1, 2 ], 32768)

# Even-length symmetric decimators: first half of the impulse response.
# /5, designed like the /3 filters below: exact DC gain 1, everything above 0.6 of the final
# output rate rejected.
#   fir5x_80  80 taps, alone: passband +-0.4 of the output rate within +0.40 / -0.42 dB,
#             88.5 dB. 80 taps is the most a /5 can have (8 tiles x 5 clocks at fin = fdsp,
#             and the 32-sample delay lines with the STEP layout)
#   fir5x_80f the same with a flat passband: +-0.10 dB, 78.3 dB
#   fir5x_0   50 taps, followed by dec2_59 (/10)
#   fir5x_1   30 taps, followed by /4 or more (/20)
#   fir5x_2   20 taps, followed by /10 or more: two tiles at fin = fdsp where fir5x_1 takes three
fir5x_80 = [ -2, -12, -40, -95, -185, -309, -453, -587, -668, -651, -501, -215, 170, 573, 884, 993, 828, 389, -232, -862, -1288, -1318, -860, 33, 1138, 2113, 2583, 2260, 1068, -789, -2828, -4375, -4729, -3361, -86, 4833, 10698, 16504, 21162, 23753 ]
fir5x_80f = [ 26, 65, 124, 191, 245, 255, 199, 67, -121, -317, -454, -463, -308, -3, 373, 693, 818, 652, 187, -468, -1103, -1468, -1356, -700, 374, 1548, 2391, 2496, 1637, -105, -2296, -4221, -5055, -4103, -1033, 3970, 10185, 16489, 21623, 24502 ]
fir5x_0  = [ -11, -26, -52, -85, -116, -104, -42, 102, 325, 583, 760, 750, 413, -309, -1336, -2408, -3133, -3007, -1601, 1289, 5526, 10595, 15651, 19740, 22032 ]
fir5x_1  = [ 121, 238, 293, 229, -20, -912, -1916, -2530, -2262, -606, 3440, 9179, 15344, 20746, 24192 ]
fir5x_2  = [ -484, -1194, -1661, -1590, -681, 2904, 8664, 14768, 20334, 24476 ]
# /7 as the first stage of a chain, designed like the /3 and /5 ones (against the half-bands
# that follow, exact DC gain 1):
#   fir7x_0   62 taps, followed by dec2_59 (/14)
#   fir7x_1   40 taps, followed by /4 or more (/28)
#   fir7x_2   28 taps, followed by /8 or more (/56 and up), two tiles at fin = fdsp
fir7x_0  = [ -23, -37, -55, -74, -87, -90, -70, 46, 149, 286, 433, 557, 626, 569, 254, -126, -666, -1293, -1899, -2363, -2448, -1944, -988, 632, 2856, 5547, 8506, 11312, 13712, 15609, 16605 ]
fir7x_1  = [ 177, 227, 217, 166, 81, 25, -227, -1235, -1696, -1828, -1641, -1129, -501, 1337, 4989, 8092, 10973, 13577, 15842, 18090 ]
fir7x_2  = [ -223, -712, -948, -1190, -1238, -877, -387, 1396, 4553, 7349, 10552, 13561, 15761, 17939 ]
# 110-tap /7 for the full output band, like fir3x_48 and fir5x_80. 110 taps is the most a /7
# can have with the 32-sample delay lines.
#   fir7x_110   85.8 dB, passband +0.41 / -0.43 dB
#   fir7x_110f  75.8 dB, flat passband
fir7x_110  = [-5, -13, -30, -56, -94, -146, -209, -281, -354, -419, -463, -475, -444, -364, -233, -58, 146, 355, 541, 674, 727, 680, 528, 281, -32, -368, -673, -891, -970, -878, -605, -172, 367, 934, 1432, 1762, 1837, 1603, 1048, 216, -796, -1842, -2745, -3317, -3386, -2822, -1562, 377, 2893, 5801, 8854, 11771, 14268, 16091, 17053]
fir7x_110f = [21, 38, 63, 91, 119, 140, 145, 130, 89, 23, -66, -164, -257, -327, -356, -331, -244, -103, 79, 271, 440, 548, 564, 469, 263, -33, -374, -701, -947, -1050, -966, -680, -215, 368, 974, 1490, 1798, 1805, 1455, 752, -230, -1356, -2436, -3252, -3590, -3271, -2186, -319, 2242, 5307, 8603, 11805, 14578, 16619, 17701]
# /3 as the first stage(s) of a chain. The stages after it decimate by M more and reject
# everything from 0.6 of the final output rate up, except around the multiples of the output
# rate of the /3. So the /3 has to be flat over +-0.4 / M of its output rate and to reject
# +-0.6 / M around it (less where the half-bands already help: designed against their
# response). Minimax, integer-optimised, exact DC gain 1. With them a chain keeps the
# 90.7 dB of the half-bands everywhere above 0.6 of the output rate:
#   fir3x_0  28 taps, M >= 2 (followed by dec2_59)
#   fir3x_1  18 taps, M >= 4
#   fir3x_2  12 taps, M >= 8
fir3x_0 = [ -45, -120, -203, 14, 583, 1304, 986, -1057, -4283, -5337, -574, 11331, 26227, 36710 ]
fir3x_1 = [ 264, 468, 145, -2075, -4163, -2235, 8698, 25540, 38894 ]
fir3x_2 = [ -1215, -2762, -1815, 7895, 24607, 38826 ]
# 48-tap /3 for the full output band: passband +-0.4 of the output rate, everything above 0.6
# of the output rate rejected. Minimax, integer-optimised, exact DC gain 1
# (the half sums to 65536). 48 taps is the most a /3 can have: 24 products are 8 tiles x 3
# clocks at fin = fdsp, and the 32-sample delay lines end there too (STEP layout).
#   fir3x_48   90.3 dB, passband +0.40 / -0.42 dB
#   fir3x_48f  79.4 dB, passband +-0.10 dB
fir3x_48  = [ -7, -68, -251, -588, -969, -1108, -699, 274, 1314, 1606, 649, -1097, -2239, -1432, 1269, 3903, 3777, -182, -5710, -7886, -2325, 11193, 27501, 38611 ]
fir3x_48f = [ 60, 209, 385, 409, 112, -425, -791, -513, 411, 1270, 1084, -402, -2114, -2260, -24, 3147, 4159, 922, -5013, -8423, -3816, 9930, 27482, 39737 ]
# /3 -> /3 pair for the end of an odd chain (/27): the last stage does the 0.4 -> 0.6 cut-off
# with its passband left free, the stage before it equalises it. Together: passband +-0.06 dB
# and 91 dB, where dec3_48 alone has +0.40 / -0.42 dB. Only valid as a pair, in this order,
# as the last two stages. The last stage boosts at most 0.95 dB inside the passband.
fir3x_eqm = [ 244, 571, 1149, 1077, 934, 111, -75, -644, -877, -1628, -2098, -2339, -2361, -1892, -1287, 196, 1991, 4327, 6635, 8778, 10824, 12575, 14205, 15120 ]
fir3x_eql = [ -216, -73, 260, 627, 511, -79, -960, -1058, -154, 1507, 2038, 610, -2242, -3670, -1772, 2542, 5237, 3030, -3888, -9362, -6153, 8266, 28130, 42405 ]
# /3 -> /3 pairs for /9, designed together like the pair above. The first stage is 30 taps
# (the most that leaves room for a 48-tap last stage in 8 tiles at fin = fdsp), so it can
# equalise less than fir3x_eqm. Only valid as pairs. The first stage boosts at most 2 dB.
#   fir3x_9m  + fir3x_9l    91 dB, passband +-0.13 dB
#   fir3x_9fm + fir3x_9fl   80 dB, passband +-0.03 dB
fir3x_9m  = [ 119, -35, -608, -2423, -4290, -5770, -4694, -2251, 1529, 4415, 7460, 10797, 15757, 20961, 24569 ]
fir3x_9l  = [ 108, 282, 416, 408, 64, -477, -712, -379, 445, 1167, 870, -508, -1877, -1890, 60, 2745, 3583, 1092, -3280, -5420, -1067, 10466, 24776, 34664 ]
fir3x_9fm = [ -449, -1314, -2713, -3528, -3868, -3260, -2673, -1419, 454, 3994, 8629, 13737, 17644, 19815, 20487 ]
fir3x_9fl = [ -352, -52, 151, 29, 695, 29, -1009, -323, -201, 544, 2034, 282, -1862, -1739, -1246, 1770, 5016, 2427, -2419, -4830, -2776, 8727, 25340, 35301 ]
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
# x3 behind a x2: 33 taps for a signal already oversampled by 2 (after int2_0), flat over +-0.2
# of its input rate, images rejected from 0.7 up. Designed against the response of int2_0;
# the chain int2_0 -> int3_33 -> half-bands keeps 90.7 dB everywhere above 0.6 of the input rate.
fir3x_i33 = [ -63, 0, 97, 412, 0, -632, -1549, 0, 2375, 4419, 0, -7115, -11610, 0, 24925, 54277, 65536, 54277, 24925, 0, -11610, -7115, 0, 4419, 2375, 0, -1549, -632, 0, 412, 97, 0, -63 ]
# Shorter x3 for the same idea, each designed against the stages before it:
#   fir3x_i29   after int2_59 and before int2_2, fits one tile less than fir3x_i33: 89.9 dB chain
#               (x12). 90.4 dB is the most 29 taps give before rounding; a wider passband tolerance does not help
#   fir3x_i23   after int2_0 -> int2_1 (signal oversampled by 4): 90.7 dB chain, one tile (x192, x384)
fir3x_i29  = [ 145, 120, 0, -872, -794, 0, 3030, 3042, 0, -8371, -9696, 0, 26754, 52178, 65536, 52178, 26754, 0, -9696, -8371, 0, 3042, 3030, 0, -794, -872, 0, 120, 145 ]
fir3x_i23  = [ -167, -194, 0, 1466, 1665, 0, -6518, -7991, 0, 25911, 51364, 65536, 51364, 25911, 0, -7991, -6518, 0, 1665, 1466, 0, -194, -167 ]
# 59-tap half-band, first stage of every interpolator chain: DC gain exactly 1 (the filtered phase sums to 131072, as the
# centre tap), 95.2 dB anywhere above 0.6 of the input rate, passband flat within +-0.0002 dB.
# Uses the full 18-bit coefficient grid of the interpolator, where int2_0 is the /2 filter doubled.
fir2x_i59  = [ 8, 0, -30, 0, 80, 0, -179, 0, 354, 0, -644, 0, 1095, 0, -1772, 0, 2757, 0, -4176, 0, 6245, 0, -9405, 0, 14799, 0, -26641, 0, 83045, 131072 ]
# x6 at the tile clock (8 tiles x 6 clocks per input sample): a 39-tap half-band in two tiles and
# a 23-tap x3 in six, designed against each other. 70.0 dB anywhere above 0.6 of the input rate;
# the instruction budget, not the design, sets that limit.
fir2x_i39  = [ -180, 0, 437, 0, -942, 0, 1800, 0, -3129, 0, 5215, 0, -8455, 0, 14052, 0, -26146, 0, 82884, 131072 ]
fir3x_i23l = [ -486, -259, 0, 2520, 1927, 0, -8156, -8234, 0, 27270, 50954, 65536, 50954, 27270, 0, -8234, -8156, 0, 1927, 2520, 0, -259, -486 ]
# x6 with full rejection: the 59-tap half-band int2_59 in three tiles, then a general (not
# third-band) 18-tap x3 in five. Dropping the third-band property lets the x3 reach the
# rejection with 15 products at the cost of passband ripple: +0.18 / -0.19 dB, 91.0 dB anywhere
# above 0.6 of the input rate. Units 2^-17, every phase sums to 131072 (DC gain 1, no images of DC).
fir3x_i18r = [ -500, -2349, -6050, -9222, -6137, 9858, 39552, 74022, 97434, 97434, 74022, 39552, 9858, -6137, -9222, -6050, -2349, -500 ]
fir3x_i47 = [ -275, -286, 0, 519, 652, 0, -983, -1217, 0, 1831, 2198, 0, -3113, -3721, 0, 5367, 6483, 0, -9885, -12774, 0, 26724, 54016, 65536, 54016, 26724, 0, -12774, -9885, 0, 6483, 5367, 0, -3721, -3113, 0, 2198, 1831, 0, -1217, -983, 0, 652, 519, 0, -286, -275 ]

# x4 fourth-band (Nyquist) prototype for a signal oversampled by 4 (after int2_0 -> int2_1):
# 8 taps per phase, which is one tile, where two half-bands would take two. Same units as the
# x3 prototypes: centre 65536, every phase sums to 65536. The tile it saves lets the chains
# x512 and up reach x128 before their linear last stage.
fir4x_i31 = [ -164, -234, -167, 0, 1285, 1900, 1442, 0, -5295, -8397, -7050, 0, 19107, 39499, 56378, 65536, 56378, 39499, 19107, 0, -7050, -8397, -5295, 0, 1442, 1900, 1285, 0, -167, -234, -164 ]

# Linear interpolators xL: h[n] = (L - |n|) / L, two taps per output phase, same units as the
# x3 prototypes. Last stage of x512 and up, where the signal is already oversampled by 96 or
# 128: images of a +-40 % signal are then below the -90.7 dB of the half-bands.
fir_lin4  = [ (4 - abs(n)) * 16384 for n in range(-3, 4) ]
fir_lin8  = [ (8 - abs(n)) * 8192 for n in range(-7, 8) ]
fir_lin16 = [ (16 - abs(n)) * 4096 for n in range(-15, 16) ]
fir_lin32 = [ (32 - abs(n)) * 2048 for n in range(-31, 32) ]

# ---------------------------------------------------------------------------------------------
# Filter stages
# ---------------------------------------------------------------------------------------------
# Interpolating half-bands use the decimator coefficients times 2 (gain 2 at x2).

FILTERS = {
    # /2 half-bands, widest passband first
    "dec2_0":   dict(kind="halfband", decim=2, coeffs=fir2x_0,  doc="59-tap half-band (gain 1.000015); superseded by dec2_59"),
    "dec2_59":  dict(kind="halfband", decim=2, coeffs=fir2x_d59, doc="59-tap half-band, unity gain, 92 dB, last stage of every chain"),
    "dec2_0c":  dict(kind="halfband", decim=2, coeffs=fir2x_0c, doc="55-tap minimax half-band, 89 dB"),
    "dec2_1":   dict(kind="halfband", decim=2, coeffs=fir2x_1,  doc="23-tap half-band, signal oversampled by 2"),
    "dec2_2a":  dict(kind="halfband", decim=2, coeffs=fir2x_2a, doc="15-tap half-band"),
    "dec2_2":   dict(kind="halfband", decim=2, coeffs=fir2x_2,  doc="11-tap half-band, signal oversampled by 4 and more"),
    "dec2_3":   dict(kind="halfband", decim=2, coeffs=fir2x_3,  doc="7-tap half-band, first stage of /256"),

    # /3 and /5
    "dec3_48":  dict(kind="symmetric", decim=3, coeffs=fir3x_48,  doc="48-tap /3, +-40 % passband, 90 dB, DC gain 1"),
    "dec3_48f": dict(kind="symmetric", decim=3, coeffs=fir3x_48f, doc="48-tap /3, +-40 % passband, 79 dB, ripple +-0.1 dB, DC gain 1"),
    "dec3_eqm": dict(kind="symmetric", decim=3, coeffs=fir3x_eqm, doc="48-tap /3, equaliser, only before dec3_eql"),
    "dec3_eql": dict(kind="symmetric", decim=3, coeffs=fir3x_eql, doc="48-tap /3, last stage, only after dec3_eqm"),
    "dec3_9m":  dict(kind="symmetric", decim=3, coeffs=fir3x_9m,  doc="30-tap /3, equaliser, only before dec3_9l"),
    "dec3_9l":  dict(kind="symmetric", decim=3, coeffs=fir3x_9l,  doc="48-tap /3, last stage, only after dec3_9m"),
    "dec3_9fm": dict(kind="symmetric", decim=3, coeffs=fir3x_9fm, doc="30-tap /3, equaliser, only before dec3_9fl"),
    "dec3_9fl": dict(kind="symmetric", decim=3, coeffs=fir3x_9fl, doc="48-tap /3, last stage, only after dec3_9fm"),
    "dec3_0":   dict(kind="symmetric", decim=3, coeffs=fir3x_0, doc="28-tap /3, followed by /2 or more"),
    "dec3_1":   dict(kind="symmetric", decim=3, coeffs=fir3x_1, doc="18-tap /3, followed by /4 or more"),
    "dec3_2":   dict(kind="symmetric", decim=3, coeffs=fir3x_2, doc="12-tap /3, followed by /8 or more"),
    "dec5_80":  dict(kind="symmetric", decim=5, coeffs=fir5x_80, doc="80-tap /5, +-40 % passband, 88 dB, DC gain 1"),
    "dec5_80f": dict(kind="symmetric", decim=5, coeffs=fir5x_80f, doc="80-tap /5, +-40 % passband, 78 dB, ripple +-0.1 dB, DC gain 1"),
    "dec5_0":   dict(kind="symmetric", decim=5, coeffs=fir5x_0,  doc="50-tap /5, followed by dec2_59"),
    "dec5_1":   dict(kind="symmetric", decim=5, coeffs=fir5x_1,  doc="30-tap /5, followed by /4 or more"),
    "dec5_2":   dict(kind="symmetric", decim=5, coeffs=fir5x_2,  doc="20-tap /5, followed by /10 or more"),

    # /7
    "dec7_0":   dict(kind="symmetric", decim=7, coeffs=fir7x_0,  doc="62-tap /7, followed by dec2_59"),
    "dec7_1":   dict(kind="symmetric", decim=7, coeffs=fir7x_1,  doc="40-tap /7, followed by /4 or more"),
    "dec7_2":   dict(kind="symmetric", decim=7, coeffs=fir7x_2,  doc="28-tap /7, followed by /8 or more"),
    "dec7_110": dict(kind="symmetric", decim=7, coeffs=fir7x_110,  doc="110-tap /7, +-40 % passband, 86 dB, DC gain 1"),
    "dec7_110f": dict(kind="symmetric", decim=7, coeffs=fir7x_110f, doc="110-tap /7, +-40 % passband, 76 dB, flat, DC gain 1"),

    # boxcar-type pre-filters, one tile each
    "dec4_p":   dict(kind="symmetric", decim=4,  coeffs=fir4x_p,  doc="8-tap /4 pre-filter"),
    "dec8_p":   dict(kind="symmetric", decim=8,  coeffs=fir8x_p,  doc="16-tap /8 pre-filter"),
    "dec16_p":  dict(kind="symmetric", decim=16, coeffs=fir16x_p, doc="32-tap /16 pre-filter"),
    "dec4_p3":  dict(kind="symmetric", decim=4,  coeffs=fir4x_p3, doc="10-tap /4 pre-filter, second stage of /4096"),

    # x2 half-bands
    "int2_0":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_0, 2),  doc="59-tap half-band, the /2 filter doubled (gain 1.000015); superseded by int2_59"),
    "int2_0c":  dict(kind="halfband", interp=2, coeffs=_scale(fir2x_0c, 2), doc="55-tap minimax half-band"),
    "int2_59":  dict(kind="halfband", interp=2, coeffs=fir2x_i59,  doc="59-tap half-band, unity gain, 95 dB, first stage of every chain"),
    "int2_39":  dict(kind="halfband", interp=2, coeffs=fir2x_i39,  doc="39-tap half-band, first stage of x6, pairs with int3_23l"),
    "int2_1":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_1, 2),  doc="23-tap half-band, second stage"),
    "int2_2":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_2, 2),  doc="11-tap half-band, third stage and on"),
    "int2_3":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_3, 2),  doc="7-tap half-band"),
    "int2_4":   dict(kind="halfband", interp=2, coeffs=_scale(fir2x_4, 2),  doc="3-tap half-band (linear), last stage of x256"),

    # x3 third-band
    "int3_33":  dict(kind="nyquist", interp=3, coeffs=fir3x_i33, doc="33-tap x3, second stage after int2_0"),
    "int3_29":  dict(kind="nyquist", interp=3, coeffs=fir3x_i29,  doc="29-tap x3, second stage after int2_0"),
    "int3_23":  dict(kind="nyquist", interp=3, coeffs=fir3x_i23,  doc="23-tap x3, third stage after int2_0 -> int2_1"),
    "int3_23l": dict(kind="nyquist", interp=3, coeffs=fir3x_i23l, doc="23-tap x3, last stage of x6 after int2_39"),
    "int3_18r": dict(kind="polyphase", interp=3, coeffs=fir3x_i18r, doc="18-tap general x3, last stage of x6 after int2_59"),
    "int3_81":  dict(kind="nyquist", interp=3, coeffs=fir3x_i81, doc="81-tap x3, 87.8 dB"),

    # x4 fourth-band
    "int4_31":  dict(kind="nyquist", interp=4, coeffs=fir4x_i31, doc="31-tap x4, third stage after int2_0 -> int2_1, one tile"),
    "int3_65":  dict(kind="nyquist", interp=3, coeffs=fir3x_i65, doc="65-tap x3, 75.6 dB"),
    "int3_59":  dict(kind="nyquist", interp=3, coeffs=fir3x_i59, doc="59-tap x3, 70.0 dB"),
    "int3_47":  dict(kind="nyquist", interp=3, coeffs=fir3x_i47, doc="47-tap x3, 58.3 dB"),

    # linear
    "int4_lin":  dict(kind="nyquist", interp=4,  coeffs=fir_lin4,  doc="linear x4"),
    "int8_lin":  dict(kind="nyquist", interp=8,  coeffs=fir_lin8,  doc="linear x8"),
    "int16_lin": dict(kind="nyquist", interp=16, coeffs=fir_lin16, doc="linear x16"),
    "int32_lin": dict(kind="nyquist", interp=32, coeffs=fir_lin32, doc="linear x32"),
}

# ---------------------------------------------------------------------------------------------
# Configurations: chain of stages, first stage first; ratio = default fdsp / fin
# ---------------------------------------------------------------------------------------------

_d64  = [ "dec2_2" ] * 4 + [ "dec2_1", "dec2_59" ]
_d128 = [ "dec2_2" ] * 5 + [ "dec2_1", "dec2_59" ]
_i64  = [ "int2_59", "int2_1" ] + [ "int2_2" ] * 4
_i128q = [ "int2_59", "int2_1", "int4_31" ] + [ "int2_2" ] * 3

# Grade of a configuration against the default requirements: DC gain 1, passband flat over
# +-0.4 of the low sample rate (about +-0.003 dB), at least 90.7 dB everywhere from 0.6 of the
# low rate up, 8 tiles or fewer on both families at the default clock ratio.
#   STD   meets all of them (one exception: i12x, 89.9 dB)
#   REJ   cannot meet them; keeps the rejection as high as possible and gives up passband flatness
#   FLAT  cannot meet them; keeps the passband flat and gives up rejection
STD, REJ, FLAT = "std", "rej", "flat"

def _dec(chain, doc="", grade=STD):
    return dict(chain=chain, ratio=1, doc=doc, grade=grade)

def _int(chain, ratio, doc="", grade=STD):
    return dict(chain=chain, ratio=ratio, doc=doc, grade=grade)

CONFIGS = {
    "bp":     _dec([], "bypass"),

    # ---- decimators (fin up to fdsp) ----
    "2x":     _dec([ "dec2_59" ]),
    "3x":     _dec([ "dec3_48" ],  "8 tiles at fin = fdsp, 4 at fdsp / 2", grade=REJ),
    "3xF":    _dec([ "dec3_48f" ], "flat passband, 79 dB", grade=FLAT),
    "5x":     _dec([ "dec5_80" ],  "8 tiles at fin = fdsp, 5 at fdsp / 2", grade=REJ),
    "5xF":    _dec([ "dec5_80f" ], "flat passband, 78 dB", grade=FLAT),
    "7x":     _dec([ "dec7_110" ],  "passband +0.41 / -0.43 dB, 85.8 dB", grade=REJ),
    "7xF":    _dec([ "dec7_110f" ], "flat passband, 75.8 dB", grade=FLAT),
    "9x":     _dec([ "dec3_9m", "dec3_9l" ],   "equalised /3 -> /3, passband +-0.13 dB, 91 dB", grade=REJ),
    "9xF":    _dec([ "dec3_9fm", "dec3_9fl" ], "equalised /3 -> /3, passband +-0.03 dB, 80 dB", grade=FLAT),
    "10x":    _dec([ "dec5_0", "dec2_59" ]),
    "20x":    _dec([ "dec5_1", "dec2_1", "dec2_59" ]),
    "40x":    _dec([ "dec5_1", "dec2_2", "dec2_1", "dec2_59" ]),
    "80x":    _dec([ "dec5_1" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ]),
    "160x":   _dec([ "dec5_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ]),
    "320x":   _dec([ "dec4_p", "dec5_2" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ], "/4 -> /80"),
    "640x":   _dec([ "dec4_p", "dec5_1" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ], "/4 -> /160"),
    "1280x":  _dec([ "dec8_p", "dec5_1" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ], "/8 -> /160"),
    # /25 and /125 chains: the short /5 stages first
    "50x":    _dec([ "dec5_2", "dec5_0", "dec2_59" ]),
    "100x":   _dec([ "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "250x":   _dec([ "dec5_2", "dec5_2", "dec5_0", "dec2_59" ]),
    "500x":   _dec([ "dec5_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "1000x":  _dec([ "dec5_2", "dec5_2", "dec5_1", "dec2_2", "dec2_1", "dec2_59" ]),
    "2500x":  _dec([ "dec5_2", "dec5_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    # /15 chains: /5, /3, then half-bands
    "30x":    _dec([ "dec5_1", "dec3_0", "dec2_59" ]),
    "60x":    _dec([ "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "120x":   _dec([ "dec5_2", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "240x":   _dec([ "dec5_2", "dec3_2" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ]),
    "480x":   _dec([ "dec4_p", "dec5_1", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ], "/4 -> /120"),
    "960x":   _dec([ "dec8_p", "dec5_1", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ], "/8 -> /120"),
    # every other 2^a * 3^b * 5^c up to 4096 that keeps the default figures in 8 tiles: /5 stages
    # first (shortest first), then /3 stages, then half-bands; a one-tile pre-filter in front
    # where the chain would not fit
    "90x":    _dec([ "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "108x":   _dec([ "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "150x":   _dec([ "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "162x":   _dec([ "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "180x":   _dec([ "dec5_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "200x":   _dec([ "dec5_2", "dec5_1", "dec2_2", "dec2_1", "dec2_59" ]),
    "216x":   _dec([ "dec3_2", "dec3_2", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "270x":   _dec([ "dec5_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "300x":   _dec([ "dec5_2", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "324x":   _dec([ "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "360x":   _dec([ "dec4_p", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "400x":   _dec([ "dec4_p", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "432x":   _dec([ "dec4_p", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "450x":   _dec([ "dec5_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "486x":   _dec([ "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "540x":   _dec([ "dec5_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "600x":   _dec([ "dec4_p", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "648x":   _dec([ "dec4_p", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "720x":   _dec([ "dec8_p", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "750x":   _dec([ "dec5_2", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "800x":   _dec([ "dec8_p", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "810x":   _dec([ "dec5_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "864x":   _dec([ "dec8_p", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "900x":   _dec([ "dec5_2", "dec5_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "972x":   _dec([ "dec3_2", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1080x":  _dec([ "dec4_p", "dec5_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1200x":  _dec([ "dec8_p", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "1296x":  _dec([ "dec8_p", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1350x":  _dec([ "dec5_2", "dec5_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1440x":  _dec([ "dec16_p", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1458x":  _dec([ "dec3_2", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1500x":  _dec([ "dec5_2", "dec5_2", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1600x":  _dec([ "dec16_p", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "1620x":  _dec([ "dec5_2", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1728x":  _dec([ "dec16_p", "dec2_3", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1800x":  _dec([ "dec4_p", "dec5_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1920x":  _dec([ "dec16_p", "dec2_3", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1944x":  _dec([ "dec4_p", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2000x":  _dec([ "dec4_p", "dec5_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "2160x":  _dec([ "dec8_p", "dec5_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2250x":  _dec([ "dec5_2", "dec5_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2304x":  _dec([ "dec16_p", "dec2_3", "dec3_2", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "2400x":  _dec([ "dec16_p", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "2430x":  _dec([ "dec5_2", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2560x":  _dec([ "dec16_p", "dec4_p3", "dec5_1", "dec2_2", "dec2_1", "dec2_59" ]),
    "2592x":  _dec([ "dec16_p", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2700x":  _dec([ "dec5_2", "dec5_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "2880x":  _dec([ "dec16_p", "dec2_3", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3000x":  _dec([ "dec4_p", "dec5_2", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "3200x":  _dec([ "dec16_p", "dec5_2", "dec5_1", "dec2_2", "dec2_1", "dec2_59" ]),
    "3240x":  _dec([ "dec4_p", "dec5_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3456x":  _dec([ "dec16_p", "dec4_p3", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3600x":  _dec([ "dec8_p", "dec5_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3750x":  _dec([ "dec5_2", "dec5_2", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "3840x":  _dec([ "dec16_p", "dec4_p3", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "3888x":  _dec([ "dec8_p", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "4000x":  _dec([ "dec8_p", "dec5_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "4050x":  _dec([ "dec5_2", "dec5_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    # /7 first, then half-bands
    "14x":    _dec([ "dec7_0", "dec2_59" ]),
    "28x":    _dec([ "dec7_1", "dec2_1", "dec2_59" ]),
    "56x":    _dec([ "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    # every other ratio up to 4096 with a factor of 7 (and of 2) that keeps the default figures
    # in 8 tiles
    "42x":    _dec([ "dec7_1", "dec3_0", "dec2_59" ]),
    "70x":    _dec([ "dec7_2", "dec5_0", "dec2_59" ]),
    "84x":    _dec([ "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "98x":    _dec([ "dec7_2", "dec7_0", "dec2_59" ]),
    "112x":   _dec([ "dec7_2", "dec2_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "126x":   _dec([ "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "140x":   _dec([ "dec7_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "168x":   _dec([ "dec7_2", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "196x":   _dec([ "dec7_2", "dec7_1", "dec2_1", "dec2_59" ]),
    "210x":   _dec([ "dec7_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "224x":   _dec([ "dec7_2", "dec2_2", "dec2_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "252x":   _dec([ "dec7_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "280x":   _dec([ "dec5_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "294x":   _dec([ "dec7_2", "dec7_1", "dec3_0", "dec2_59" ]),
    "336x":   _dec([ "dec4_p", "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "350x":   _dec([ "dec7_2", "dec5_2", "dec5_0", "dec2_59" ]),
    "378x":   _dec([ "dec7_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "392x":   _dec([ "dec7_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "420x":   _dec([ "dec7_2", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "448x":   _dec([ "dec4_p", "dec7_2", "dec2_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "490x":   _dec([ "dec7_2", "dec7_2", "dec5_0", "dec2_59" ]),
    "504x":   _dec([ "dec4_p", "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "560x":   _dec([ "dec4_p", "dec7_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "588x":   _dec([ "dec7_2", "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "630x":   _dec([ "dec7_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "672x":   _dec([ "dec8_p", "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "700x":   _dec([ "dec7_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "756x":   _dec([ "dec7_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "784x":   _dec([ "dec7_2", "dec7_2", "dec2_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "840x":   _dec([ "dec4_p", "dec7_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "882x":   _dec([ "dec7_2", "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "896x":   _dec([ "dec8_p", "dec7_2", "dec2_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "980x":   _dec([ "dec7_2", "dec7_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "1008x":  _dec([ "dec8_p", "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1050x":  _dec([ "dec7_2", "dec5_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "1120x":  _dec([ "dec8_p", "dec7_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "1134x":  _dec([ "dec7_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1176x":  _dec([ "dec7_2", "dec7_2", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "1260x":  _dec([ "dec7_2", "dec5_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1344x":  _dec([ "dec16_p", "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1400x":  _dec([ "dec5_2", "dec5_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "1470x":  _dec([ "dec7_2", "dec7_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "1512x":  _dec([ "dec4_p", "dec7_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1568x":  _dec([ "dec4_p", "dec7_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "1680x":  _dec([ "dec8_p", "dec7_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "1764x":  _dec([ "dec7_2", "dec7_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "1792x":  _dec([ "dec16_p", "dec2_3", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "1890x":  _dec([ "dec7_2", "dec5_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "1960x":  _dec([ "dec7_2", "dec5_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "2016x":  _dec([ "dec16_p", "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2100x":  _dec([ "dec7_2", "dec5_2", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "2240x":  _dec([ "dec16_p", "dec7_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "2268x":  _dec([ "dec7_2", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "2352x":  _dec([ "dec4_p", "dec7_2", "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "2520x":  _dec([ "dec4_p", "dec7_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2646x":  _dec([ "dec7_2", "dec7_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "2688x":  _dec([ "dec16_p", "dec2_3", "dec7_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "2744x":  _dec([ "dec7_2", "dec7_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "2800x":  _dec([ "dec4_p", "dec7_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "2940x":  _dec([ "dec7_2", "dec7_2", "dec5_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "3024x":  _dec([ "dec8_p", "dec7_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3136x":  _dec([ "dec8_p", "dec7_2", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "3150x":  _dec([ "dec7_2", "dec5_2", "dec5_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3360x":  _dec([ "dec16_p", "dec7_2", "dec5_1", "dec3_0", "dec2_59" ]),
    "3402x":  _dec([ "dec7_2", "dec3_2", "dec3_2", "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3500x":  _dec([ "dec7_2", "dec5_2", "dec5_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "3528x":  _dec([ "dec4_p", "dec7_2", "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    "3584x":  _dec([ "dec16_p", "dec4_p3", "dec7_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "3780x":  _dec([ "dec7_2", "dec5_2", "dec3_2", "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "3920x":  _dec([ "dec4_p", "dec7_2", "dec7_2", "dec5_1", "dec2_1", "dec2_59" ]),
    "4032x":  _dec([ "dec16_p", "dec2_3", "dec7_2", "dec3_1", "dec3_0", "dec2_59" ]),
    # the last stage sets the passband, so these have the ripple of 3x / 5x
    "27x":    _dec([ "dec3_2", "dec3_eqm", "dec3_eql" ], "/3 -> equalised /9, passband +-0.06 dB, 91 dB", grade=REJ),
    "125x":   _dec([ "dec5_2", "dec5_1", "dec5_80" ], "/25 -> /5, passband +0.40 / -0.42 dB, 88.5 dB", grade=REJ),
    "15x":    _dec([ "dec5_0", "dec3_48" ],  "/5 -> /3, passband +0.40 / -0.42 dB", grade=REJ),
    "25x":    _dec([ "dec5_1", "dec5_80" ],  "/5 -> /5, passband +0.40 / -0.42 dB, 88.5 dB", grade=REJ),
    "4x":     _dec([ "dec2_1", "dec2_59" ]),
    "8x":     _dec([ "dec2_2", "dec2_1", "dec2_59" ]),
    "16x":    _dec([ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ]),
    "32x":    _dec([ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ]),
    "64x":    _dec(_d64),
    "128x":   _dec(_d128),
    "256x":   _dec([ "dec2_3" ] + _d128),
    # pre-filter (one tile each) -> half-band chain
    "512x":   _dec([ "dec4_p" ] + _d128,             "/4 -> /128"),
    "1024x":  _dec([ "dec8_p" ] + _d128,             "/8 -> /128"),
    "2048x":  _dec([ "dec16_p" ] + _d128,            "/16 -> /128"),
    "4096x":  _dec([ "dec16_p", "dec4_p3" ] + _d64,  "/16 -> /4 -> /64"),

    # /3 first (the shortest one the rest of the chain allows), then half-bands.
    # All fit 8 tiles at fin = fdsp on 7-series and UltraScale.
    "6x":     _dec([ "dec3_0", "dec2_59" ]),
    "12x":    _dec([ "dec3_1", "dec2_1", "dec2_59" ]),
    "24x":    _dec([ "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "48x":    _dec([ "dec3_2" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ]),
    "96x":    _dec([ "dec3_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ]),
    "192x":   _dec([ "dec3_2" ] + [ "dec2_2" ] * 4 + [ "dec2_1", "dec2_59" ]),
    # pre-filter (one tile) -> the /96 chain, the /3 then fits one tile too
    "384x":   _dec([ "dec4_p",  "dec3_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ], "/4 -> /96"),
    "768x":   _dec([ "dec8_p",  "dec3_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ], "/8 -> /96"),
    "1536x":  _dec([ "dec16_p", "dec3_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ], "/16 -> /96"),
    "3072x":  _dec([ "dec16_p", "dec2_3", "dec3_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ], "/16 -> /2 -> /96"),
    # /9 chains: two /3, then half-bands
    "18x":    _dec([ "dec3_1", "dec3_0", "dec2_59" ]),
    "36x":    _dec([ "dec3_2", "dec3_1", "dec2_1", "dec2_59" ]),
    "72x":    _dec([ "dec3_2", "dec3_2", "dec2_2", "dec2_1", "dec2_59" ]),
    "144x":   _dec([ "dec3_2", "dec3_2" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ]),
    "288x":   _dec([ "dec3_2", "dec3_2" ] + [ "dec2_2" ] * 3 + [ "dec2_1", "dec2_59" ]),
    "576x":   _dec([ "dec4_p", "dec3_2", "dec3_2" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ], "/4 -> /144"),
    "1152x":  _dec([ "dec8_p", "dec3_2", "dec3_2" ] + [ "dec2_2" ] * 2 + [ "dec2_1", "dec2_59" ], "/8 -> /144"),
    "54x":    _dec([ "dec3_2", "dec3_1", "dec3_0", "dec2_59" ]),

    # ---- interpolators (fin = fdsp / N) ----
    "i2x":    _int([ "int2_59" ], 2),
    "i4x":    _int([ "int2_59", "int2_1" ], 4),
    "i8x":    _int([ "int2_59", "int2_1", "int2_2" ], 8),
    "i16x":   _int([ "int2_59", "int2_1" ] + [ "int2_2" ] * 2, 16),
    "i32x":   _int([ "int2_59", "int2_1" ] + [ "int2_2" ] * 3, 32),
    "i64x":   _int(_i64, 64),
    "i128x":  _int([ "int2_59", "int2_1" ] + [ "int2_2" ] * 5, 128),
    "i256x":  _int([ "int2_59", "int2_1" ] + [ "int2_2" ] * 5 + [ "int2_4" ], 256),

    # x2 then x3 at the tile clock (a standalone x3 would need fdsp / fin = 6, so there is no i3x)
    "i6x":    _int([ "int2_59", "int3_18r" ], 6,                    "8 tiles, +-0.19 dB, 91.0 dB", grade=REJ),
    "i6xF":   _int([ "int2_39", "int3_23l" ], 6,                    "flat passband, 70.0 dB, 8 tiles", grade=FLAT),
    # exception: 89.9 dB is 0.8 dB short of the 90.7 dB requirement (the most 29 taps of int3_29
    # give in 8 tiles), everything else is met; close enough to be graded STD
    "i12x":   _int([ "int2_59", "int3_29", "int2_2" ], 12,           "8 tiles, 89.9 dB (STD by exception)"),
    # x2 first, then a short x3 on the oversampled signal, then half-bands: 90.7 dB
    "i24x":   _int([ "int2_59", "int3_33" ] + [ "int2_2" ] * 2, 24,  "7 tiles"),
    "i48x":   _int([ "int2_59", "int3_33" ] + [ "int2_2" ] * 3, 48,  "7 tiles"),
    "i96x":   _int([ "int2_59", "int3_33" ] + [ "int2_2" ] * 4, 96,  "8 tiles"),
    # two half-bands first, then the x3 fits one tile
    "i192x":  _int([ "int2_59", "int2_1", "int3_23" ] + [ "int2_2" ] * 4, 192,               "8 tiles"),
    "i384x":  _int([ "int2_59", "int2_1", "int3_23" ] + [ "int2_2" ] * 4 + [ "int2_4" ], 384, "8 tiles"),
    # the same front end up to x96, then a linear x8 / x16 / x32 stage
    "i768x":  _int([ "int2_59", "int2_1", "int3_23" ] + [ "int2_2" ] * 3 + [ "int8_lin" ], 768,   "8 tiles"),
    "i1536x": _int([ "int2_59", "int2_1", "int3_23" ] + [ "int2_2" ] * 3 + [ "int16_lin" ], 1536, "8 tiles"),
    "i3072x": _int([ "int2_59", "int2_1", "int3_23" ] + [ "int2_2" ] * 3 + [ "int32_lin" ], 3072, "8 tiles"),

    # x128 in six tiles (the x4 stage replaces two half-bands), then a linear x4 .. x32 stage,
    # 8 tiles each. One instruction per output sample in the last stage, so x32 is its limit.
    "i512x":  _int(_i128q + [ "int4_lin" ], 512),
    "i1024x": _int(_i128q + [ "int8_lin" ], 1024),
    "i2048x": _int(_i128q + [ "int16_lin" ], 2048),
    "i4096x": _int(_i128q + [ "int32_lin" ], 4096),
}
