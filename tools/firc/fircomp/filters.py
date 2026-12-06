"""Filter stage model and the filter data file loader.

A data file is a Python file that defines plain data, it does not import the compiler:

    FILTERS = { name: dict(kind=..., decim=N | interp=N, coeffs=[...], doc="...") }
    CONFIGS = { name: dict(chain=[filter names], ratio=R, doc="...") | [filter names] }
    TARGET  = dict(stages=8, ...)        # optional defaults for fircomp.Target

kind
    "halfband"   half-band, coeffs = first half of the impulse response up to and including the
                 centre tap (every second value is zero); used for /2 and x2
    "symmetric"  even-length linear phase, coeffs = first half of the impulse response; decimation
    "nyquist"    L-th band interpolator, coeffs = the full impulse response
ratio
    default fdsp / fin of the configuration (first stage input rate), 1 if omitted
"""
import os
import runpy

from .target import DataError

HALFBAND = "halfband"
SYMMETRIC = "symmetric"
NYQUIST = "nyquist"
KINDS = (HALFBAND, SYMMETRIC, NYQUIST)


class Stage:
    """One filter of a chain: coefficients, structure and rate change."""

    def __init__(self, name, kind, coeffs, decim=None, interp=None, doc=""):
        if kind not in KINDS:
            raise DataError("filter %s: unknown kind %r (expected one of %s)" % (name, kind, ", ".join(KINDS)))
        if (decim is None) == (interp is None):
            raise DataError("filter %s: give exactly one of decim / interp" % name)
        n = decim if decim is not None else interp
        if not isinstance(n, int) or n < 2:
            raise DataError("filter %s: rate change must be an integer >= 2" % name)
        if kind == NYQUIST and interp is None:
            raise DataError("filter %s: a nyquist filter is an interpolator" % name)
        if kind == SYMMETRIC and decim is None:
            raise DataError("filter %s: symmetric interpolators are not supported" % name)
        if kind == HALFBAND and n != 2:
            raise DataError("filter %s: a half-band changes the rate by 2" % name)
        coeffs = list(coeffs)
        if not coeffs or any(int(v) != v for v in coeffs):
            raise DataError("filter %s: coeffs must be a non-empty list of integers" % name)
        self.name = name
        self.kind = kind
        self.coeffs = [int(v) for v in coeffs]
        self.decim = decim or 0
        self.interp = interp or 0
        self.ratio = n
        self.doc = doc

    @property
    def is_interp(self):
        return self.interp > 0

    @property
    def is_halfband(self):
        return self.kind == HALFBAND

    def mul_count(self):
        """Number of products per output period. The half-band centre tap is not a product
        (decimators add it through C, interpolators copy the sample)."""
        if self.kind == NYQUIST:
            return sum(1 for v in self.coeffs if v != 0)
        if self.kind == HALFBAND:
            return (len(self.coeffs) + 1) // 2
        return len(self.coeffs)

    def length(self):
        """Impulse response length in samples at the high rate."""
        if self.kind == NYQUIST:
            return len(self.coeffs)
        if self.kind == HALFBAND:
            return 2 * len(self.coeffs) - 1
        return 2 * len(self.coeffs)

    def pair_taps(self):
        """Symmetric tap pairs as (B, A address, D address): one product (x[A] + x[D]) * B each.

        symmetric: addresses are positions in the impulse response.
        halfband:  only the non-zero taps; addresses count samples of that polyphase branch,
                   so A + D is the same for every pair and the centre tap sits in the middle.
        """
        fc = self.coeffs
        if self.kind == HALFBAND:
            return [(fc[2 * k], k, len(fc) - 1 - k) for k in range(self.mul_count())]
        if self.kind == SYMMETRIC:
            return [(fc[k], k, 2 * len(fc) - 1 - k) for k in range(len(fc))]
        raise DataError("filter %s: a nyquist filter has no symmetric pairs" % self.name)

    def impulse(self):
        """Full impulse response."""
        fc = self.coeffs
        if self.kind == NYQUIST:
            return list(fc)
        if self.kind == HALFBAND:
            return fc + fc[-2::-1]
        return fc + fc[::-1]

    def __repr__(self):
        return "%s(%s %s%d, %d taps, %d products)" % (self.name, self.kind, "x" if self.is_interp else "/",
                                                       self.ratio, self.length(), self.mul_count())


# Config.grade: "std" meets the default requirements of the library (flat passband, full
# rejection, fits the tiles); "rej" misses them and favours rejection over passband flatness;
# "flat" misses them and favours passband flatness over rejection.
GRADES = ("std", "rej", "flat")


class Config:
    """A named chain of stages, first stage first, and its default clock ratio."""

    def __init__(self, name, chain, ratio=1, doc="", grade=None):
        self.name = name
        self.chain = list(chain)
        self.ratio = ratio
        self.doc = doc
        self.grade = grade      # one of GRADES, or None if the data file does not say

    @property
    def decim(self):
        r = 1
        for s in self.chain:
            r *= s.decim or 1
        return r

    @property
    def interp(self):
        r = 1
        for s in self.chain:
            r *= s.interp or 1
        return r

    def rate_change(self):
        d, i = self.decim, self.interp
        if d == 1 and i == 1:
            return "bypass"
        return ("x%d" % i if i > 1 else "") + ("/%d" % d if d > 1 else "")


class FilterLibrary:
    def __init__(self, path, filters, configs, target):
        self.path = path
        self.filters = filters      # name -> Stage
        self.configs = configs      # name -> Config
        self.target = target        # dict of Target defaults

    def stage(self, name):
        try:
            return self.filters[name]
        except KeyError:
            raise DataError("unknown filter '%s' (use --list)" % name) from None

    def config(self, name):
        try:
            return self.configs[name]
        except KeyError:
            raise DataError("unknown configuration '%s' (use --list)" % name) from None

    def chain(self, names, ratio=1):
        """Ad-hoc configuration from a list of filter names."""
        return Config("+".join(names) if names else "bypass", [self.stage(n) for n in names], ratio)


def load_library(path):
    """Execute a filter data file and build the library."""
    if not os.path.isfile(path):
        raise DataError("filter data file not found: %s" % path)
    try:
        ns = runpy.run_path(path)
    except Exception as e:
        raise DataError("cannot load filter data file %s: %s: %s" % (path, type(e).__name__, e)) from e
    if "FILTERS" not in ns:
        raise DataError("%s: no FILTERS table" % path)

    filters = {}
    for name, f in ns["FILTERS"].items():
        if not isinstance(f, dict):
            raise DataError("%s: FILTERS[%r] must be a dict" % (path, name))
        extra = set(f) - {"kind", "coeffs", "decim", "interp", "doc"}
        if extra or "kind" not in f or "coeffs" not in f:
            raise DataError("%s: FILTERS[%r]: need kind, coeffs and decim or interp; unknown keys: %s" %
                            (path, name, ", ".join(sorted(extra)) or "none"))
        filters[name] = Stage(name, f["kind"], f["coeffs"], f.get("decim"), f.get("interp"), f.get("doc", ""))

    configs = {}
    for name, c in ns.get("CONFIGS", {}).items():
        if not isinstance(c, dict):
            c = dict(chain=c)
        extra = set(c) - {"chain", "ratio", "doc", "grade"}
        if extra or "chain" not in c:
            raise DataError("%s: CONFIGS[%r]: need chain; unknown keys: %s" % (path, name, ", ".join(sorted(extra)) or "none"))
        chain = []
        for fn in c["chain"]:
            if fn not in filters:
                raise DataError("%s: CONFIGS[%r] refers to unknown filter %r" % (path, name, fn))
            chain.append(filters[fn])
        grade = c.get("grade")
        if grade is not None and grade not in GRADES:
            raise DataError("%s: CONFIGS[%r]: grade must be one of %s" % (path, name, ", ".join(GRADES)))
        configs[name] = Config(name, chain, c.get("ratio", 1), c.get("doc", ""), grade)

    target = ns.get("TARGET", {})
    if not isinstance(target, dict):
        raise DataError("%s: TARGET must be a dict" % path)
    return FilterLibrary(path, filters, configs, dict(target))
