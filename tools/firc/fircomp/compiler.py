"""Chain compiler: schedules every stage of a chain and lays the stages side by side on the
tile row. See doc/firc.md, "Building a chain"."""
import logging

from .layout import Layout
from .target import LayoutError

log = logging.getLogger("firc")


class Program:
    """Compiled chain: `tiles[t][r]` is the instruction of tile t at program row r."""

    def __init__(self, target, layouts, fdsp, fin, fout):
        self.target = target
        self.layouts = layouts          # one Layout per stage, plus the forwarding filler if any
        self.fdsp = fdsp
        self.fin = fin
        self.fout = fout
        self.tiles = [col for l in layouts for col in l.columns]
        self._mark_end()

    def _mark_end(self):
        """RST wraps the tile program counter. It is set on the last instruction of the
        program and on every unused row after it except the very last one (the counter wraps
        there by itself), so a full-depth program carries no RST at all."""
        depth = self.target.cmd_depth
        for tile in self.tiles:
            for r in range(depth - 1):
                tile[r].rst = 0 if tile[r + 1].valid else 1

    @property
    def used_tiles(self):
        return sum(len(l.columns) for l in self.layouts if l.stage is not None)


def compile_chain(chain, target, fdsp, fin, pad_idle=False):
    """Compile a list of Stage objects (first stage first) for input sample rate `fin` and
    tile clock `fdsp`. An empty chain is a bypass.

    pad_idle  schedule interpolators padded with do-nothing rows up to
              the clock budget (see doc/firc.md, "Idle rows")."""
    if fdsp <= 0 or fin <= 0:
        raise LayoutError("fdsp and fin must be positive")
    layouts = []
    rate = fin
    used = 0
    for i, stage in enumerate(chain):
        lay = Layout.schedule(stage, target, fdsp, rate, pad_idle)
        stage_in = rate
        # same float expressions as the rate bookkeeping the tables were validated with
        rate = rate * stage.interp if stage.is_interp else rate / stage.decim
        layouts.append(lay)
        used += lay.ccount
        log.info("stage %d: %-10s %s  in %.6g MHz -> out %.6g MHz  budget %d  %s", i, stage.name,
                 ("x%d" if stage.is_interp else "/%d") % stage.ratio, stage_in / 1e6, rate / 1e6, lay.budget, lay.describe())
        if rate > fdsp:
            raise LayoutError("stage %d (%s): output rate %.6g MHz exceeds the tile clock %.6g MHz" %
                              (i, stage.name, rate / 1e6, fdsp / 1e6))
    if used > target.stages:
        raise LayoutError("chain needs %d tiles (%s), the target has %d" %
                          (used, " + ".join(str(l.ccount) for l in layouts), target.stages))
    if used < target.stages:
        layouts.append(Layout.forward(target, target.stages - used))
    log.info("total: %d of %d tiles", used, target.stages)
    return Program(target, layouts, fdsp, fin, rate)
