#!/usr/bin/env python3
# Print selected signals of a SymbiYosys counterexample VCD as a table, one row
# per clock cycle (sampled at the rising edges of the top-level clk).
#   ./vcdtab.py <trace.vcd> <regex> [<regex> ...]
# A signal is printed when its full hierarchical name matches any regex
# (re.search). Values are hex; x/z printed as-is.
import re
import sys


def parse(path):
    ids, scope, vals, times = {}, [], {}, []
    cur = {}
    t = None
    with open(path) as f:
        defs = True
        for line in f:
            line = line.strip()
            if not line:
                continue
            if defs:
                if line.startswith('$scope'):
                    scope.append(line.split()[2])
                elif line.startswith('$upscope'):
                    scope.pop()
                elif line.startswith('$var'):
                    p = line.split()
                    width, code, name = int(p[2]), p[3], p[4]
                    ids.setdefault(code, []).append(('.'.join(scope[1:] + [name]), width))
                elif line.startswith('$enddefinitions'):
                    defs = False
                continue
            if line[0] == '#':
                if t is not None:
                    times.append((t, dict(cur)))
                t = int(line[1:])
            elif line[0] in 'bB':
                v, code = line[1:].split()
                cur[code] = v
            elif line[0] in '01xXzZ':
                cur[line[1:]] = line[0]
    if t is not None:
        times.append((t, dict(cur)))
    return ids, times


def hexv(v, width):
    if v is None:
        return '-'
    if any(c in 'xXzZ' for c in v):
        return v
    return format(int(v, 2), 'x')


def main():
    path, pats = sys.argv[1], [re.compile(p) for p in sys.argv[2:]]
    ids, times = parse(path)
    sel = []
    clk = None
    for code, names in ids.items():
        for name, width in names:
            if name == 'clk':
                clk = code
            if any(p.search(name) for p in pats):
                sel.append((name, code, width))
    sel.sort()
    # sample just before each rising edge = state at that step
    steps = []
    prev = '0'
    last = None
    for t, vals in times:
        c = vals.get(clk, '0')
        if prev == '0' and c == '1' and last is not None:
            steps.append(last)
        prev = c
        last = vals
    steps.append(last)
    w = max(len(n) for n, _, _ in sel)
    print(' ' * w + ' ' + ' '.join('%3d' % i for i in range(len(steps))))
    for name, code, width in sel:
        print(name.ljust(w) + ' ' + ' '.join('%3s' % hexv(s.get(code), width)[-3:] for s in steps))


if __name__ == '__main__':
    main()
