#!/usr/bin/env python3
"""IQ imbalance correction check for the uSDR RX/TX chains (tb_usdr_iqimb.v).

For each case the CFG_REG_IQIMB_0..3 values are computed exactly as the host does
(usdr-lib m2_lm6_1/usdr_ctrl.c usdr_calc_iqimb(): float32 math, RX scale AMP_COMP_2CH_0DB,
TX scale AMP_COMP_2CH_3DB), the bench is run, and from the dumped samples the 2x2 matrix
[I'; Q'] = M [I; Q] + offset of every chain is fitted (least squares, best lag). Expected:
    all four chains:  M = g * [[AMP_I, TAN_Q], [TAN_I, AMP_Q]]
with the chain gain g taken from the host-default case.

  iqimb_check.py <xsim snapshot> <bp.mem> <outdir>
"""
import os, subprocess, sys
import numpy as np

IMB_AMPL_MAX, IMB_PHASE_MAX = 262144, 45000
AMP_COMP = {0: 0.35355, 1: 0.5, 2: 0.7071, 3: 1.0}   # 2CH_3DB, 2CH_0DB, 1CH_3DB, 1CH_0DB
RX_AMP_CORR, TX_AMP_CORR = 1, 0                       # usdr_ctrl.c defaults
F = np.float32

def host_regs(ampl, phase, amp_corr):
    """usdr_calc_iqimb(): returns [AMP_I, AMP_Q, TAN_I, TAN_Q] as written (int32 -> 24 bit)."""
    c = F(np.cos(np.pi / 4 * phase / IMB_PHASE_MAX))
    s = F(np.sin(np.pi / 4 * phase / IMB_PHASE_MAX))
    alpha = F(1.0 - ampl / IMB_AMPL_MAX) if ampl > 0 else F(1.0)
    beta = F(1.0 + ampl / IMB_AMPL_MAX) if ampl < 0 else F(1.0)
    scale = F(AMP_COMP[amp_corr])
    f = [scale * c * alpha, scale * c * beta, -(scale * s * alpha), scale * s * beta]
    return [int(F(8388607) * F(v)) for v in f]   # C: int32 = int32 * float (truncation)

def h24(v): return '%06x' % (v & 0xFFFFFF)
def regs_matrix(r): return np.array([[r[0], r[3]], [r[2], r[1]]], dtype=float)

def irr_db(M):
    a, b, c, d = M[0, 0], M[0, 1], M[1, 0], M[1, 1]
    k1 = complex(a + d, c - b) / 2
    k2 = complex(a - d, c + b) / 2
    return 20 * np.log10(abs(k1) / abs(k2)) if abs(k2) > 0 else float('inf')

def fit(inp, out, skip=200):
    """out[n] ~ M inp[n + lag] + o; returns M, offset, rms residual, lag (best of +-800)."""
    best = None
    n = np.arange(skip, len(out))
    for lag in range(-800, 800):
        m = n[(n + lag >= 0) & (n + lag < len(inp))]
        m = m[np.all(np.isfinite(out[m]), axis=1)]
        if len(m) < 400: continue
        X = np.column_stack([inp[m + lag], np.ones(len(m))])
        coef, res, *_ = np.linalg.lstsq(X, out[m], rcond=None)
        rms = np.sqrt(np.mean((X @ coef - out[m]) ** 2))
        if best is None or rms < best[2]:
            best = (coef[:2].T, coef[2], rms, lag)
    return best

def load(path, cols):   # X / Z samples (old TX startup) -> NaN
    rows = [[float('nan') if any(ch in t for ch in 'xXzZ') else float(t) for t in l.split()] for l in open(path) if l.strip()]
    return np.array(rows, dtype=float)[:, cols]

CASES = [  # name, (ampl, phase): host imb_data units (ampl: 262144 = 1.0, phase: 45000 = 45 deg)
    ('default', 0, 0),
    ('ampl+0.1', 26214, 0),
    ('ampl-0.1', -26214, 0),
    ('phase+5deg', 0, 5000),
    ('phase-5deg', 0, -5000),
    ('ampl+0.05,phase-3deg', 13107, -3000),
    ('ampl-0.15,phase+8deg', -39321, 8000),
]

def main():
    snap, ucode, outdir = sys.argv[1:4]
    gains = {}
    ok = True
    print('%-22s %-14s %-26s %-28s %8s %9s %9s  %s' % ('case', 'chain', 'regs AMP_I AMP_Q TAN_I TAN_Q', 'M / g (fitted)', 'max err', 'IRR meas', 'IRR exp', 'result'))
    for name, ampl, phase in CASES:
        rx = host_regs(ampl, phase, RX_AMP_CORR)
        tx = host_regs(ampl, phase, TX_AMP_CORR)
        d = os.path.join(outdir, name.replace(',', '_'))
        os.makedirs(d, exist_ok=True)
        args = ['xsim', snap, '-R', '--testplusarg', 'ucode=' + ucode, '--testplusarg', 'outdir=' + d]
        for i, v in enumerate(rx): args += ['--testplusarg', 'rxiq%d=%s' % (i, h24(v))]
        for i, v in enumerate(tx): args += ['--testplusarg', 'txiq%d=%s' % (i, h24(v))]
        log = subprocess.run(args, capture_output=True, text=True).stdout
        if 'DONE' not in log:
            print(name, 'simulation failed:', [l for l in log.splitlines() if 'DONE' in l or 'TIMEOUT' in l or 'FATAL' in l or 'ERROR' in l])
            ok = False
            continue
        rx_in = load(d + '/rx_in.txt', [0, 1])
        fits = {
            'rx_chain':    (rx_in, load(d + '/rx_old.txt', [0, 1]), rx, rx),
            'rx_chain_ex': (rx_in, load(d + '/rx_new.txt', [0, 1]), rx, rx),
            'tx_chain':    (load(d + '/tx_old_in.txt', [0, 1]), load(d + '/tx_old.txt', [0, 1]), tx, tx),
            'tx_chain_ex': (load(d + '/tx_new_in.txt', [0, 1]), load(d + '/tx_new.txt', [0, 1]), tx, tx),
        }
        res = {}
        for chain, (inp, out, r, rw) in fits.items():
            M, off, rms, lag = fit(inp, out)
            R = regs_matrix(r) if r is not None else np.eye(2)
            if name == 'default':
                gains[chain] = np.trace(M) / np.trace(R)
            g = gains[chain]
            err = np.max(np.abs(M / g - R)) / np.max(np.abs(R))
            res[chain] = (M, lag)
            good = err < 2e-3 and rms < 2.0
            ok &= good
            print('%-22s %-14s %-26s [%9.6f %9.6f; %9.6f %9.6f] %8.1e %8.2f  %8.2f  %s' % (
                name, chain, ' '.join(h24(v) for v in rw), *(M / g / np.max(np.abs(R))).ravel(), err,
                irr_db(M), irr_db(R), 'ok' if good else 'FAIL (rms %.2f lag %d)' % (rms, lag)))
        # usdr_rx_chain_ex must equal usdr_rx_chain word for word (any IQ setting)
        if True:
            o = load(d + '/rx_old.txt', [0, 1, 2, 3]); n = load(d + '/rx_new.txt', [0, 1, 2, 3])
            sh = res['rx_chain_ex'][1] - res['rx_chain'][1]   # new[n] ~ in[n + lag_new]
            a = np.arange(300, len(o) - 50)
            a = a[(a - sh >= 0) & (a - sh < len(n))]
            same = np.all(o[a] == n[a - sh])
            print('%-22s rx_chain_ex == rx_chain word for word (%d words, shift %d): %s' % ('', len(a), sh, 'yes' if same else 'NO'))
            ok &= bool(same)
    print('chain gains g (default case): ' + ', '.join('%s %.4g' % (k, v) for k, v in gains.items()))
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1

if __name__ == '__main__':
    sys.exit(main())
