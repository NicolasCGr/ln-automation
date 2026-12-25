"""
Python port of fit_ring_Q.m and batch_fit_Q.m (ring resonance Q-factor fitting), numpy only.

    from ring_q import fit_ring_q, batch_fit_q
    res, fits, info = fit_ring_q("A6.csv", WlRange=[1529.4, 1530.5])
    T, Qmat, per_file = batch_fit_q(["A6", "A5", "A4"], [1529.4, 1530.5], MinDepth=0.15)

Every step follows the MATLAB code line by line, with the MATLAB functions it relies on
reproduced to their documented behaviour:
  * movmean / movmax / movmedian: window of k points, odd k centred, even k "centred about the
    current and previous elements", windows shrunk at the ends ('Endpoints','shrink')
  * islocalmin: endpoints never minima, flat regions -> centre point, prominence = smaller of the
    highest points left and right before the data goes lower, MinProminence = "at least",
    MinSeparation in samples (most prominent kept), P = prominence of every minimum (0 elsewhere)
  * fminsearch: MATLAB's Nelder-Mead (Lagarias et al.): rho 1, chi 2, psi 0.5, sigma 0.5, initial
    simplex +5 % (0.00025 for zero entries), TolX / TolFun tests incl. 10*eps
  * round: halves away from zero; sort: stable
The option names are the MATLAB ones (WlRange, MinDepth, NumModes, ...), so settings can be copied
between the two. Results are dicts with the same field names as the MATLAB struct / table.
"""
from __future__ import annotations

import csv
import math
import re
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

DEFAULTS = dict(WlRange=None, DarkRange=(1600.0, 1630.0), SignalCol=2, MinDepth=0.2, MinDepthNarrow=None,
                StepWindow=0.012, NumModes=None, EnvWindow=0.1, SmoothNm=5e-4, WinFactor=5.0, MinWin=0.01,
                ClusterFactor=3.0, BaselineOrder=1, Linearize=True, MinSignalFrac=0.05, Robust=True,
                Coupling="under", Plot=False)
RESULT_FIELDS = ("lambda0_nm", "FWHM_pm", "FWHM_err_pm", "Q_loaded", "Q_loaded_err", "Tmin", "ER_dB",
                 "Q_intrinsic", "Q_intrinsic_err", "Q_bus", "Q_bus_err", "R2", "cluster")


class FitError(Exception):
    pass


# --------------------------------------------------------------- MATLAB helpers --
def mround(x: float) -> int:
    """MATLAB round: halves away from zero."""
    return int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)


def _span(k: int) -> Tuple[int, int]:
    k = max(1, int(k))
    before = k // 2                    # odd k: centred; even k: current and previous element centred
    return before, k - 1 - before


def movmean(x: np.ndarray, k: int) -> np.ndarray:
    n = x.size
    b, a = _span(k)
    c = np.concatenate(([0.0], np.cumsum(x, dtype=np.float64)))
    i = np.arange(n)
    lo, hi = np.maximum(0, i - b), np.minimum(n - 1, i + a)
    return (c[hi + 1] - c[lo]) / (hi - lo + 1)


def _sliding_max(xp: np.ndarray, k: int) -> np.ndarray:
    """max(xp[i:i+k]) for every i (van Herk / Gil-Werman, O(n))."""
    m = xp.size
    nb = -(-m // k)
    a = np.concatenate((xp, np.full(nb * k - m, -np.inf))).reshape(nb, k)
    pre = np.maximum.accumulate(a, axis=1).ravel()
    suf = np.maximum.accumulate(a[:, ::-1], axis=1)[:, ::-1].ravel()
    i = np.arange(m - k + 1)
    return np.maximum(suf[i], pre[i + k - 1])


def movmax(x: np.ndarray, k: int) -> np.ndarray:
    b, a = _span(k)
    xp = np.concatenate((np.full(b, -np.inf), x.astype(np.float64), np.full(a, -np.inf)))
    return _sliding_max(xp, b + a + 1)


def _running_median_sorted(x: np.ndarray, k: int) -> np.ndarray:
    """Median of every full window x[j:j+k] (j = 0 .. n-k), kept in a sorted list: O(n k) memory
    moves but no k-sized copies, so long windows (StepWindow 0.5 nm = thousands of points) stay fast
    and small. Same values as np.median (mean of the two middle ones for even k). No NaNs."""
    import bisect
    xs = x.tolist()
    win = sorted(xs[:k])
    m = x.size - k + 1
    out = np.empty(m)
    h = k // 2
    odd = k % 2 == 1
    for j in range(m):
        out[j] = win[h] if odd else 0.5 * (win[h - 1] + win[h])
        if j + k < x.size:
            del win[bisect.bisect_left(win, xs[j])]
            bisect.insort(win, xs[j + k])
    return out


def movmedian(x: np.ndarray, k: int, chunk_elems: int = 20_000_000) -> np.ndarray:
    n = x.size
    b, a = _span(k)
    k = b + a + 1
    out = np.empty(n)
    if n <= k:
        for i in range(n):
            out[i] = np.median(x[max(0, i - b):min(n, i + a + 1)])
        return out
    if k > 1500 and not np.isnan(x).any():
        out[b:n - a] = _running_median_sorted(np.asarray(x, dtype=np.float64), k)
    else:
        win = np.lib.stride_tricks.sliding_window_view(x, k)      # window j covers x[j : j+k]
        chunk = max(1, chunk_elems // k)                            # at most ~160 MB per np.median call
        for s in range(0, win.shape[0], chunk):                     # output index i = j + b
            e = min(win.shape[0], s + chunk)
            out[s + b:e + b] = np.median(win[s:e], axis=1)
    for i in list(range(b)) + list(range(n - a, n)):                # shrunk windows at the ends
        out[i] = np.median(x[max(0, i - b):min(n, i + a + 1)])
    return out


def islocalmin(A: np.ndarray, MinProminence: float = 0.0, MinSeparation: float = 0.0):
    """MATLAB islocalmin(A,'MinProminence',p,'MinSeparation',s) -> (TF, P) for a vector."""
    A = np.asarray(A, dtype=np.float64)
    n = A.size
    TF, P = np.zeros(n, dtype=bool), np.zeros(n)
    if n < 3:
        return TF, P
    # compress flat runs
    starts = np.concatenate(([0], np.nonzero(np.diff(A) != 0)[0] + 1))
    ends = np.concatenate((starts[1:] - 1, [n - 1]))
    R = A[starts]
    m = R.size
    if m < 3:
        return TF, P
    left_max, right_max = _side_maxima(R)
    is_min = np.zeros(m, dtype=bool)
    is_min[1:-1] = (R[:-2] > R[1:-1]) & (R[2:] > R[1:-1])
    prom = np.where(is_min, np.minimum(left_max, right_max) - R, 0.0)
    for j in np.nonzero(is_min)[0]:
        P[starts[j]:ends[j] + 1] = prom[j]                         # P does not depend on FlatSelection
    cand = np.nonzero(is_min & (prom >= MinProminence))[0]
    centre = starts[cand] + (ends[cand] - starts[cand]) // 2
    if MinSeparation > 0 and cand.size > 1:
        order = np.argsort(-prom[cand], kind="stable")
        kept: List[int] = []
        import bisect
        for o in order:
            c = int(centre[o])
            pos = bisect.bisect_left(kept, c)
            if (pos > 0 and c - kept[pos - 1] < MinSeparation) or (pos < len(kept) and kept[pos] - c < MinSeparation):
                continue
            kept.insert(pos, c)
        TF[np.array(kept, dtype=int)] = True
    else:
        TF[centre] = True
    return TF, P


def _side_maxima(R: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """For every j: max of R from just after the previous strictly smaller value (or the start) up
    to j, and from j up to just before the next strictly smaller value (or the end)."""
    def one_side(vals: List[float]) -> List[float]:
        out = [0.0] * len(vals)
        stack: List[Tuple[float, float]] = []                     # (value, max of the stretch before it)
        for j, v in enumerate(vals):
            gap = -math.inf
            while stack and stack[-1][0] >= v:
                pv, pg = stack.pop()
                gap = max(gap, pv, pg)
            out[j] = max(gap, v)
            stack.append((v, gap))
        return out
    vals = R.tolist()
    left = np.array(one_side(vals))
    right = np.array(one_side(vals[::-1])[::-1])
    return left, right


def fminsearch(fun: Callable[[np.ndarray], float], x0, TolX: float = 1e-4, TolFun: float = 1e-4,
               MaxFunEvals: Optional[int] = None, MaxIter: Optional[int] = None):
    """MATLAB fminsearch (same algorithm, constants, initial simplex and stopping tests).
    Returns (x, fval, info) with info = dict(iterations, funcCount, exitflag)."""
    x0 = np.asarray(x0, dtype=np.float64).ravel()
    n = x0.size
    maxfun = 200 * n if MaxFunEvals is None else MaxFunEvals
    maxiter = 200 * n if MaxIter is None else MaxIter
    rho, chi, psi, sigma = 1.0, 2.0, 0.5, 0.5
    v = np.empty((n + 1, n))
    fv = np.empty(n + 1)
    v[0] = x0
    fv[0] = fun(x0)
    for j in range(n):
        y = x0.copy()
        y[j] = (1 + 0.05) * y[j] if y[j] != 0 else 0.00025
        v[j + 1] = y
        fv[j + 1] = fun(y)
    order = np.argsort(fv, kind="stable")
    v, fv = v[order], fv[order]
    itercount, func_evals = 1, n + 1
    while func_evals < maxfun and itercount < maxiter:
        if (np.max(np.abs(fv[0] - fv[1:])) <= max(TolFun, 10 * np.spacing(abs(fv[0]))) and
                np.max(np.abs(v[1:] - v[0])) <= max(TolX, 10 * np.spacing(abs(np.max(v[0]))))):
            break
        xbar = v[:n].mean(axis=0)
        xr = (1 + rho) * xbar - rho * v[n]
        fxr = fun(xr)
        func_evals += 1
        shrink = False
        if fxr < fv[0]:
            xe = (1 + rho * chi) * xbar - rho * chi * v[n]
            fxe = fun(xe)
            func_evals += 1
            if fxe < fxr:
                v[n], fv[n] = xe, fxe
            else:
                v[n], fv[n] = xr, fxr
        elif fxr < fv[n - 1]:
            v[n], fv[n] = xr, fxr
        elif fxr < fv[n]:
            xc = (1 + psi * rho) * xbar - psi * rho * v[n]
            fxc = fun(xc)
            func_evals += 1
            if fxc <= fxr:
                v[n], fv[n] = xc, fxc
            else:
                shrink = True
        else:
            xcc = (1 - psi) * xbar + psi * v[n]
            fxcc = fun(xcc)
            func_evals += 1
            if fxcc < fv[n]:
                v[n], fv[n] = xcc, fxcc
            else:
                shrink = True
        if shrink:
            for j in range(1, n + 1):
                v[j] = v[0] + sigma * (v[j] - v[0])
                fv[j] = fun(v[j])
            func_evals += n
        order = np.argsort(fv, kind="stable")
        v, fv = v[order], fv[order]
        itercount += 1
    exitflag = 1 if (func_evals < maxfun and itercount < maxiter) else 0
    return v[0].copy(), float(fv[0]), dict(iterations=itercount, funcCount=func_evals, exitflag=exitflag)


# -------------------------------------------------------------------- loading --
def read_scan(path) -> np.ndarray:
    """readmatrix(file,'Delimiter',';','NumHeaderLines',1): TOPAS 'Export data' file -> N x 3 array."""
    path = Path(path)
    with open(path, "r", encoding="utf-8-sig", errors="replace") as f:
        f.readline()
        first = f.readline()
    ncol = max(1, len([c for c in first.strip().split(";") if c.strip() != ""]))
    try:
        return np.loadtxt(path, delimiter=";", skiprows=1, usecols=range(ncol), ndmin=2, encoding="utf-8-sig")
    except ValueError:
        rows = []
        with open(path, "r", encoding="utf-8-sig", errors="replace") as f:
            f.readline()
            for line in f:
                parts = line.strip().split(";")[:ncol]
                rows.append([_num(p) for p in parts] + [np.nan] * (ncol - len(parts)))
        return np.array(rows, dtype=float).reshape(-1, ncol)


def _num(s: str) -> float:
    try:
        return float(s)
    except ValueError:
        return np.nan


# -------------------------------------------------------------------- the fit --
def _vp_cost(q, x, y, w, xm, x0g, gg, order, full=False):
    """Variable projection: nonlinear (x0, FWHM) from q, linear part by least squares."""
    N = x0g.size
    x0 = x0g + q[:N] * gg
    g = gg * np.exp(q[N:2 * N])
    xc = x - xm
    M = np.empty((x.size, order + 1 + N))
    M[:, 0] = 1.0
    for k in range(1, order + 1):
        M[:, k] = xc ** k
    for i in range(N):
        M[:, order + 1 + i] = 1.0 / (1.0 + (2.0 * (x - x0[i]) / g[i]) ** 2)
    sw = np.sqrt(w)
    coef = np.linalg.lstsq(sw[:, None] * M, sw * y, rcond=None)[0]
    r = y - M @ coef
    cst = float(np.sum(w * r * r))
    if full:
        return cst, coef, M, x0, g
    return cst


def fit_ring_q(csv_file, progress: Optional[Callable[[str], None]] = None, data: Optional[np.ndarray] = None, **opts):
    """Port of fit_ring_Q. Returns (res, fits, info):
       res  : list of dicts (lambda0_nm, FWHM_pm, FWHM_err_pm, Q_loaded, Q_loaded_err, Tmin, ER_dB,
              Q_intrinsic, Q_intrinsic_err, Q_bus, Q_bus_err, R2, cluster)
       fits : list of dicts per fit window (x, y, yfit, base, x0, g, Q)
       info : dark offset, detection trace (wl, v/env), detected dip indices, messages."""
    unknown = set(opts) - set(DEFAULTS)
    if unknown:
        raise FitError(f"unknown option(s): {', '.join(sorted(unknown))}")
    o = {**DEFAULTS, **{k: v for k, v in opts.items()}}
    over = str(o["Coupling"]).lower().startswith("over")
    say = progress or (lambda m: None)
    info: dict = dict(messages=[])

    # ---- load
    D = read_scan(csv_file) if data is None else data
    col = int(o["SignalCol"]) - 1
    if D.shape[1] <= col:
        raise FitError(f"the file has no column {col + 1}")
    wl, v = D[:, 0], D[:, col]
    ok = ~np.isnan(wl) & ~np.isnan(v)
    wl, v = wl[ok], v[ok]
    ix = np.argsort(wl, kind="stable")
    wl, v = wl[ix], v[ix]
    dark = 0.0
    if o["DarkRange"] is not None and len(o["DarkRange"]) == 2:
        sel = (wl >= o["DarkRange"][0]) & (wl <= o["DarkRange"][1])
        dark = float(np.median(v[sel])) if sel.any() else math.nan
        if math.isnan(dark):
            dark = 0.0
        v = v - dark
        info["messages"].append(f"Detector offset subtracted: {dark:.4g} V")
        info["dark_points"] = int(sel.sum())                       # 0: DarkRange outside the scan (not in MATLAB)
    info["dark"] = dark
    if o["WlRange"] is not None and len(o["WlRange"]) == 2:
        sel = (wl >= o["WlRange"][0]) & (wl <= o["WlRange"][1])
        wl, v = wl[sel], v[sel]
    n = wl.size
    if n < 10:
        raise FitError("fewer than 10 data points in the wavelength range")
    dxs = (wl[-1] - wl[0]) / (n - 1)

    # ---- detection on the envelope-normalized trace
    say("detecting dips")
    nEnv = max(3, mround(o["EnvWindow"] / dxs))
    env = movmean(movmax(v, nEnv), nEnv)
    nSm = max(1, mround(o["SmoothNm"] / dxs))
    with np.errstate(divide="ignore", invalid="ignore"):
        Tn = movmean(v, nSm) / env
    lit = env > o["MinSignalFrac"] * np.max(env)
    Tn[~lit] = 1.0
    sepPts = max(1, mround(2 * o["SmoothNm"] / dxs))

    isMin1, P1 = islocalmin(Tn, MinProminence=o["MinDepth"], MinSeparation=sepPts)
    mdn = o["MinDepthNarrow"]
    if mdn is None and o["NumModes"] is not None:
        mdn = 0.05
    Dn = Tn - movmedian(Tn, max(3, mround(o["StepWindow"] / dxs)))
    if mdn is not None:
        isMin2, P2 = islocalmin(Dn, MinProminence=mdn, MinSeparation=sepPts)
    else:
        isMin2, P2 = np.zeros(n, dtype=bool), np.zeros(n)

    pk = np.nonzero((isMin1 | isMin2) & lit)[0]
    score = np.maximum(P1[pk], P2[pk])
    keep = np.ones(pk.size, dtype=bool)
    for k in range(1, pk.size):
        if pk[k] - pk[k - 1] <= sepPts:
            if score[k] > score[k - 1]:
                keep[k - 1] = False
            else:
                keep[k] = False
    pk, score = pk[keep], score[keep]
    if o["NumModes"] is not None and pk.size > o["NumModes"]:
        ord_ = np.argsort(-(P2[pk] + P1[pk]), kind="stable")
        pk = np.sort(pk[ord_[:int(o["NumModes"])]])
    with np.errstate(divide="ignore", invalid="ignore"):
        info.update(wl=wl, tn=v / env, pk=pk.copy(), n=n, dxs=dxs)
    if pk.size == 0:
        info["messages"].append(f"No dips found (MinDepth={o['MinDepth']:.2f}).")
        return [], [], info

    # FWHM guess from half-depth crossings on Tn and on the high-passed trace
    fg = np.zeros(pk.size)
    for k, p in enumerate(pk):
        half = (1 + Tn[p]) / 2
        iL = p
        while iL > 0 and Tn[iL] < half:
            iL -= 1
        iR = p
        while iR < n - 1 and Tn[iR] < half:
            iR += 1
        w1 = (iR - iL) * dxs
        half = Dn[p] / 2
        iL = p
        while iL > 0 and Dn[iL] < half:
            iL -= 1
        iR = p
        while iR < n - 1 and Dn[iR] < half:
            iR += 1
        w2 = (iR - iL) * dxs
        fg[k] = max(min(w1, w2), 5 * dxs)

    clusters: List[List[int]] = [[0]]
    for k in range(1, pk.size):
        if (pk[k] - pk[k - 1]) * dxs < o["ClusterFactor"] * (fg[k] + fg[k - 1]) / 2:
            clusters[-1].append(k)
        else:
            clusters.append([k])

    # ---- fit each cluster
    res: List[dict] = []
    fits: List[dict] = []
    order = int(o["BaselineOrder"])
    nb = order + 1
    for c, ks in enumerate(clusters):
        say(f"fitting window {c + 1}/{len(clusters)}")
        hw = max(o["WinFactor"] * float(np.max(fg[ks])), o["MinWin"])
        i1 = max(0, int(pk[ks[0]]) - mround(hw / dxs))
        i2 = min(n - 1, int(pk[ks[-1]]) + mround(hw / dxs))
        idx = np.arange(i1, i2 + 1)
        x, y = wl[idx].copy(), v[idx].copy()
        if o["Linearize"]:
            k0 = (idx - idx[0]).astype(np.float64)
            x = np.polyval(np.polyfit(k0, x, 1), k0)
        xm = float(np.mean(x))
        x0g = x[pk[ks] - i1]
        gg = fg[ks].astype(np.float64)
        N = len(ks)
        w = np.ones(y.size)
        q = np.zeros(2 * N)
        nIter = 1 + 5 * bool(o["Robust"])
        for _ in range(nIter):
            cost = lambda qq, w=w: _vp_cost(qq, x, y, w, xm, x0g, gg, order)
            q, _, _ = fminsearch(cost, q, TolX=1e-8, TolFun=1e-14, MaxFunEvals=4000 * N, MaxIter=4000 * N)
            q, _, _ = fminsearch(cost, q, TolX=1e-8, TolFun=1e-14, MaxFunEvals=4000 * N, MaxIter=4000 * N)
            if o["Robust"]:
                _, coef, M, _, _ = _vp_cost(q, x, y, w, xm, x0g, gg, order, full=True)
                r = y - M @ coef
                with np.errstate(divide="ignore", invalid="ignore"):
                    u = r / (4.685 * 1.4826 * np.median(np.abs(r - np.median(r))))
                    w = (1 - u ** 2) ** 2 * (np.abs(u) < 1)
        _, coef, M, x0, g = _vp_cost(q, x, y, w, xm, x0g, gg, order, full=True)
        yfit = M @ coef
        r = y - yfit
        ybar = np.sum(w * y) / np.sum(w)
        R2 = 1 - np.sum(w * r ** 2) / np.sum(w * (y - ybar) ** 2)

        # parameter covariance from the full Jacobian
        B = coef[nb:]
        cols = [M]
        for i in range(N):
            qq = 2 * (x - x0[i]) / g[i]
            den = (1 + qq ** 2) ** 2
            cols.append((B[i] * 4 * qq / (g[i] * den))[:, None])            # d/dx0
        for i in range(N):
            qq = 2 * (x - x0[i]) / g[i]
            den = (1 + qq ** 2) ** 2
            cols.append((B[i] * 2 * qq ** 2 / (g[i] * den))[:, None])       # d/dFWHM
        J = np.hstack(cols)
        s2 = np.sum(w * r ** 2) / (np.sum(w > 0) - J.shape[1])
        C = s2 * np.linalg.pinv(J.T @ (w[:, None] * J))
        sg = np.sqrt(np.diag(C[-N:, -N:]))
        nP = J.shape[1]
        bc = coef[:nb][::-1]
        dbc = np.polyder(bc) if nb > 1 else np.array([0.0])
        for i in range(N):
            base = float(np.polyval(bc, x0[i] - xm))
            dbase = float(np.polyval(dbc, x0[i] - xm))
            Tmin = max(0.0, min(1.0, 1 + B[i] / base))
            QL = x0[i] / g[i]
            sT = math.sqrt(Tmin)
            iB, ixx, ig = nb + i, nb + N + i, nb + 2 * N + i
            gT = np.zeros(nP)
            gT[:nb] = -B[i] / base ** 2 * (x0[i] - xm) ** np.arange(nb)
            gT[iB] = 1 / base
            gT[ixx] = -B[i] / base ** 2 * dbase
            gS = gT / (2 * max(sT, 1e-3))
            gQ = np.zeros(nP)
            gQ[ixx] = 1 / g[i]
            gQ[ig] = -x0[i] / g[i] ** 2
            with np.errstate(divide="ignore", invalid="ignore"):
                Qa = 2 * QL / (1 + sT)
                ga = 2 / (1 + sT) * gQ - 2 * QL / (1 + sT) ** 2 * gS
                Qb = 2 * QL / (1 - sT) if sT != 1 else math.inf
                gb = 2 / (1 - sT) * gQ + 2 * QL / (1 - sT) ** 2 * gS if sT != 1 else np.full(nP, math.inf)
            if over:
                Qa, Qb, ga, gb = Qb, Qa, gb, ga
            res.append(dict(
                lambda0_nm=float(x0[i]), FWHM_pm=1e3 * float(g[i]), FWHM_err_pm=1e3 * float(sg[i]),
                Q_loaded=float(QL), Q_loaded_err=float(math.sqrt(max(0.0, gQ @ C @ gQ))),
                Tmin=float(Tmin), ER_dB=float(-10 * math.log10(max(Tmin, 1e-6))),
                Q_intrinsic=float(Qa), Q_intrinsic_err=_sqrt(ga @ C @ ga),
                Q_bus=float(Qb), Q_bus_err=_sqrt(gb @ C @ gb), R2=float(R2), cluster=c,
                window_nm=float(x[-1] - x[0])))                    # (not in the MATLAB struct)
        base_curve = np.polyval(bc, x - xm)
        fits.append(dict(x=x, y=y, yfit=yfit, base=base_curve, x0=np.array(x0), g=np.array(g),
                         Q=np.array(x0) / np.array(g), cluster=c))

    # ---- clean-up: drop unphysical fits and double detections
    if res:
        res = [e for e in res if not (e["FWHM_pm"] < 3e3 * dxs or e["Tmin"] > 0.97 or
                                       e["FWHM_err_pm"] > 0.3 * e["FWHM_pm"])]
        res = [res[i] for i in np.argsort([e["lambda0_nm"] for e in res], kind="stable")]
        k = 1
        while k < len(res):
            if abs(res[k]["lambda0_nm"] - res[k - 1]["lambda0_nm"]) * 1e3 < \
                    0.5 * min(res[k]["FWHM_pm"], res[k - 1]["FWHM_pm"]):
                if res[k]["R2"] > res[k - 1]["R2"]:
                    del res[k - 1]
                else:
                    del res[k]
            else:
                k += 1
        if o["NumModes"] is not None and len(res) > o["NumModes"]:
            ord_ = np.argsort([e["Tmin"] for e in res], kind="stable")
            res = [res[i] for i in np.sort(ord_[:int(o["NumModes"])])]
        kept = sorted({e["cluster"] for e in res})
        fits = [f for f in fits if f["cluster"] in kept]
    info["coupling"] = "over" if over else "under"
    return res, fits, info


def suspect_reason(e: dict) -> str:
    """Why a fit should not be trusted ('' if it looks fine). Not part of fit_ring_Q: the MATLAB
    clean-up keeps these, e.g. on dips much wider than StepWindow allows for."""
    win = e.get("window_nm")
    if win and e["FWHM_pm"] / 1e3 > 0.5 * win:
        return f"fit window {win * 1e3:.0f} pm < 2 x FWHM; try a larger StepWindow"
    if e["Q_loaded"] < 1e3:
        return "Q below 1000: not a real resonance fit"
    return ""


def _sqrt(v: float) -> float:
    v = float(v)
    return math.sqrt(v) if v >= 0 else (math.nan if not math.isinf(v) else math.inf)


def report(res: Sequence[dict], coupling: str = "under") -> str:
    """The table fit_ring_Q prints."""
    lines = [f"\n  Coupling regime assumed: {coupling}-coupled",
             "  #  lambda0 (nm)  FWHM (pm)       Q_loaded            Q_intrinsic           Q_bus             ER (dB)   R2"]
    for k, e in enumerate(res, 1):
        lines.append("%3d  %11.5f  %6.3f  %9.4g +/- %-8.2g %9.4g +/- %-8.2g %9.4g +/- %-8.2g %6.2f  %.4f" % (
            k, e["lambda0_nm"], e["FWHM_pm"], e["Q_loaded"], e["Q_loaded_err"], e["Q_intrinsic"],
            e["Q_intrinsic_err"], e["Q_bus"], e["Q_bus_err"], e["ER_dB"], e["R2"]))
    return "\n".join(lines)


# ---------------------------------------------------------------------- batch --
T_COLUMNS = ("File", "Lambda0_nm", "Q_loaded", "Q_err", "Q_intrinsic", "Qi_err", "Q_bus", "Qbus_err",
             "FWHM_pm", "ER_dB", "R2")


def batch_fit_q(files: Sequence, wl_range=None, out_dir=None, progress=None, **opts):
    """Port of batch_fit_Q. Returns (T, Qmat, per_file):
       T        : list of row dicts, one per resonance (T_COLUMNS); a file with none -> one NaN row
       Qmat     : list of row dicts, one per file: File, nRes, Lambda_k, Q_k, Qi_k, Qbus_k
       per_file : {name: dict(res, fits, info, error)} for plotting
    Writes Q_results.csv and Q_summary.csv into out_dir (if given)."""
    if wl_range is None or len(wl_range) == 0:
        wl_range = (1529.4, 1530.5)                       # batch_fit_Q's default
    say = progress or (lambda i, name, msg: None)
    per_file: Dict[str, dict] = {}
    names: List[str] = []
    for k, f in enumerate(files):
        name, entry = fit_one(f, wl_range, progress=lambda m, k=k, f=f: say(k, scan_name(f), m), **opts)
        names.append(name)
        per_file[name] = entry
    T, Qmat = build_tables(names, {n: per_file[n]["res"] for n in names})
    if out_dir is not None:
        save_tables(out_dir, T, Qmat)
    return T, Qmat, per_file


def scan_name(f) -> str:
    """'C:\\scans\\A0.csv' / '/x/A0.csv' / 'A0' -> 'A0' (either kind of slash)."""
    base = re.split(r"[\\/]", str(f))[-1]
    return base[:-4] if base.lower().endswith(".csv") else base


def fit_one(f, wl_range, progress=None, **opts) -> Tuple[str, dict]:
    """One file the way batch_fit_Q does it: '.csv' added if missing, errors kept (not raised)."""
    fn = str(f)
    if not fn.lower().endswith(".csv"):
        fn += ".csv"
    name = scan_name(fn)
    entry = dict(res=[], fits=[], info={}, error="")
    try:
        r, fits, info = fit_ring_q(fn, WlRange=wl_range, progress=progress, **opts)
        entry.update(res=sorted(r, key=lambda e: e["lambda0_nm"]), fits=fits, info=info)
    except FitStopped:
        raise
    except Exception as e:                                       # batch_fit_Q: warning, then carry on
        entry["error"] = str(e) or e.__class__.__name__
    return name, entry


class FitStopped(Exception):
    """Raised from a progress callback to stop a running fit."""


def build_tables(names: Sequence[str], results: Dict[str, List[dict]]) -> Tuple[List[dict], List[dict]]:
    """batch_fit_Q's long table T and wide table Qmat from {name: res}."""
    T: List[dict] = []
    wide: List[np.ndarray] = []
    for name in names:
        r = sorted(results.get(name) or [], key=lambda e: e["lambda0_nm"])
        if not r:
            T.append(dict(File=name, **{c: math.nan for c in T_COLUMNS[1:]}))
            wide.append(np.zeros((0, 4)))
            continue
        for e in r:
            T.append(dict(File=name, Lambda0_nm=e["lambda0_nm"], Q_loaded=e["Q_loaded"], Q_err=e["Q_loaded_err"],
                          Q_intrinsic=e["Q_intrinsic"], Qi_err=e["Q_intrinsic_err"], Q_bus=e["Q_bus"],
                          Qbus_err=e["Q_bus_err"], FWHM_pm=e["FWHM_pm"], ER_dB=e["ER_dB"], R2=e["R2"]))
        wide.append(np.array([[e["lambda0_nm"], e["Q_loaded"], e["Q_intrinsic"], e["Q_bus"]] for e in r]))
    nMax = max([1] + [m.shape[0] for m in wide])
    Qmat = []
    for name, m in zip(names, wide):
        row = dict(File=name, nRes=m.shape[0])
        for j, tag in enumerate(("Lambda", "Q", "Qi", "Qbus")):
            for kk in range(nMax):
                row[f"{tag}_{kk + 1}"] = float(m[kk, j]) if kk < m.shape[0] else math.nan
        Qmat.append(row)
    return T, Qmat


def save_tables(out_dir, T: List[dict], Qmat: List[dict]) -> Tuple[Path, Path]:
    a, b = Path(out_dir) / "Q_results.csv", Path(out_dir) / "Q_summary.csv"
    write_table(a, T, list(T_COLUMNS))
    write_table(b, Qmat, list(Qmat[0].keys()) if Qmat else ["File", "nRes"])
    return a, b


def _fmt(v) -> str:
    if isinstance(v, float):
        if math.isnan(v):
            return "NaN"
        if math.isinf(v):
            return "Inf" if v > 0 else "-Inf"
        return format(v, ".15g")
    return str(v)


def write_table(path: Path, rows: Sequence[dict], columns: Sequence[str]) -> None:
    """Like MATLAB writetable: header of variable names, comma separated, NaN written as NaN."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(columns)
        for r in rows:
            w.writerow([_fmt(r.get(c, math.nan)) for c in columns])


# ------------------------------------------------- helpers for the control panel --
def natural_name_key(name: str):
    """'A2' < 'A10' (numbers compared as numbers)."""
    return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", str(name))]


def _decimate(a: np.ndarray, n_max: int) -> np.ndarray:
    a = np.asarray(a)
    return a if a.size <= n_max else a[:: int(math.ceil(a.size / n_max))]


def fit_job(path, wl_range, opts: dict, n_plot: int = 4000) -> dict:
    """fit_one for the control panel's Q tab, run in a worker process: the same fit, with the big
    arrays (the whole trace, every point of each fit window) thinned so the result is small to send
    back. Keys: res, fits, info (messages, dark, dark_points, n_dips), error, why."""
    name, entry = fit_one(path, wl_range, **opts)
    fits = []
    for f in entry["fits"]:
        g = dict(f)
        for k in ("x", "y", "yfit", "base"):
            g[k] = _decimate(f[k], n_plot)
        fits.append(g)
    info = entry.get("info") or {}
    n_dips = int(len(info.get("pk", [])))
    entry["fits"] = fits
    entry["info"] = {k: v for k, v in info.items() if k in ("messages", "dark", "dark_points", "coupling", "n", "dxs")}
    entry["info"]["n_dips"] = n_dips
    if not entry["error"] and not entry["res"]:
        entry["why"] = "no dips deeper than MinDepth" if not n_dips else "dips found, but no fit passed the clean-up"
    entry["name"] = name
    return entry


def read_results_table(path) -> Tuple[Dict[str, List[dict]], List[str]]:
    """Q_results.csv (batch_fit_Q's long table, written by MATLAB or by this module) ->
    ({name: [result dicts]}, names in file order). A NaN row = a scan with no resonance.
    Raises ValueError if the file is not that table."""
    out: Dict[str, List[dict]] = {}
    order: List[str] = []
    with open(path, newline="", encoding="utf-8-sig") as f:
        rd = csv.DictReader(f)
        if not rd.fieldnames or not {"File", "Lambda0_nm", "Q_loaded"} <= set(rd.fieldnames):
            raise ValueError(f"{Path(path).name} is not a Q_results table (columns {rd.fieldnames})")
        for row in rd:
            name = row["File"]
            if name not in out:
                out[name] = []
                order.append(name)

            def g(k):
                try:
                    return float(row.get(k) or "nan")
                except ValueError:
                    return math.nan
            if math.isnan(g("Lambda0_nm")):
                continue
            out[name].append(dict(lambda0_nm=g("Lambda0_nm"), Q_loaded=g("Q_loaded"), Q_loaded_err=g("Q_err"),
                                  Q_intrinsic=g("Q_intrinsic"), Q_intrinsic_err=g("Qi_err"), Q_bus=g("Q_bus"),
                                  Q_bus_err=g("Qbus_err"), FWHM_pm=g("FWHM_pm"), ER_dB=g("ER_dB"), R2=g("R2")))
    return out, order


def upsert_tables(out_dir, name: str, res: Sequence[dict]) -> Tuple[Path, Path]:
    """Put one scan's results into Q_results.csv / Q_summary.csv in out_dir, keeping the other scans
    already in them (the scan's old rows are replaced). Same format as batch_fit_Q."""
    a = Path(out_dir) / "Q_results.csv"
    results: Dict[str, List[dict]] = {}
    order: List[str] = []
    if a.exists():
        results, order = read_results_table(a)
    if name not in results:
        order.append(name)
    results[name] = list(res)
    order = sorted(order, key=natural_name_key)
    T, Qmat = build_tables(order, results)
    return save_tables(out_dir, T, Qmat)


if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        print("usage: python ring_q.py A6.csv [wl_lo wl_hi]")
        sys.exit(1)
    rng = [float(sys.argv[2]), float(sys.argv[3])] if len(sys.argv) >= 4 else None
    r, _, inf = fit_ring_q(sys.argv[1], WlRange=rng)
    print("\n".join(inf["messages"]))
    print(report(r, inf.get("coupling", "under")))
