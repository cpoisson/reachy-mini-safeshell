"""Reference simulation of the coupled tracking model, copied from the study's fitting code
(tools/tracking_model.py: ``_discrete`` and ``simulate``), to check the filter's step-response matrix against it."""

import numpy as np
from scipy.linalg import expm

GRID = 0.01  # 10 ms
SUB = 5


def _discrete(A, B, h):
    Ac = np.zeros((12, 12))
    Ac[:6, 6:] = np.eye(6)
    Ac[6:, :6], Ac[6:, 6:] = -A, -B
    Bc = np.zeros((12, 6))
    Bc[6:] = A
    E = expm(np.block([[Ac, Bc], [np.zeros((6, 18))]]) * h)
    return E[:12, :12], E[:12, 12:]


def simulate(U, y0, A, B, d, dt=GRID, sub=SUB):
    """U (n, m, 6) joint targets of m runs on a dt grid, held; y0 (m, 6) rest. Returns (n, m, 6).

    Dead time by linear interpolation of the input, then the exact discretisation of the linear system on ``sub``
    substeps per sample (input held over each substep)."""
    n = U.shape[0]
    h = dt / sub
    Phi, Gam = _discrete(A, B, h)
    t = np.arange(n * sub) * h
    Ud = np.empty((n * sub,) + U.shape[1:])
    for j in range(6):
        src = np.clip((t - d[j]) / dt, 0, n - 1)
        i0 = np.floor(src).astype(int)
        i1 = np.minimum(i0 + 1, n - 1)
        f = (src - i0)[:, None]
        Ud[:, :, j] = (1 - f) * U[i0, :, j] + f * U[i1, :, j]
    x = np.concatenate([y0, np.zeros_like(y0)], axis=1).T  # (12, m)
    out = np.empty(U.shape)
    for s in range(n * sub):
        if s % sub == 0:
            out[s // sub] = x[:6].T
        x = Phi @ x + Gam @ Ud[s].T
    return out
