"""Does a flat four-wire layer stay flat, or does it pop out of plane towards the cover?

The PIP solver starts exactly flat, so by symmetry it can report a flat shape that is not stable.
`stiffness` gives the smallest out-of-plane stiffness of a flat solution. Negative means it pops out.
"""
from __future__ import annotations

import numpy as np

from slim.wiring import rod, routes


def stiffness(x, h, diameter=routes.OD):
    """Smallest eigenvalue of the energy for moves along the motor axis, per mm of wire (1/mm^4).

    Exact second derivative of the released bending, length and wire contact energies about a flat
    shape x (wires, nodes, 3) with segment lengths h. Motor backs and cheek are left out, because
    they block one direction only.
    """
    W, N, _ = x.shape
    e = np.diff(x, axis=1)
    ln = np.linalg.norm(e, axis=2)
    t = e / ln[..., None]
    H = np.zeros((W * N, W * N))

    def add(n, a, b, k):
        H[np.ix_(n, n)] += k * np.outer(a, b)

    for w in range(W):
        for i in range(N - 1):
            n = np.arange(2) + w * N + i
            add(n, (-1, 1), (-1, 1), rod.STRETCH * (ln[w, i] / h[w] - 1) / ln[w, i])      # axial force
        for i in range(N - 2):
            n, a, b = np.arange(3) + w * N + i, np.array([-1, 1, 0]) / ln[w, i], np.array([0, -1, 1]) / ln[w, i+1]
            c = float(t[w, i] @ t[w, i+1])
            add(n, a, a, c / h[w]), add(n, b, b, c / h[w]), add(n, a, b, -1 / h[w]), add(n, b, a, -1 / h[w])
    for i in range(W):                                                                     # squeezed neighbours
        for j in range(W):
            if i == j:
                continue
            rel = x[i, 2:-2, None] - x[j, None, :-1]
            s = np.clip((rel * e[j]).sum(2) / (e[j]**2).sum(1), 0, 1)
            d = np.linalg.norm(rel - s[..., None] * e[j], axis=2)
            k = d.argmin(1)
            for p, m in enumerate(k):
                if d[p, m] < diameter:
                    n, a = np.array([i * N + p + 2, j * N + m, j * N + m + 1]), np.array([1, s[p, m] - 1, -s[p, m]])
                    add(n, a, a, rod.CONTACT / 2 * (d[p, m] - diameter) / d[p, m])
    free = np.concatenate([np.arange(w * N + 2, (w + 1) * N - 2) for w in range(W)])
    return float(np.linalg.eigvalsh(H[np.ix_(free, free)])[0] / np.mean(h))
