"""matplotlib (Agg) renders of the new part alone and placed in the stock toolhead."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

import stock_toolhead as st
from render_reference import triangles

# name, u axis, v axis (3-vectors) and the direction towards the viewer
AXES = {
    "front (from -Y, X right, Z up)": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
    "side (from +X, front -Y on the left)": ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
    "top (from +Z, front -Y at the bottom)": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "bottom (from -Z, front -Y at the top)": ((1, 0, 0), (0, -1, 0), (0, 0, -1)),
}


def _iso(w):
    w = np.array(w, float)
    w /= np.linalg.norm(w)
    right = np.cross((0, 0, 1), w)
    right /= np.linalg.norm(right)
    up = np.cross(w, right)
    return tuple(right), tuple(up), tuple(w)


def _draw(ax, T, view, color, alpha, shade=True, edge=False):
    u, v, w = (np.array(a, float) for a in view)
    P = T.reshape(-1, 3) @ np.stack([u, v], 1)
    P = P.reshape(-1, 3, 2)
    depth = (T @ w).mean(axis=1)
    order = np.argsort(depth)          # far first
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    ln = np.linalg.norm(n, axis=1)
    ln[ln == 0] = 1
    n = n / ln[:, None]
    light = 0.35 + 0.65 * np.abs(n @ w) if shade else np.ones(len(T))
    base = np.array(matplotlib.colors.to_rgb(color))
    cols = np.clip(light[:, None] * base[None, :], 0, 1)
    ax.add_collection(PolyCollection(P[order], facecolors=np.c_[cols[order], np.full(len(T), alpha)],
                                     edgecolors="none" if not edge else (0, 0, 0, 0.15), linewidths=0.2))


def render_assembly(new_shape, parts, path, nozzle_tip=None):
    _, kept = st.classify(parts)
    fig, axs = plt.subplots(1, 4, figsize=(34, 12))
    tris = []
    for p in kept:
        if "wire harness" in p.english or "ptfe tube" in p.english:
            continue
        T = triangles(p.shape, 0.4)
        if len(T):
            tris.append((p, T))
    Tn = triangles(new_shape, 0.1)
    for ax, (name, view) in zip(axs, AXES.items()):
        for p, T in tris:
            fan = "5020 turbofan" in p.english
            _draw(ax, T, view, "tab:blue" if fan else "gray", 0.35 if fan else 0.18, shade=False)
        _draw(ax, Tn, view, "tab:orange", 0.95)
        if nozzle_tip is not None:
            u, v, _ = (np.array(a, float) for a in view)
            q = np.array(nozzle_tip)
            ax.plot(q @ u, q @ v, "k*", ms=14)
        ax.set_title(name)
        ax.autoscale()
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
    fig.suptitle("New blower mount (orange) with the kept stock toolhead parts (gray, 5020 fan blue)")
    fig.savefig(path, dpi=50, bbox_inches="tight")
    plt.close(fig)


def render_part(new_shape, path):
    Tn = triangles(new_shape, 0.05)
    views = [("iso front-left-top", _iso((-0.6, -0.8, 0.7))), ("iso back-right-bottom", _iso((0.6, 0.8, -0.5)))]
    views += list(AXES.items())
    fig, axs = plt.subplots(2, 3, figsize=(30, 20))
    for ax, (name, view) in zip(axs.flat, views):
        _draw(ax, Tn, view, "tab:orange", 1.0, edge=True)
        ax.set_title(name)
        ax.autoscale()
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
    fig.savefig(path, dpi=50, bbox_inches="tight")
    plt.close(fig)
