#!/usr/bin/env python3
"""Concept figures for the report (schematic, not data): the I1 soft field, and the phase 2
zone / dependency graph / deadlock model.

  python3 plot_concept_figures.py --out docs/figures/concept

Writes soft_field.png (section 5.10) and zones_adg.png (sections 7.2-7.4).
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon
import numpy as np

D = 0.6  # minimum centre distance 2r + m, also the band where w = 1 with R = D


def band(path, half):
    """Polygon of points within `half` of a polyline (rough offset, enough for a sketch)."""
    path = np.asarray(path, float)
    left, right = [], []
    for i in range(len(path)):
        a = path[max(i - 1, 0)]
        b = path[min(i + 1, len(path) - 1)]
        t = (b - a) / np.linalg.norm(b - a)
        n = np.array([-t[1], t[0]])
        left.append(path[i] + half * n)
        right.append(path[i] - half * n)
    return np.vstack([left, right[::-1]])


def soft_field(out):
    fig, ax = plt.subplots(figsize=(8.4, 4.6))
    a = np.array([[0.5, 1.0], [3.0, 1.6], [5.0, 2.4], [7.5, 2.6], [10.5, 3.6]])
    ax.add_patch(Polygon(band(a, D), closed=True, color="#f4a6a6", alpha=0.55, lw=0))
    ax.plot(a[:, 0], a[:, 1], color="#b00020", lw=2.2)
    ax.text(0.5, 0.55, "Robot 1 (lập trước)", color="#b00020", fontsize=10)
    # obstacles: a wall with two openings
    for x0, x1 in [(4.0, 4.4)]:
        ax.add_patch(plt.Rectangle((x0, -0.5), x1 - x0, 1.7, color="#444444"))
        ax.add_patch(plt.Rectangle((x0, 3.0), x1 - x0, 3.2, color="#444444"))
    # robot 2: M3 follows robot 1 through the same corridor, M5 bends away
    m3 = np.array([[0.8, 1.6], [3.1, 2.0], [5.0, 2.65], [7.6, 2.85], [10.2, 4.1]])
    m5 = np.array([[0.8, 1.6], [2.2, 2.6], [4.2, 2.75], [6.2, 3.6], [8.6, 4.3], [10.2, 4.1]])
    ax.plot(m3[:, 0], m3[:, 1], "--", color="#555555", lw=1.8, label="Robot 2, M3: đi chung dải với robot 1")
    ax.plot(m5[:, 0], m5[:, 1], color="#1565c0", lw=2.2, label="Robot 2, M5 (I1): bị lái ra khỏi dải")
    ax.plot(*m3[0], "o", color="#1565c0", ms=8)
    ax.plot(*m3[-1], "*", color="#1565c0", ms=13)
    ax.annotate("Trường mềm: w = 1 trong dải D quanh đường cũ\n(không chặn ô nào, chỉ lái lấy mẫu)",
                xy=(9.0, 2.75), xytext=(6.1, 0.15), fontsize=9.5,
                arrowprops=dict(arrowstyle="->", color="#b00020"))
    ax.annotate("Khe hẹp duy nhất: vẫn đi chung được\n(fallback lập lại không trường mềm)",
                xy=(4.2, 2.1), xytext=(0.4, 4.6), fontsize=9.5,
                arrowprops=dict(arrowstyle="->", color="#444444"))
    ax.set_xlim(0, 11)
    ax.set_ylim(-0.5, 6.2)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.legend(loc="upper right", fontsize=9, framealpha=0.95)
    ax.set_title("I1: planner biết đường của robot đã lập (sơ đồ, không theo tỉ lệ)", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "soft_field.png"), dpi=150)
    plt.close(fig)


BOX_W, BOX_H = 1.1, 0.5


def node(ax, xy, text, color):
    w, h = BOX_W, BOX_H
    ax.add_patch(FancyBboxPatch((xy[0] - w / 2, xy[1] - h / 2), w, h, boxstyle="round,pad=0.04",
                                fc=color, ec="#333333", lw=1))
    ax.text(xy[0], xy[1], text, ha="center", va="center", fontsize=8.5)


def arrow(ax, p, q, color="#333333", rad=0.0, lw=1.2):
    """Arrow from the edge of box p to the edge of box q (same row: sides; rows apart: top/bottom)."""
    if abs(p[1] - q[1]) < 1e-9:
        s = 1 if q[0] > p[0] else -1
        p, q = (p[0] + s * BOX_W / 2, p[1]), (q[0] - s * BOX_W / 2, q[1])
    else:
        s = 1 if q[1] > p[1] else -1
        p, q = (p[0], p[1] + s * BOX_H / 2), (q[0], q[1] - s * BOX_H / 2)
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="-|>", color=color, lw=lw,
                                                    shrinkA=0, shrinkB=0,
                                                    connectionstyle=f"arc3,rad={rad}"))


def graph(ax, seq_a, seq_b, cross, title, cycle=None):
    ca, cb = "#fde2e2", "#dde9fb"
    pa = {e: (1.0 + 1.6 * i, 2.0) for i, e in enumerate(seq_a)}
    pb = {e: (1.0 + 1.6 * i, 0.5) for i, e in enumerate(seq_b)}
    for e, p in pa.items():
        node(ax, p, e, ca)
    for e, p in pb.items():
        node(ax, p, e, cb)
    for seq, pos in ((seq_a, pa), (seq_b, pb)):
        for u, v in zip(seq, seq[1:]):
            arrow(ax, pos[u], pos[v])
    allp = {**{("A", k): v for k, v in pa.items()}, **{("B", k): v for k, v in pb.items()}}
    for (u, v) in cross:
        red = cycle is not None and (u, v) in cycle
        arrow(ax, allp[u], allp[v], color="#c62828" if red else "#2e7d32", rad=0.0, lw=2.0)
    ax.text(0.05, 2.0, "A", fontsize=11, weight="bold", va="center")
    ax.text(0.05, 0.5, "B", fontsize=11, weight="bold", va="center")
    ax.set_xlim(-0.1, 1.0 + 1.6 * max(len(seq_a), len(seq_b)) - 0.6)
    ax.set_ylim(-0.1, 2.6)
    ax.axis("off")
    ax.set_title(title, fontsize=10)


def zones_adg(out):
    fig = plt.figure(figsize=(12.5, 7.2))
    # (a) geometry: two paths cross, one zone
    ax = fig.add_axes([0.02, 0.50, 0.34, 0.44])
    t = np.linspace(0, 1, 50)
    ax.plot(0.5 + 9 * t, 1 + 4 * t, color="#c62828", lw=2)
    ax.plot(0.5 + 9 * t, 5 - 4 * t, color="#1565c0", lw=2)
    za = (0.5 + 9 * np.array([0.38, 0.62]), 1 + 4 * np.array([0.38, 0.62]))
    zb = (0.5 + 9 * np.array([0.38, 0.62]), 5 - 4 * np.array([0.38, 0.62]))
    ax.plot(*za, color="#c62828", lw=7, alpha=0.4)
    ax.plot(*zb, color="#1565c0", lw=7, alpha=0.4)
    ax.text(0.3, 0.5, "A", color="#c62828", weight="bold")
    ax.text(0.3, 5.2, "B", color="#1565c0", weight="bold")
    ax.text(5.0, 3.55, "vùng z", ha="center", fontsize=10)
    ax.text(3.2, 1.6, "vào_A(z)", fontsize=8.5, color="#c62828")
    ax.text(6.2, 4.15, "ra_A(z)", fontsize=8.5, color="#c62828")
    ax.text(3.0, 4.1, "vào_B(z)", fontsize=8.5, color="#1565c0")
    ax.text(6.2, 1.6, "ra_B(z)", fontsize=8.5, color="#1565c0")
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 6)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title("(a) Vùng: đoạn hai đường gần nhau dưới D.\nAn toàn ⇔ A và B không cùng lúc ở trong z", fontsize=10)
    # (b) dependency graph for (a), A goes first
    ax = fig.add_axes([0.40, 0.52, 0.58, 0.40])
    graph(ax, ["đầu", "vào(z)", "ra(z)", "đích"], ["đầu", "vào(z)", "ra(z)", "đích"],
          [(("A", "ra(z)"), ("B", "vào(z)"))],
          "(b) Đồ thị phụ thuộc khi A đi trước ở z: cạnh xanh = B chỉ vào z sau khi A đã ra")
    # (c) deadlock: A meets z2 then z1, B meets z1 then z2; A first at z1, B first at z2
    ax = fig.add_axes([0.02, 0.04, 0.47, 0.38])
    sa = ["vào(z2)", "ra(z2)", "vào(z1)", "ra(z1)"]
    sb = ["vào(z1)", "ra(z1)", "vào(z2)", "ra(z2)"]
    cyc = {(("A", "ra(z1)"), ("B", "vào(z1)")), (("B", "ra(z2)"), ("A", "vào(z2)"))}
    graph(ax, sa, sb, list(cyc),
          "(c) Deadlock: A đi trước ở z1, B đi trước ở z2 → chu trình (đỏ):\n"
          "A chờ B ra z2, B chờ A ra z1", cycle=cyc)
    # (d) repair: flip z2 so A goes first there too
    ax = fig.add_axes([0.52, 0.04, 0.47, 0.38])
    graph(ax, sa, sb, [(("A", "ra(z1)"), ("B", "vào(z1)")), (("A", "ra(z2)"), ("B", "vào(z2)"))],
          "(d) Sửa tầng 1: đổi thứ tự ở z2 (A đi trước) → hết chu trình,\nlập lịch theo thứ tự tô-pô")
    fig.savefig(os.path.join(out, "zones_adg.png"), dpi=150)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--out", required=True)
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)
    soft_field(a.out)
    zones_adg(a.out)
    print("saved", a.out)


if __name__ == "__main__":
    main()
