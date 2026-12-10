#!/usr/bin/env python3
"""Figures of the maps, scenario kinds and example paths used in the multi-robot report.

Draws five PNGs into --out:
  maps_dataset.png   the 12 environments of the original dataset (map_0), which ones are used
  maps_gap.png       flappy_10 and rooms_10 with gaps 20 / 6 / 4 / 2 m, with a zoom on one gap
  scenario_kinds.png the five scenario kinds on flappy_10/map_0 (N = 8): starts, goals
  paths_by_env.png   M3 paths and conflict zones on four environments (crossing, N = 8)
  shortcut.png       one run before and after the shortcut step (I3)

Only reads the dataset, the scenario files and the E9 results; changes nothing.

Example (WSL):
  python3 plot_map_figures.py --out docs/figures/maps
"""
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import multi_common as mc

EXTENT = [-100, 100, -100, 100]
D = 0.6  # 2 r + m, r = 0.25 m, m = 0.1 m


def shade_of(grid, inflated=None):
    shade = np.ones(grid.shape)
    if inflated is not None:
        shade[inflated] = 0.78
    shade[grid] = 0.15
    return shade.T


def draw_map(ax, grid, inflated=None, ticks=False):
    ax.imshow(shade_of(grid, inflated), origin="lower", extent=EXTENT, cmap="gray", vmin=0, vmax=1,
              interpolation="nearest")
    ax.set_xlim(-100, 100)
    ax.set_ylim(-100, 100)
    if not ticks:
        ax.set_xticks([])
        ax.set_yticks([])


def load(root, env, m=0):
    grid = mc.load_occupancy(os.path.join(root, env, "map_{}.pcd".format(m)))
    return grid, mc.inflate(grid, 0.5 * D)


def fig_dataset(root, out):
    used = {"blobs_10", "blobs_20", "blobs_40", "narrow_10", "narrow_20", "flappy_10", "flappy_20",
            "rooms_10", "rooms_20"}
    fig, axes = plt.subplots(4, 3, figsize=(10.5, 14))
    for i, t in enumerate(["blobs", "narrow", "flappy", "rooms"]):
        for j, f in enumerate([10, 20, 40]):
            env = "{}_{}".format(t, f)
            grid, inf = load(root, env)
            ax = axes[i, j]
            draw_map(ax, grid, inf)
            ok = env in used
            ax.set_title("{}  ({})".format(env, "dùng" if ok else "bỏ: hết lối cho robot"),
                         fontsize=11, color="black" if ok else "#b00020")
            if not ok:
                for s in ax.spines.values():
                    s.set_edgecolor("#b00020")
                    s.set_linewidth(2.5)
    fig.suptitle("Dataset gốc: 4 loại × 3 mật độ vật cản, map_0 (đen: vật cản; xám: phần nới thêm D/2 = 0,3 m)",
                 fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.975])
    fig.savefig(os.path.join(out, "maps_dataset.png"), dpi=80)
    plt.close(fig)


def gap_window(grid, kind):
    """Centre of one gap to zoom on: flappy wall at y = -20 m; rooms door at y = -33.3 m, x = -25 m."""
    if kind == "rooms":
        return -25.0, -100.0 + 200.0 / 3
    iy = int((-20.0 + 100.0) / mc.RES)
    row = grid[:, iy]
    best, cur, start, bstart = 0, 0, 0, 0
    for ix, occ in enumerate(row):
        if not occ:
            if cur == 0:
                start = ix
            cur += 1
            if cur > best:
                best, bstart = cur, start
        else:
            cur = 0
    return -100.0 + (bstart + best / 2.0) * mc.RES, -20.0


def fig_gap(root, out):
    fig, axes = plt.subplots(2, 4, figsize=(15, 8.2))
    for i, t in enumerate(["flappy", "rooms"]):
        for j, (suffix, w) in enumerate([("", 20), ("_gap6", 6), ("_gap4", 4), ("_gap2", 2)]):
            env = "{}_10{}".format(t, suffix)
            grid, inf = load(root, env)
            ax = axes[i, j]
            draw_map(ax, grid, inf)
            tag = "dataset gốc" if w == 20 else "tự sinh thêm"
            ax.set_title("{}  (khe {} m, {})".format(env, w, tag), fontsize=11)
            cx, cy = gap_window(grid, t)
            h = 16.0
            ax.add_patch(plt.Rectangle((cx - h, cy - h), 2 * h, 2 * h, fill=False, ec="#d62728", lw=1.5))
            ins = ax.inset_axes([0.60, 0.60, 0.38, 0.38])
            i0, i1 = int((cx - h + 100) / mc.RES), int((cx + h + 100) / mc.RES)
            j0, j1 = int((cy - h + 100) / mc.RES), int((cy + h + 100) / mc.RES)
            crop = shade_of(grid[i0:i1, j0:j1], inf[i0:i1, j0:j1])
            ins.imshow(crop, origin="lower", extent=[cx - h, cx + h, cy - h, cy + h], cmap="gray",
                       vmin=0, vmax=1, interpolation="nearest", aspect="auto")
            ins.set_xticks([])
            ins.set_yticks([])
            for s in ins.spines.values():
                s.set_edgecolor("#d62728")
                s.set_linewidth(1.5)
    fig.suptitle("Biến thể khe hẹp (mật độ 10%): cùng cách sinh, chỉ đổi độ rộng khe. Ô đỏ: phóng to 32 × 32 m quanh một khe",
                 fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(os.path.join(out, "maps_gap.png"), dpi=80)
    plt.close(fig)


def draw_scenario(ax, sc, colors, zorder=4):
    for k, (s, g) in enumerate(zip(sc["starts"], sc["goals"])):
        c = colors[k % len(colors)]
        ax.plot([s[0], g[0]], [s[1], g[1]], "--", color=c, lw=0.9, alpha=0.8, zorder=zorder - 1)
        ax.plot(*s, "o", color=c, ms=7, mec="k", zorder=zorder)
        ax.plot(*g, "*", color=c, ms=12, mec="k", zorder=zorder)


def fig_scenarios(root, scen_root, out):
    env = "flappy_10"
    grid, inf = load(root, env)
    scen = mc.load_json(os.path.join(scen_root, env, "map_0.json"))["scenarios"]
    by_id = {s["id"]: s for s in scen}
    colors = plt.cm.tab10(np.arange(10))
    notes = {
        "random_50": "ngẫu nhiên, s–g ≥ 50 m",
        "random_150": "ngẫu nhiên, s–g ≥ 150 m",
        "parallel": "dưới → trên, cùng thứ tự",
        "crossing": "dưới → trên, đích đảo thứ tự",
        "swap": "như parallel, xen kẽ đi ngược chiều",
    }
    fig, axes = plt.subplots(1, 5, figsize=(20, 4.6))
    for ax, sid in zip(axes, [20, 60, 100, 140, 180]):
        sc = by_id[sid]
        draw_map(ax, grid, inf)
        draw_scenario(ax, sc, colors)
        ax.set_title("{} (kịch bản {})\n{}".format(sc["kind"], sid, notes[sc["kind"]]), fontsize=11)
    fig.suptitle("Năm loại kịch bản trên flappy_10/map_0, N = 8 (tròn: điểm đầu; sao: đích; nét đứt chỉ nối điểm đầu với đích của cùng robot)",
                 fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.86])
    fig.savefig(os.path.join(out, "scenario_kinds.png"), dpi=80)
    plt.close(fig)


def piece(path, s0, s1):
    seg = np.hypot(*(path[1:] - path[:-1]).T)
    arc = np.concatenate(([0.0], np.cumsum(seg)))
    keep = (arc >= s0) & (arc <= s1)
    pts = [np.array([np.interp(s0, arc, path[:, 0]), np.interp(s0, arc, path[:, 1])])]
    pts += list(path[keep])
    pts.append(np.array([np.interp(s1, arc, path[:, 0]), np.interp(s1, arc, path[:, 1])]))
    return np.array(pts)


def get_run(res_root, env, sid, method="fconnect+reserve"):
    data = mc.load_json(os.path.join(res_root, env, "map_0_result.json"))
    return next(r for r in data["runs"] if r["scenario"] == sid and r["method"] == method and r["trial"] == 0)


def draw_paths(ax, run, key="path", zones=True):
    colors = plt.cm.tab10(np.arange(10))
    paths = {}
    for k, r in enumerate(run["robots"]):
        if not r.get(key):
            continue
        p = np.array(r[key])
        paths[k] = p
        c = colors[k % 10]
        ax.plot(p[:, 0], p[:, 1], color=c, lw=1.2, zorder=2)
        ax.plot(*p[0], "o", color=c, ms=7, mec="k", zorder=4)
        ax.plot(*p[-1], "*", color=c, ms=12, mec="k", zorder=4)
    if zones:
        for z in run.get("zones", []):
            for robot, s0, s1 in ((z["a"], z["a_in"], z["a_out"]), (z["b"], z["b_in"], z["b_out"])):
                seg = piece(paths[robot], s0, s1)
                ax.plot(seg[:, 0], seg[:, 1], color="red", lw=3.0, alpha=0.45, zorder=3)


def fig_paths(root, res_root, out):
    cases = [("blobs_20", 144), ("narrow_10", 141), ("flappy_10_gap4", 144), ("rooms_10", 140)]
    fig, axes = plt.subplots(1, 4, figsize=(20, 5.4))
    for ax, (env, sid) in zip(axes, cases):
        grid, inf = load(root, env)
        run = get_run(res_root, env, sid)
        draw_map(ax, grid, inf)
        draw_paths(ax, run)
        ax.set_title("{}, kịch bản {} ({}, N = {})\n{} vùng giao nhau, tổng {:.0f} m".format(
            env, sid, run["kind"], run["N"], run["n_zones"], run["total_length"]), fontsize=11)
    fig.suptitle("Đường đi của M3 (RRT-FConnect + giữ chỗ + rút gọn) trên bốn loại bản đồ, map_0. Đỏ đậm: các đoạn thuộc vùng giao nhau",
                 fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.87])
    fig.savefig(os.path.join(out, "paths_by_env.png"), dpi=80)
    plt.close(fig)


def fig_shortcut(root, res_root, out):
    env, sid = "narrow_10", 141
    grid, inf = load(root, env)
    run = get_run(res_root, env, sid)
    fig, axes = plt.subplots(1, 2, figsize=(12, 6.3))
    for ax, key, title in ((axes[0], "path_raw", "Trước rút gọn: đường RRT gấp khúc, tổng {:.0f} m".format(run["total_length_raw"])),
                           (axes[1], "path", "Sau rút gọn (I3): tổng {:.0f} m".format(run["total_length"]))):
        draw_map(ax, grid, inf)
        draw_paths(ax, run, key=key, zones=False)
        ax.set_title(title, fontsize=11)
    fig.suptitle("{}/map_0, kịch bản {} ({}, N = {}), M3".format(env, sid, run["kind"], run["N"]), fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(os.path.join(out, "shortcut.png"), dpi=80)
    plt.close(fig)


def main():
    home = os.path.expanduser("~")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dataset-root", default="/home/huy/rrt/dataset_maps_200x200")
    p.add_argument("--scenarios", default=os.path.join(home, "rrt_results/multi/full/scenarios"))
    p.add_argument("--results", default=os.path.join(home, "rrt_results/multi/i1_rq3_fb/results"))
    p.add_argument("--out", required=True)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    fig_dataset(args.dataset_root, args.out)
    fig_gap(args.dataset_root, args.out)
    fig_scenarios(args.dataset_root, args.scenarios, args.out)
    fig_paths(args.dataset_root, args.results, args.out)
    fig_shortcut(args.dataset_root, args.results, args.out)
    print("saved to", args.out)


if __name__ == "__main__":
    main()
