#!/usr/bin/env python3
"""Animation of the phase 2 plan (coordinate_multi.py) of one scenario, one panel per method, on the
same clock. Robots are drawn as dots much larger than their real size (0.25 m on a 200 m map).
A dot with a thick black ring is a robot standing at the edge of a zone, waiting for its turn;
a star is a robot at its goal. Thin lines are the paths, red stretches are their conflict zones.
"""
import argparse
import json
import os
from types import SimpleNamespace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

import coordinate_multi as cm
import multi_common as mc


def timed_plan(run, eps, v_max, seed):
    """Same steps, and the same random numbers, as coordinate_multi.coordinate: default order, then
    flip, then priority. Returns the rng too, so the delays drawn next are the ones of the RQ5 run."""
    plan = cm.Plan(run, eps, v_max)
    orders, bad = cm.default_orders(plan.zones)
    if bad:
        raise SystemExit("endpoint rules conflict: no plan")
    rng = np.random.default_rng(seed + 7919 * run["scenario"] + 104729 * run["trial"])
    t, cycle = plan.schedule(orders)
    if cycle is not None:
        new, t, _ = cm.repair_flip(plan, orders, 200, rng)
        if t is None:
            new, t = cm.repair_priority(plan, rng)
        orders = new
    return plan, orders, t, rng


def collisions(plan, prof, dt=0.05, limit=0.5):
    """(time, x, y) of the first moment of every contact between two robots (closer than limit)."""
    end = max(T[-1] for T, _ in prof)
    grid = np.arange(0.0, end + dt, dt)
    P = []
    for r, (T, S) in enumerate(prof):
        s = np.interp(grid, T, S)
        path, arcs = plan.paths[r]
        P.append(np.stack([np.interp(s, arcs, path[:, 0]), np.interp(s, arcs, path[:, 1])], axis=1))
    out = []
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            close = np.linalg.norm(P[i] - P[j], axis=1) < limit
            starts = np.flatnonzero(close & ~np.concatenate([[False], close[:-1]]))
            for k in starts:
                out.append((grid[k], *(0.5 * (P[i][k] + P[j][k]))))
    return sorted(out)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("result")
    p.add_argument("--scenario", type=int, required=True)
    p.add_argument("--trial", type=int, default=0)
    p.add_argument("--methods", default="fconnect+reserve,fconnect+aware")
    p.add_argument("--labels", default="M3 (reserve),M5 (aware + fallback)")
    p.add_argument("--dataset-root", default="/home/huy/rrt/dataset_maps_200x200")
    p.add_argument("--eps", type=float, default=0.2)
    p.add_argument("--v-max", type=float, default=1.0)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--step", type=float, default=4.0, help="simulated seconds per frame")
    p.add_argument("--fps", type=int, default=10)
    p.add_argument("--dpi", type=int, default=70)
    p.add_argument("--delays", action="store_true",
                   help="one method (first of --methods) with the delays of the RQ5 run: by order vs by timetable")
    p.add_argument("--delay-p", type=float, default=0.5)
    p.add_argument("--delay-max", type=float, default=20.0)
    p.add_argument("--out", required=True)
    a = p.parse_args()

    data = mc.load_json(a.result)
    env = os.path.basename(os.path.dirname(os.path.abspath(a.result)))
    name = os.path.basename(a.result).replace("_result.json", "")
    grid = mc.load_occupancy(os.path.join(a.dataset_root, env, name + ".pcd"))
    shade = np.ones(grid.shape)
    shade[mc.inflate(grid, 0.5 * data["D"])] = 0.8
    shade[grid] = 0.35

    methods, labels = a.methods.split(","), a.labels.split(",")
    panels = []

    def get_run(m):
        return next(r for r in data["runs"] if r["scenario"] == a.scenario and r["trial"] == a.trial and r["method"] == m)

    if a.delays:
        run = get_run(methods[0])
        plan, orders, t, rng = timed_plan(run, a.eps, a.v_max, a.seed)
        delays = cm.draw_delays(plan, rng, a.delay_p, a.delay_max)
        td, _ = plan.schedule(orders, delays)
        by_order = plan.profiles(td, delays)
        by_time = [cm.shift_profile(T, S, *d) if d is not None else (T, S) for (T, S), d in zip(plan.profiles(t), delays)]
        tag = labels[0].split(" ")[0]
        panels = [(run, plan, by_order), (run, plan, by_time)]
        labels = [tag + ", by order (waits for the robot ahead)", tag + ", by timetable (keeps its own clock)"]
        print("delays:", [(round(d[0]), round(d[1], 1)) if d else None for d in delays])
    else:
        for m in methods:
            run = get_run(m)
            plan, orders, t, rng = timed_plan(run, a.eps, a.v_max, a.seed)
            panels.append((run, plan, plan.profiles(t)))
    end = max(T[-1] for _, _, prof in panels for T, _ in prof)
    times = np.arange(0.0, end + a.step, a.step)

    fig, axes = plt.subplots(1, len(panels), figsize=(6 * len(panels), 6.9), dpi=a.dpi, facecolor="white")
    axes = np.atleast_1d(axes)
    colors = plt.cm.tab10(np.arange(10))
    artists = []
    for ax, label, (run, plan, prof) in zip(axes, labels, panels):
        ax.imshow(shade.T, origin="lower", extent=[-100, 100, -100, 100], cmap="gray", vmin=0, vmax=1, interpolation="nearest")
        for r, (path, arcs) in enumerate(plan.paths):
            ax.plot(path[:, 0], path[:, 1], color=colors[r % 10], lw=0.8, alpha=0.6)
            ax.plot(*path[-1], "*", color=colors[r % 10], ms=9, mec="k", mew=0.5, alpha=0.5)
        for z in plan.zones:
            for r, s0, s1 in ((z["a"], z["a_in"], z["a_out"]), (z["b"], z["b_in"], z["b_out"])):
                path, arcs = plan.paths[r]
                s = np.linspace(s0, s1, max(2, int((s1 - s0) / 0.5) + 2))
                ax.plot(np.interp(s, arcs, path[:, 0]), np.interp(s, arcs, path[:, 1]), color="red", lw=2.5, alpha=0.35)
        ax.set_xlim(-100, 100)
        ax.set_ylim(-100, 100)
        ax.set_xticks([])
        ax.set_yticks([])
        dots = ax.scatter(np.zeros(len(prof)), np.zeros(len(prof)), s=90, c=[colors[r % 10] for r in range(len(prof))],
                          edgecolors="k", linewidths=0.5, zorder=5)
        title = ax.set_title("", fontsize=11)
        goal = [T[-1] for T, _ in prof]
        hits = collisions(plan, prof) if a.delays else []
        marks = ax.scatter([], [], s=260, marker="X", c="red", edgecolors="k", linewidths=0.8, zorder=6)
        artists.append(SimpleNamespace(ax=ax, label=label, plan=plan, prof=prof, dots=dots, title=title,
                                       goal=goal, wait=np.zeros(len(prof)), hits=hits, marks=marks))
    if a.delays:
        head = "Ring = standing still (waiting, or a delay the plan did not know). Red X = two robots closer than 0.5 m."
    else:
        head = "Ring = waiting at a zone edge."
    fig.suptitle("%s/%s, scenario %d (%s), N = %d. Dots not to scale.\n%s"
                 % (env, name, a.scenario, panels[0][0]["kind"], panels[0][0]["N"], head), fontsize=10, y=0.985)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.01, top=0.82, wspace=0.03)

    def frame(k):
        t = times[k]
        out = []
        for A in artists:
            xy, lw = [], []
            for r, (T, S) in enumerate(A.prof):
                s = np.interp(t, T, S)
                s_next = np.interp(t + 0.5, T, S)
                path, arcs = A.plan.paths[r]
                xy.append((np.interp(s, arcs, path[:, 0]), np.interp(s, arcs, path[:, 1])))
                waiting = t < A.goal[r] and s_next - s < 1e-6
                A.wait[r] = min(t, A.goal[r]) - s / a.v_max  # time so far not spent moving
                lw.append(3.0 if waiting else 0.5)
            A.dots.set_offsets(np.array(xy))
            A.dots.set_linewidths(lw)
            done = sum(t >= g for g in A.goal)
            n_wait = sum(1 for x in lw if x > 1)
            if a.delays:
                seen = [h for h in A.hits if h[0] <= t]
                if seen:
                    A.marks.set_offsets(np.array([(x, y) for _, x, y in seen]))
                A.title.set_text("%s\nt = %4.0f s   standing still: %d   at goal: %d/%d   collisions so far: %d"
                                 % (A.label, t, n_wait, done, len(A.goal), len(seen)))
            else:
                A.title.set_text("%s   t = %4.0f s\nwaiting now: %d   at goal: %d/%d   total wait so far: %4.0f s   makespan: %.0f s"
                                 % (A.label, t, n_wait, done, len(A.goal), A.wait.sum(), max(A.goal)))
            out += [A.dots, A.title, A.marks]
        return out

    # Every frame is stored whole (no frame differences), so no viewer can leave old dots behind.
    imgs = []
    for k in range(len(times)):
        frame(k)
        fig.canvas.draw()
        rgb = Image.frombuffer("RGBA", fig.canvas.get_width_height(), fig.canvas.buffer_rgba()).convert("RGB")
        imgs.append(rgb.quantize(colors=128, method=Image.MEDIANCUT))
    imgs[0].save(a.out, save_all=True, append_images=imgs[1:], duration=int(1000 / a.fps), loop=0,
                 disposal=2, optimize=False)
    print("saved", a.out, len(times), "frames")


if __name__ == "__main__":
    main()
