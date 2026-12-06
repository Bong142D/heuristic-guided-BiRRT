#!/usr/bin/env python3
"""Phase 2 (coordination) on the paths of phase 1: order the robots through each conflict zone,
build the dependency graph, detect deadlocks, and compute the timed plan.

Model (HUONG_DAN_MULTI_ROBOT.md, section 5.6):
- Each zone z between robots a and b is a pair of arc-length intervals, one on each path. Outside
  them the two paths are at least D apart, so the only rule is: a and b are never inside z at the
  same time. Each interval is widened by `eps` on both sides to cover the sampling of the zone ends.
- Each zone gets an order: which robot goes through it first. The second robot stops at the start
  of its interval until the first has left its interval.
- Events: for each robot, enter(z) at in - eps and exit(z) at out + eps, sorted along the path.
  Edges: consecutive events of the same robot, and exit(first, z) -> enter(second, z).
  A cycle in this graph is a deadlock: every robot in it waits for another one in it.
- Robots move at v_max or stand still (decided 04/12). Without a cycle, the earliest times follow
  from a topological pass: an enter event happens when the robot arrives and every robot it waits
  for has left; an exit event when the robot arrives.

Endpoints: a robot whose start lies in z is inside z at time 0, so it must go first; a robot whose
goal lies in z stays there for good, so it must go last. If both rules apply to the same zone in
opposite directions, the plan is infeasible with these paths.
"""
import argparse
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

ENTER, EXIT = 1, 0  # at the same arc length an exit comes before an enter


def path_arrays(path):
    p = np.asarray(path, dtype=float)
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    arcs = np.concatenate([[0.0], np.cumsum(seg)])
    return p, arcs


def forced_order(z):
    """Robot that must go first in zone z because of an endpoint, None if free, 'conflict' if impossible."""
    must_first, must_last = set(), set()
    if z["start_a"]:
        must_first.add(z["a"])
    if z["start_b"]:
        must_first.add(z["b"])
    if z["goal_a"]:
        must_last.add(z["a"])
    if z["goal_b"]:
        must_last.add(z["b"])
    other = {z["a"]: z["b"], z["b"]: z["a"]}
    first = set(must_first) | {other[r] for r in must_last}
    if len(first) > 1:
        return "conflict"
    return next(iter(first)) if first else None


def default_orders(zones):
    """B1 default: the robot that would reach the zone first, moving at v_max without stopping,
    goes first (ties: lower index). Endpoint rules override. Returns (orders, n_endpoint_conflicts)."""
    orders, bad = [], 0
    for z in zones:
        f = forced_order(z)
        if f == "conflict":
            bad += 1
            f = z["a"]  # any choice; the plan is reported infeasible
        if f is None:
            f = z["a"] if z["a_in"] <= z["b_in"] else z["b"]
        orders.append(f)
    return orders, bad


class Plan:
    """Events and dependency graph of one run, for a given order of every zone."""

    def __init__(self, run, eps, v_max=1.0):
        self.run = run
        self.eps = eps
        self.v = v_max
        self.paths = [path_arrays(r["path"]) for r in run["robots"]]
        self.lengths = [a[-1] for _, a in self.paths]
        self.zones = run.get("zones", [])
        # per robot: list of (arc, kind, zone index), sorted along the path
        ev = defaultdict(list)
        for k, z in enumerate(self.zones):
            for r, s0, s1 in ((z["a"], z["a_in"], z["a_out"]), (z["b"], z["b_in"], z["b_out"])):
                L = self.lengths[r]
                ev[r].append((max(0.0, s0 - eps), ENTER, k))
                ev[r].append((min(L, s1 + eps), EXIT, k))
        self.events = [sorted(ev[r], key=lambda e: (e[0], e[1])) for r in range(len(self.paths))]
        self.node = {}  # (robot, kind, zone) -> position in that robot's event list
        for r, evs in enumerate(self.events):
            for i, (_, kind, k) in enumerate(evs):
                self.node[(r, kind, k)] = i

    def cross_edges(self, orders):
        """(robot, index) of exit(first) -> (robot, index) of enter(second), one per zone."""
        out = []
        for k, z in enumerate(self.zones):
            first = orders[k]
            second = z["b"] if first == z["a"] else z["a"]
            out.append(((first, self.node[(first, EXIT, k)]), (second, self.node[(second, ENTER, k)]), k))
        return out

    def schedule(self, orders):
        """Earliest times of all events. Returns (times, None) or (None, cycle), cycle as a list of zone indices."""
        n = len(self.events)
        preds = defaultdict(list)  # (r, i) -> [(r', i')]
        indeg = {}
        for r in range(n):
            for i in range(len(self.events[r])):
                indeg[(r, i)] = 1 if i > 0 else 0
        succ = defaultdict(list)
        for r in range(n):
            for i in range(1, len(self.events[r])):
                succ[(r, i - 1)].append((r, i))
        for u, w, k in self.cross_edges(orders):
            succ[u].append(w)
            preds[w].append(u)
            indeg[w] += 1
        t = {}
        ready = [u for u, d in indeg.items() if d == 0]
        while ready:
            u = ready.pop()
            r, i = u
            s = self.events[r][i][0]
            prev_s, prev_t = (0.0, 0.0) if i == 0 else (self.events[r][i - 1][0], t[(r, i - 1)])
            tt = prev_t + (s - prev_s) / self.v
            for p in preds[u]:
                tt = max(tt, t[p])
            t[u] = tt
            for w in succ[u]:
                indeg[w] -= 1
                if indeg[w] == 0:
                    ready.append(w)
        if len(t) == len(indeg):
            return t, None
        return None, self.find_cycle(succ, set(indeg) - set(t))

    def find_cycle(self, succ, left):
        """One cycle among the unscheduled nodes, as the zones of its cross edges."""
        # walk backwards along predecessors inside `left` until a node repeats
        pred_in = defaultdict(list)
        for u in left:
            for w in succ[u]:
                if w in left:
                    pred_in[w].append(u)
        u = next(iter(left))
        seen = {}
        path = []
        while u not in seen:
            seen[u] = len(path)
            path.append(u)
            u = pred_in[u][0]
        cyc = path[seen[u]:][::-1]
        zones = []
        for a, b in zip(cyc, cyc[1:] + cyc[:1]):
            if a[0] != b[0]:  # a cross edge: b is an enter event
                zones.append(self.events[b[0]][b[1]][2])
        return zones

    def goal_times(self, t):
        out = []
        for r, evs in enumerate(self.events):
            if evs:
                out.append(t[(r, len(evs) - 1)] + (self.lengths[r] - evs[-1][0]) / self.v)
            else:
                out.append(self.lengths[r] / self.v)
        return out

    def waits(self, t):
        """Per robot: list of (arc, t_arrive, t_leave) where it stands still."""
        out = []
        for r, evs in enumerate(self.events):
            w, prev_s, prev_t = [], 0.0, 0.0
            for i, (s, kind, k) in enumerate(evs):
                arrive = prev_t + (s - prev_s) / self.v
                if t[(r, i)] > arrive + 1e-9:
                    w.append((s, arrive, t[(r, i)]))
                prev_s, prev_t = s, t[(r, i)]
            out.append(w)
        return out


def position(path, arcs, s):
    s = min(max(s, 0.0), arcs[-1])
    i = int(np.searchsorted(arcs, s, side="right")) - 1
    i = min(max(i, 0), len(arcs) - 2)
    seg = arcs[i + 1] - arcs[i]
    f = 0.0 if seg <= 0 else (s - arcs[i]) / seg
    return path[i] + f * (path[i + 1] - path[i])


def simulate(plan, waits, goal, dt):
    """Independent check (B3): positions of all robots every dt seconds from the timed plan, minimum
    distance between any two robots. Uses only the paths and the waits, not the zones."""
    n = len(plan.paths)
    # arc length of robot r at time t: v_max except during its waits
    def arc_at(r, tt):
        s, clock = 0.0, 0.0
        for (ws, a, b) in waits[r]:
            if tt <= a:
                return min(s + (tt - clock) * plan.v, plan.lengths[r])
            s = ws
            if tt <= b:
                return s
            clock = b
        return min(s + (tt - clock) * plan.v, plan.lengths[r])

    T = max(goal) if goal else 0.0
    best = math.inf
    who = None
    steps = int(math.ceil(T / dt)) + 1
    for k in range(steps + 1):
        tt = min(k * dt, T)
        pos = np.array([position(plan.paths[r][0], plan.paths[r][1], arc_at(r, tt)) for r in range(n)])
        d = np.linalg.norm(pos[:, None, :] - pos[None, :, :], axis=2)
        np.fill_diagonal(d, np.inf)
        m = d.min()
        if m < best:
            best = m
            i, j = np.unravel_index(np.argmin(d), d.shape)
            who = (int(i), int(j), round(tt, 3))
    return best, who


def sum_of_goal_times(plan, t):
    return sum(plan.goal_times(t))


def repair_flip(plan, orders, max_tries, rng):
    """B2, first stage: swap the order at zones of the cycle found, until there is no cycle.
    Each round tries every free zone of the current cycle; if one swap removes every cycle, the
    one with the lowest sum of goal times is kept. Otherwise a random swap among them is kept
    (never undoing the previous one) and the search goes on from the next cycle.
    Returns (orders, times, tries) or (orders, None, tries) when the budget runs out."""
    free = [forced_order(z) is None for z in plan.zones]
    orders = list(orders)
    tries, last = 0, None
    t, cycle = plan.schedule(orders)
    while cycle is not None and tries < max_tries:
        cand = [k for k in dict.fromkeys(cycle) if free[k] and k != last]
        if not cand:
            break
        best = None
        for k in cand:
            tries += 1
            trial = list(orders)
            z = plan.zones[k]
            trial[k] = z["b"] if trial[k] == z["a"] else z["a"]
            tt, cyc = plan.schedule(trial)
            if cyc is None:
                cost = sum_of_goal_times(plan, tt)
                if best is None or cost < best[0]:
                    best = (cost, trial, tt)
            if tries >= max_tries:
                break
        if best is not None:
            return best[1], best[2], tries
        k = cand[rng.integers(len(cand))]
        z = plan.zones[k]
        orders[k] = z["b"] if orders[k] == z["a"] else z["a"]
        last = k
        t, cycle = plan.schedule(orders)
    return orders, t, tries


def coordinate(run, eps, v_max, dt, check, repair="flip", max_tries=200, seed=0):
    plan = Plan(run, eps, v_max)
    orders, bad = default_orders(plan.zones)
    t, cycle = plan.schedule(orders)
    out = {"scenario": run["scenario"], "trial": run["trial"], "method": run["method"], "kind": run["kind"],
           "N": run["N"], "n_zones": len(plan.zones), "endpoint_conflicts": bad,
           "deadlock": cycle is not None, "cycle_zones": len(cycle) if cycle else 0,
           "repair_tries": 0, "flipped": 0}
    if cycle is not None and repair == "flip" and bad == 0:
        rng = np.random.default_rng(seed + 7919 * run["scenario"])
        new, t, tries = repair_flip(plan, orders, max_tries, rng)
        out["repair_tries"] = tries
        if t is not None:
            out["flipped"] = sum(a != b for a, b in zip(orders, new))
            orders, cycle = new, None
    out["planned"] = cycle is None and bad == 0
    free = [r["length"] / v_max for r in run["robots"]] if run["robots"] else []
    if out["planned"]:
        goal = plan.goal_times(t)
        w = plan.waits(t)
        out.update(makespan=max(goal), sum_of_costs=sum(goal), total_wait=sum(b - a for ws in w for (_, a, b) in ws),
                   n_waits=sum(len(ws) for ws in w), makespan_free=max(free), sum_free=sum(free))
        if check:
            m, who = simulate(plan, w, goal, dt)
            out.update(min_sep=m, min_sep_at=who)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("results", nargs="+", help="result JSON files of run_multi_experiments.py")
    p.add_argument("--methods", default="fconnect+reserve,fconnect+aware")
    p.add_argument("--eps", type=float, default=0.2, help="widening of each zone interval, m")
    p.add_argument("--v-max", type=float, default=1.0)
    p.add_argument("--dt", type=float, default=0.05, help="time step of the independent check, s")
    p.add_argument("--check", action="store_true", help="run the independent simulation check")
    p.add_argument("--repair", choices=["none", "flip"], default="flip", help="B2: how to break a deadlock")
    p.add_argument("--max-tries", type=int, default=200, help="B2: schedules tried per run at most")
    p.add_argument("--out", help="JSON lines output")
    a = p.parse_args()
    methods = set(a.methods.split(","))
    fo = open(a.out, "w") if a.out else None
    for f in a.results:
        data = json.load(open(f))
        for run in data["runs"]:
            if run["method"] not in methods or not run["success"]:
                continue
            res = coordinate(run, a.eps, a.v_max, a.dt, a.check, a.repair, a.max_tries)
            res["map"] = data.get("map", os.path.basename(f))
            line = json.dumps(res)
            if fo:
                fo.write(line + "\n")
            else:
                print(line)
    if fo:
        fo.close()


if __name__ == "__main__":
    main()
