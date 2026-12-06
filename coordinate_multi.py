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

    def travel(self, r, s0, s1, delays):
        """Time to go from arc s0 to arc s1 at v_max, plus robot r's stop if it lies in [s0, s1)."""
        dt = (s1 - s0) / self.v
        if delays is not None and delays[r] is not None:
            sd, d = delays[r]
            if s0 <= sd < s1:  # stops are drawn with arc < path length
                dt += d
        return dt

    def schedule(self, orders, delays=None):
        """Earliest times of all events, as an execution that follows the order (each robot enters a
        zone only once the robot before it has left). delays: per robot None or (arc, seconds), a stop
        the robot makes at that arc, unknown to the plan. Returns (times, None) or (None, cycle),
        cycle as a list of zone indices."""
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
            tt = prev_t + self.travel(r, prev_s, s, delays)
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


    def profiles(self, t, delays=None):
        """Motion of every robot as breakpoints (times, arcs), piecewise linear: v_max between
        breakpoints that differ in arc, standing still between breakpoints of the same arc."""
        out = []
        for r, evs in enumerate(self.events):
            T, S = [0.0], [0.0]
            prev_s, prev_t = 0.0, 0.0
            stops = [(e[0], t[(r, i)]) for i, e in enumerate(evs)] + [(self.lengths[r], None)]
            for s, leave in stops:
                if delays is not None and delays[r] is not None:
                    sd, d = delays[r]
                    if prev_s <= sd < s:
                        td = prev_t + (sd - prev_s) / self.v
                        T += [td, td + d]
                        S += [sd, sd]
                        prev_s, prev_t = sd, td + d
                arrive = prev_t + (s - prev_s) / self.v
                T.append(arrive)
                S.append(s)
                if leave is not None and leave > arrive + 1e-9:
                    T.append(leave)
                    S.append(s)
                prev_s, prev_t = s, (arrive if leave is None else max(leave, arrive))
            out.append((np.array(T), np.array(S)))
        return out


def shift_profile(T, S, sd, d):
    """Time-based execution: the robot follows its own timetable; a stop of d seconds at arc sd
    pushes every later point of its timetable back by d. It does not look at the other robots."""
    k = int(np.searchsorted(S, sd, side="left"))  # first breakpoint with arc >= sd
    if k == 0:
        td = T[0]
    else:
        ds = S[k] - S[k - 1]
        td = T[k - 1] + (0.0 if ds <= 0 else (sd - S[k - 1]) / ds * (T[k] - T[k - 1]))
    T2 = np.concatenate([T[:k], [td, td + d], T[k:] + d])
    S2 = np.concatenate([S[:k], [sd, sd], S[k:]])
    return T2, S2


def min_separation(plan, profiles, dt):
    """Independent check (B3): positions of all robots every dt seconds, smallest distance between
    two robots and when. Uses only the paths and the motions, not the zones. A robot stays at its
    goal after arriving."""
    end = max(T[-1] for T, _ in profiles)
    grid = np.arange(0.0, end + dt, dt)
    P = []
    for r, (T, S) in enumerate(profiles):
        s = np.interp(grid, T, S)
        path, arcs = plan.paths[r]
        P.append(np.stack([np.interp(s, arcs, path[:, 0]), np.interp(s, arcs, path[:, 1])], axis=1))
    P = np.array(P)
    best, who = math.inf, None
    for i in range(len(P) - 1):
        d = np.linalg.norm(P[i + 1:] - P[i], axis=2)
        j, k = np.unravel_index(np.argmin(d), d.shape)
        if d[j, k] < best:
            best, who = float(d[j, k]), (i, int(i + 1 + j), round(float(grid[k]), 2))
    return best, who


def goal_times(profiles):
    return [float(T[-1]) for T, _ in profiles]


def repair_flip(plan, orders, max_tries, rng):
    """B2, first stage: swap the order at zones of the cycle found, until there is no cycle.
    Each round tries every free zone of the current cycle; if one swap removes every cycle, the
    one with the lowest sum of goal times is kept. Otherwise a random swap among them is kept
    (never undoing the previous one) and the search goes on from the next cycle.
    Returns (orders, times, tries); times is None when the budget runs out."""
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
                cost = sum(goal_times(plan.profiles(tt)))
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


def priority_orders(plan, rank):
    """Every free zone goes to the robot with the better rank (lower number); endpoint rules stay."""
    out = []
    for z in plan.zones:
        f = forced_order(z)
        if f is None or f == "conflict":
            f = z["a"] if rank[z["a"]] < rank[z["b"]] else z["b"]
        out.append(f)
    return out


def repair_priority(plan, rng, n_random=6):
    """B2, second stage: one priority order of the robots for all zones. Without endpoint rules
    this never deadlocks: the robot with the best rank never waits, so it reaches its goal; then
    the next one only waits for robots that do, and so on. Tries a few priority orders (planning
    order, its reverse, longest path first, shortest first, and random ones), keeps the cheapest.
    Returns (orders, times) or (None, None)."""
    n = len(plan.paths)
    L = plan.lengths
    ranks = [list(range(n)), list(range(n))[::-1],
             list(np.argsort(np.argsort([-x for x in L]))), list(np.argsort(np.argsort(L)))]
    ranks += [list(rng.permutation(n)) for _ in range(n_random)]
    best = (None, None, math.inf)
    for rank in ranks:
        orders = priority_orders(plan, rank)
        t, cyc = plan.schedule(orders)
        if cyc is None:
            cost = sum(goal_times(plan.profiles(t)))
            if cost < best[2]:
                best = (orders, t, cost)
    return best[0], best[1]


def plan_cost(plan, t, objective):
    """Sum of goal times (objective 'sum') or makespan ('makespan') of a schedule without delays."""
    g = []
    for r, evs in enumerate(plan.events):
        if evs:
            g.append(t[(r, len(evs) - 1)] + (plan.lengths[r] - evs[-1][0]) / plan.v)
        else:
            g.append(plan.lengths[r] / plan.v)
    return max(g) if objective == "makespan" else sum(g)


def zone_waits(plan, orders, t):
    """Per zone: how long the robot going second stood at the zone edge in schedule t."""
    out = []
    for k, z in enumerate(plan.zones):
        second = z["b"] if orders[k] == z["a"] else z["a"]
        i = plan.node[(second, ENTER, k)]
        s = plan.events[second][i][0]
        prev_s, prev_t = (0.0, 0.0) if i == 0 else (plan.events[second][i - 1][0], t[(second, i - 1)])
        out.append(t[(second, i)] - (prev_t + (s - prev_s) / plan.v))
    return out


def improve_local(plan, orders, t, objective="sum", max_evals=300):
    """Better order through the zones by local search (hill climbing), starting from a deadlock-free
    order. Moves, tried only where somebody actually waits (elsewhere a swap cannot help):
      - swap the order at one zone whose second robot waited;
      - for the two robots of such a zone, let the one that waited go first at every zone they share.
    Each round evaluates all moves, keeps the best one that lowers the cost and leaves no cycle, and
    stops when none does or after max_evals schedules. Endpoint rules are never changed.
    Returns (orders, times, evals, rounds)."""
    free = [forced_order(z) is None for z in plan.zones]
    by_pair = defaultdict(list)
    for k, z in enumerate(plan.zones):
        if free[k]:
            by_pair[(z["a"], z["b"])].append(k)
    cost = plan_cost(plan, t, objective)
    evals = rounds = 0
    while evals < max_evals:
        w = zone_waits(plan, orders, t)
        waited = sorted((k for k in range(len(plan.zones)) if free[k] and w[k] > 1e-6), key=lambda k: -w[k])
        moves, seen = [], set()
        for k in waited:
            z = plan.zones[k]
            waiter = z["b"] if orders[k] == z["a"] else z["a"]
            moves.append({k: waiter})
            pair = (z["a"], z["b"], waiter)
            if pair not in seen:
                seen.add(pair)
                m = {j: waiter for j in by_pair[(z["a"], z["b"])] if orders[j] != waiter}
                if len(m) > 1:
                    moves.append(m)
        best = None
        for m in moves:
            if evals >= max_evals:
                break
            trial = list(orders)
            for j, r in m.items():
                trial[j] = r
            evals += 1
            tt, cyc = plan.schedule(trial)
            if cyc is None:
                c = plan_cost(plan, tt, objective)
                if c < cost - 1e-6 and (best is None or c < best[0]):
                    best = (c, trial, tt)
        if best is None:
            break
        cost, orders, t = best
        rounds += 1
    return orders, t, evals, rounds


def draw_delays(plan, rng, p, dmax):
    """Each robot, with probability p, stops once for U(0, dmax) s at a uniform point of its path."""
    out = []
    for L in plan.lengths:
        if rng.random() < p and L > 0:
            out.append((float(rng.uniform(0.0, L)), float(rng.uniform(0.0, dmax))))
        else:
            out.append(None)
    return out


def coordinate(run, a):
    """Phase 2 on one run. a: the parsed command line options."""
    plan = Plan(run, a.eps, a.v_max)
    orders, bad = default_orders(plan.zones)
    t, cycle = plan.schedule(orders)
    out = {"scenario": run["scenario"], "trial": run["trial"], "method": run["method"], "kind": run["kind"],
           "N": run["N"], "n_zones": len(plan.zones), "endpoint_conflicts": bad,
           "deadlock": cycle is not None, "cycle_zones": len(cycle) if cycle else 0,
           "repair": "", "repair_tries": 0, "flipped": 0}
    rng = np.random.default_rng(a.seed + 7919 * run["scenario"] + 104729 * run["trial"])
    if cycle is not None and bad == 0 and a.repair != "none":
        new, t2, tries = repair_flip(plan, orders, a.max_tries, rng)
        out["repair_tries"] = tries
        if t2 is not None:
            out["repair"] = "flip"
        elif a.repair == "flip+priority":
            new, t2 = repair_priority(plan, rng)
            if t2 is not None:
                out["repair"] = "priority"
        if t2 is not None:
            out["flipped"] = sum(x != y for x, y in zip(orders, new))
            orders, t, cycle = new, t2, None
    out["planned"] = cycle is None and bad == 0
    free = [L / a.v_max for L in plan.lengths]
    out.update(makespan_free=max(free), sum_free=sum(free))
    if not out["planned"]:
        return out
    if a.improve == "local":
        g0 = goal_times(plan.profiles(t))
        out.update(base_makespan=max(g0), base_sum=sum(g0), base_wait=sum(g0) - sum(free))
        new, t, evals, rounds = improve_local(plan, orders, t, a.objective, a.max_evals)
        out.update(improve_evals=evals, improve_rounds=rounds, improve_changed=sum(x != y for x, y in zip(orders, new)))
        orders = new
    prof = plan.profiles(t)
    goal = goal_times(prof)
    out.update(makespan=max(goal), sum_of_costs=sum(goal), total_wait=sum(goal) - sum(free))
    if a.check:
        m, who = min_separation(plan, prof, a.dt)
        out.update(min_sep=m, min_sep_at=who)
        # no coordination: everybody leaves at once and never waits
        none = [(np.array([0.0, L / a.v_max]), np.array([0.0, L])) for L in plan.lengths]
        out["min_sep_uncoordinated"] = min_separation(plan, none, a.dt)[0]
    if a.delay_p > 0:
        delays = draw_delays(plan, rng, a.delay_p, a.delay_max)
        out["delayed_robots"] = sum(d is not None for d in delays)
        out["delay_total"] = sum(d[1] for d in delays if d is not None)
        # order-based: the same orders, times follow from the actual motion
        td, _ = plan.schedule(orders, delays)
        pd = plan.profiles(td, delays)
        g = goal_times(pd)
        out.update(order_makespan=max(g), order_sum=sum(g), order_min_sep=min_separation(plan, pd, a.dt)[0])
        # time-based: each robot keeps its own timetable, shifted by its own stop
        pt = [shift_profile(T, S, *d) if d is not None else (T, S) for (T, S), d in zip(prof, delays)]
        g = goal_times(pt)
        out.update(time_makespan=max(g), time_sum=sum(g), time_min_sep=min_separation(plan, pt, a.dt)[0])
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("results", nargs="+", help="result JSON files of run_multi_experiments.py")
    p.add_argument("--methods", default="fconnect+reserve,fconnect+aware")
    p.add_argument("--eps", type=float, default=0.2, help="widening of each zone interval, m")
    p.add_argument("--v-max", type=float, default=1.0)
    p.add_argument("--dt", type=float, default=0.05, help="time step of the independent check, s")
    p.add_argument("--check", action="store_true", help="run the independent simulation check")
    p.add_argument("--repair", choices=["none", "flip", "flip+priority"], default="flip+priority",
                   help="B2: how to break a deadlock")
    p.add_argument("--max-tries", type=int, default=200, help="B2: schedules tried per run at most (flip)")
    p.add_argument("--delay-p", type=float, default=0.0, help="B3: chance that a robot stops once (0: no delays)")
    p.add_argument("--delay-max", type=float, default=20.0, help="B3: longest stop, s")
    p.add_argument("--improve", choices=["none", "local"], default="none",
                   help="better order than 'first to arrive goes first': local search (off by default)")
    p.add_argument("--objective", choices=["sum", "makespan"], default="sum", help="what --improve lowers")
    p.add_argument("--max-evals", type=int, default=300, help="--improve: schedules tried per run at most")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", help="JSON lines output")
    a = p.parse_args()
    methods = set(a.methods.split(","))
    fo = open(a.out, "w") if a.out else None
    for f in a.results:
        data = json.load(open(f))
        for run in data["runs"]:
            if run["method"] not in methods or not run["success"]:
                continue
            res = coordinate(run, a)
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
