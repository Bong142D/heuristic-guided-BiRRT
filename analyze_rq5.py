#!/usr/bin/env python3
"""RQ5 tables from the JSON lines of coordinate_multi.py: does a set of paths with less overlap
(M5 = fconnect+aware) give a better coordinated plan than M3 (fconnect+reserve)?

Paired: only scenarios where both methods found paths in phase 1 (and, for the plan metrics, both
got a plan in phase 2). Ratios are ratios of sums M5 / M3, with a 95% bootstrap CI over scenarios,
as in analyze_aware.py.
"""
import argparse
import glob
import json
import os
from collections import defaultdict

import numpy as np

B, A = "fconnect+reserve", "fconnect+aware"


def load(paths):
    rows = {}
    for f in paths:
        env = os.path.basename(f).rsplit("_map_", 1)[0]
        for line in open(f):
            r = json.loads(line)
            r["env"] = env
            rows[(r["map"], r["scenario"], r["trial"], r["method"])] = r
    pairs = []
    for (mp, sc, tr, m), r in rows.items():
        if m == B and (mp, sc, tr, A) in rows:
            pairs.append((r, rows[(mp, sc, tr, A)]))
    return pairs


def ratio_ci(b, a, rng, n=2000):
    b, a = np.asarray(b, float), np.asarray(a, float)
    if len(b) == 0 or b.sum() == 0:
        return float("nan"), float("nan"), float("nan")
    idx = rng.integers(0, len(b), size=(n, len(b)))
    rs = a[idx].sum(1) / np.maximum(b[idx].sum(1), 1e-12)
    return float(a.sum() / b.sum()), float(np.percentile(rs, 2.5)), float(np.percentile(rs, 97.5))


def fmt(r):
    return "%.3f [%.3f; %.3f]" % r


def block(pairs, rng):
    both = [(b, a) for b, a in pairs if b["planned"] and a["planned"]]
    s = {"pairs": len(pairs), "both_planned": len(both)}
    for k in ("deadlock", "planned"):
        s[k] = (sum(b[k] for b, _ in pairs), sum(a[k] for _, a in pairs))
    s["repair_priority"] = (sum(b["repair"] == "priority" for b, _ in pairs), sum(a["repair"] == "priority" for _, a in pairs))
    for k in ("total_wait", "makespan", "sum_of_costs", "sum_free"):
        s[k] = ratio_ci([b[k] for b, _ in both], [a[k] for _, a in both], rng)
    s["wait_share"] = (sum(b["total_wait"] for b, _ in both) / max(1e-9, sum(b["sum_of_costs"] for b, _ in both)),
                       sum(a["total_wait"] for _, a in both) / max(1e-9, sum(a["sum_of_costs"] for _, a in both)))
    s["makespan_over_free"] = (sum(b["makespan"] for b, _ in both) / max(1e-9, sum(b["makespan_free"] for b, _ in both)),
                               sum(a["makespan"] for _, a in both) / max(1e-9, sum(a["makespan_free"] for _, a in both)))
    if both and "order_min_sep" in both[0][0]:
        for k in ("min_sep", "order_min_sep", "time_min_sep", "min_sep_uncoordinated"):
            s["collide_" + k] = (sum(b[k] < 0.5 for b, _ in both), sum(a[k] < 0.5 for _, a in both))
        s["min_sep_all"] = min(min(b["min_sep"], a["min_sep"], b["order_min_sep"], a["order_min_sep"]) for b, a in both)
        s["order_cost_delayed"] = ratio_ci([b["order_sum"] for b, _ in both], [a["order_sum"] for _, a in both], rng)
    return s


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("dir", help="folder with <env>_map_<m>.jsonl")
    p.add_argument("--out", required=True)
    a = p.parse_args()
    rng = np.random.default_rng(1)
    pairs = load(sorted(glob.glob(os.path.join(a.dir, "*.jsonl"))))
    os.makedirs(a.out, exist_ok=True)
    summary = {"all": block(pairs, rng)}
    by_n, by_env, by_map = defaultdict(list), defaultdict(list), defaultdict(list)
    for b, x in pairs:
        by_n[b["N"]].append((b, x))
        by_env[b["env"]].append((b, x))
        by_map[b["map"].split("/")[-1]].append((b, x))
    summary["by_N"] = {str(k): block(v, rng) for k, v in sorted(by_n.items())}
    summary["by_env"] = {k: block(v, rng) for k, v in sorted(by_env.items())}
    summary["by_map"] = {k: block(v, rng) for k, v in sorted(by_map.items())}
    json.dump(summary, open(os.path.join(a.out, "summary.json"), "w"), indent=1)

    L = ["# RQ5: phase 2 on M3 and M5 paths", "",
         "Paired scenarios (both methods found paths in phase 1). Ratios M5 / M3 of sums over scenarios where both got a plan, 95% bootstrap CI.", ""]

    def table(title, groups):
        L.extend(["## " + title, "",
                  "| | pairs | deadlock M3 / M5 | no plan M3 / M5 | total wait | makespan | sum of costs | wait share M3 / M5 | makespan / free M3 / M5 |",
                  "|---|---|---|---|---|---|---|---|---|"])
        for name, s in groups:
            L.append("| %s | %d | %d / %d | %d / %d | %s | %s | %s | %.3f / %.3f | %.3f / %.3f |" % (
                name, s["pairs"], s["deadlock"][0], s["deadlock"][1], s["pairs"] - s["planned"][0], s["pairs"] - s["planned"][1],
                fmt(s["total_wait"]), fmt(s["makespan"]), fmt(s["sum_of_costs"]),
                s["wait_share"][0], s["wait_share"][1], s["makespan_over_free"][0], s["makespan_over_free"][1]))
        L.append("")

    table("All", [("all", summary["all"])])
    table("By N", [("N = " + k, v) for k, v in summary["by_N"].items()])
    table("By map", list(summary["by_map"].items()))
    table("By environment", list(summary["by_env"].items()))
    s = summary["all"]
    if "collide_order_min_sep" in s:
        L.extend(["## Delays (each robot stops once with chance 0.5, for U(0, 20) s)", "",
                  "Scenarios with two robots closer than 2r = 0.5 m, M3 / M5, among %d pairs with a plan:" % s["both_planned"], "",
                  "| execution | M3 | M5 |", "|---|---|---|"])
        for k, name in (("min_sep", "plan, no delay"), ("order_min_sep", "by order, with delays"),
                        ("time_min_sep", "by timetable, with delays"), ("min_sep_uncoordinated", "no coordination, no delay")):
            L.append("| %s | %d | %d |" % (name, s["collide_" + k][0], s["collide_" + k][1]))
        L.extend(["", "Smallest distance, plan and by order: %.4f m." % s["min_sep_all"],
                  "Sum of costs by order with delays, M5 / M3: %s." % fmt(s["order_cost_delayed"]), ""])
        L.extend(["By N, by timetable with delays (M3 / M5): " + ", ".join(
            "N = %s: %d / %d" % (k, v["collide_time_min_sep"][0], v["collide_time_min_sep"][1]) for k, v in summary["by_N"].items()), ""])
    if pairs and "base_sum" in pairs[0][0]:
        # --improve local: each method against its own starting order ('first to arrive goes first' + repair)
        L.extend(["## Local search on the order (`--improve local`) against the starting order", "",
                  "Ratio improved / starting order, per method, sums over its scenarios with a plan, 95% bootstrap CI.", "",
                  "| | method | runs | sum of costs | makespan | total wait | changed any zone | hit the budget |",
                  "|---|---|---|---|---|---|---|---|"])
        imp = {}
        for name, sel in [("all", lambda r: True)] + [("N = %d" % n, (lambda n: lambda r: r["N"] == n)(n)) for n in (2, 4, 8, 16)]:
            for side, label in ((0, "M3"), (1, "M5")):
                rs = [p[side] for p in pairs if p[side]["planned"] and sel(p[side])]
                if not rs:
                    continue
                row = {k: ratio_ci([r["base_" + b] for r in rs], [r[k] for r in rs], rng)
                       for k, b in (("sum_of_costs", "sum"), ("makespan", "makespan"), ("total_wait", "wait"))}
                row["runs"] = len(rs)
                row["changed"] = sum(r["improve_changed"] > 0 for r in rs)
                row["capped"] = sum(r["improve_evals"] >= 300 for r in rs)
                imp["%s %s" % (name, label)] = row
                L.append("| %s | %s | %d | %s | %s | %s | %d | %d |" % (name, label, len(rs), fmt(row["sum_of_costs"]), fmt(row["makespan"]),
                                                                    fmt(row["total_wait"]), row["changed"], row["capped"]))
        summary["improve"] = imp
        json.dump(summary, open(os.path.join(a.out, "summary.json"), "w"), indent=1)
        L.append("")
    open(os.path.join(a.out, "tables.md"), "w").write("\n".join(L))
    print("\n".join(L[:20]))


if __name__ == "__main__":
    main()
