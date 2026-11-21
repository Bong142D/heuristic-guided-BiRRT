#!/usr/bin/env python3
"""I3 (path shortcut): paired before/after tables from a run made with --shortcut.

Every successful run of an independent or reserve method holds both the planner path (the *_raw fields)
and the shortened one, so the ratios compare the same paths. With --baseline (a run without shortcut on
the same scenarios and seed), it also checks that the planner gave the same paths, and compares the
planner speed of the two runs on the calls with the same iteration count.

  python3 analyze_shortcut.py ~/rrt_results/multi/i3/results --baseline ~/rrt_results/multi/full/analysis/results --out docs/data/i3
"""
import argparse
import collections
import gc
import json
import os

import numpy as np

CODE = {"connect+independent": "M0", "fconnect+independent": "M1", "connect+reserve": "M2", "fconnect+reserve": "M3"}
# ratio fields: (shortened, raw)
FIELDS = [("length", "total_length", "total_length_raw"), ("turn", "turn_total", "turn_total_raw"),
          ("zones", "n_zones", "n_zones_raw"), ("pairs", "conflict_pairs", "conflict_pairs_raw"),
          ("zone_length", "zone_length", "zone_length_raw"), ("head_on", "head_on_zones", "head_on_zones_raw")]


def load(path, keep_robots):
    runs = json.load(open(path))["runs"]
    for r in runs:
        r.pop("zones", None)
        if not keep_robots:
            r.pop("robots", None)
    return runs


def ratio_ci(rows, num, den, rng, n):
    """Ratio of sums, CI by bootstrap over scenarios (env, map, scenario)."""
    g = collections.defaultdict(lambda: [0.0, 0.0])
    for r in rows:
        k = (r["env"], r["map"], r["scenario"])
        g[k][0] += r[num]
        g[k][1] += r[den]
    a = np.array(list(g.values()))
    if len(a) == 0 or a[:, 1].sum() == 0:
        return float("nan"), float("nan"), float("nan")
    b = a[rng.integers(0, len(a), (n, len(a)))].sum(axis=1)
    lo, hi = np.percentile(b[:, 0] / b[:, 1], [2.5, 97.5])
    return a[:, 0].sum() / a[:, 1].sum(), lo, hi


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("results", help="results folder of the --shortcut run")
    p.add_argument("--baseline", help="results folder of the same scenarios without shortcut")
    p.add_argument("--out", required=True)
    p.add_argument("--bootstrap", type=int, default=2000)
    p.add_argument("--seed", type=int, default=20261122)
    args = p.parse_args()
    rng = np.random.default_rng(args.seed)

    rows, speed, runs_total = [], [], collections.Counter()
    for env in sorted(os.listdir(args.results)):
        folder = os.path.join(args.results, env)
        for name in sorted(os.listdir(folder)):
            if not name.endswith("_result.json"):
                continue
            mp = name[: -len("_result.json")]
            runs = [r for r in load(os.path.join(folder, name), True) if r["method"] in CODE]
            base = None
            if args.baseline:
                bp = os.path.join(args.baseline, env, name)
                base = {(r["scenario"], r["trial"], r["method"]): r for r in load(bp, True)} if os.path.exists(bp) else None
            sp = collections.Counter()
            for r in runs:
                runs_total[(r["method"], "runs")] += 1
                runs_total[(r["method"], "success")] += r["success"]
                if base is not None:
                    b = base[(r["scenario"], r["trial"], r["method"])]
                    runs_total[(r["method"], "baseline_success")] += b["success"]
                    for x, y in zip(r["robots"], b["robots"]):
                        if x["iterations"] == y["iterations"] and x["iterations"] > 0:
                            sp["calls"] += 1
                            sp["time"] += x["time"]
                            sp["base_time"] += y["time"]
                    if r["success"] and b["success"]:
                        sp["both"] += 1
                        sp["same_raw"] += abs(r["total_length_raw"] - b["total_length"]) < 1e-6
                if not r["success"]:
                    continue
                row = {"env": env, "map": mp, "scenario": r["scenario"], "method": r["method"], "N": r["N"],
                       "kind": r["kind"], "overlap": r["overlap_fraction"], "overlap_raw": r["overlap_fraction_raw"],
                       "shortcut_ms": 1e3 * r["shortcut_time"],
                       "vertices": sum(x.get("vertices", 0) for x in r["robots"]),
                       "vertices_raw": sum(x.get("vertices_raw", 0) for x in r["robots"])}
                for _, a, b_ in FIELDS:
                    row[a], row[b_] = r[a], r[b_]
                rows.append(row)
            if base is not None:
                speed.append({"env": env, "map": mp, **sp})
            runs = base = None
            gc.collect()

    os.makedirs(args.out, exist_ok=True)
    out = []
    w = out.append
    w("# I3: rút gọn đường, so trước/sau trên cùng đường\n")
    w("Tỉ số = tổng sau rút gọn / tổng trước, trên các lần chạy thành công; CI 95% bootstrap {} lần theo kịch bản, seed {}.\n".format(args.bootstrap, args.seed))
    w("| Mã | Lần chạy | Độ dài | Góc quay | Số vùng | Cặp xung đột | Độ dài vùng | Vùng đối đầu | Chồng chéo TB trước → sau | Đỉnh trước → sau |")
    w("|---|---|---|---|---|---|---|---|---|---|")
    summary = {"methods": {}, "by_env": {}, "by_n": {}, "speed": speed, "counts": {}}
    for m, c in CODE.items():
        rs = [r for r in rows if r["method"] == m]
        cells, js = [], {"runs": len(rs)}
        for key, a, b_ in FIELDS:
            est, lo, hi = ratio_ci(rs, a, b_, rng, args.bootstrap)
            cells.append("{:.3f} [{:.3f}; {:.3f}]".format(est, lo, hi))
            js[key] = [est, lo, hi]
        js["overlap_mean"] = [float(np.mean([r["overlap_raw"] for r in rs])), float(np.mean([r["overlap"] for r in rs]))]
        js["vertices"] = [sum(r["vertices_raw"] for r in rs), sum(r["vertices"] for r in rs)]
        summary["methods"][c] = js
        w("| {} | {} | {} | {:.3f} → {:.3f} | {} → {} |".format(c, len(rs), " | ".join(cells), *js["overlap_mean"], *js["vertices"]))
    ms = np.array([r["shortcut_ms"] for r in rows])
    summary["shortcut_ms"] = {"median": float(np.median(ms)), "p99": float(np.percentile(ms, 99)), "max": float(ms.max())}
    w("\nThời gian rút gọn mỗi lần chạy (mọi robot): trung vị {median:.2f} ms, p99 {p99:.2f} ms, lớn nhất {max:.1f} ms.\n".format(**summary["shortcut_ms"]))

    m3 = [r for r in rows if r["method"] == "fconnect+reserve"]
    for title, key, groups in (("môi trường", "env", sorted({r["env"] for r in m3})), ("N", "N", sorted({r["N"] for r in m3}))):
        w("## M3 theo {}\n".format(title))
        w("| {} | Lần chạy | Độ dài | Số vùng | Độ dài vùng | Chồng chéo TB trước → sau | Ca chồng chéo tăng |".format(title.capitalize()))
        w("|---|---|---|---|---|---|---|")
        for gval in groups:
            rs = [r for r in m3 if r[key] == gval]
            vals = [ratio_ci(rs, a, b_, rng, args.bootstrap // 4)[0] for _, a, b_ in (FIELDS[0], FIELDS[2], FIELDS[4])]
            o = (float(np.mean([r["overlap_raw"] for r in rs])), float(np.mean([r["overlap"] for r in rs])))
            up = sum(r["overlap"] > r["overlap_raw"] + 1e-9 for r in rs)
            summary["by_env" if key == "env" else "by_n"][str(gval)] = {"runs": len(rs), "length": vals[0], "zones": vals[1], "zone_length": vals[2], "overlap_mean": o, "overlap_up": up}
            w("| {} | {} | {:.3f} | {:.3f} | {:.3f} | {:.3f} → {:.3f} | {} |".format(gval, len(rs), *vals, *o, up))
        w("")
    up_z = sum(r["n_zones"] > r["n_zones_raw"] for r in m3)
    w("M3: số vùng tăng ở {} / {} lần chạy; chồng chéo tăng ở {} lần.\n".format(up_z, len(m3), sum(r["overlap"] > r["overlap_raw"] + 1e-9 for r in m3)))

    for m in CODE:
        summary["counts"][CODE[m]] = {k: runs_total[(m, k)] for k in ("runs", "success", "baseline_success")}
    if speed:
        w("## Tốc độ planner so với lượt không rút gọn\n")
        w("Chỉ so các lần gọi planner có cùng số vòng lặp ở hai lượt: cùng seed, cùng công việc, nên tỉ số là tốc độ máy. Planner giống nhau ở hai lượt.\n")
        w("| Môi trường | Map | Lần gọi | Thời gian lượt này / lượt gốc | Đường gốc trùng (cả hai thành công) |")
        w("|---|---|---|---|---|")
        for s in speed:
            w("| {} | {} | {} | {:.2f} | {}/{} |".format(s["env"], s["map"], s.get("calls", 0), s.get("time", 0) / max(s.get("base_time", 0), 1e-12), s.get("same_raw", 0), s.get("both", 0)))
        w("\n| Mã | Lần chạy | Thành công lượt này | Thành công lượt gốc |")
        w("|---|---|---|---|")
        for c, v in summary["counts"].items():
            w("| {} | {runs} | {success} | {baseline_success} |".format(c, **v))
    open(os.path.join(args.out, "tables.md"), "w").write("\n".join(out) + "\n")
    json.dump(summary, open(os.path.join(args.out, "summary.json"), "w"), indent=1, ensure_ascii=False)
    print("\n".join(out))


if __name__ == "__main__":
    main()
