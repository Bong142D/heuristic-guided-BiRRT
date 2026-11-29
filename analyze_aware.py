#!/usr/bin/env python3
"""I1 (planner aware of earlier paths): paired tables of fconnect+aware (M5) against fconnect+reserve (M3).

Both methods run in the same launch on the same scenarios and seeds, alternating scenario by scenario, so
the ratios compare the same scenarios under the same machine speed. Ratio = sum(M5) / sum(M3) over the
scenarios both solved; 95% CI by bootstrap over scenarios.

  python3 analyze_aware.py ~/rrt_results/multi/i1_rq3/results --out docs/data/i1
"""
import argparse
import collections
import json
import os

import numpy as np

BASE, AWARE = "fconnect+reserve", "fconnect+aware"
FIELDS = [("Độ dài", "total_length"), ("Số vùng", "n_zones"), ("Cặp xung đột", "conflict_pairs"),
          ("Độ dài vùng", "zone_length"), ("Vùng đối đầu", "head_on_zones"), ("Thời gian lập", "search_time"),
          ("Vòng lặp", "iterations")]


def ratio_ci(pairs, key, rng, n):
    a = np.array([[q[1][key], q[0][key]] for q in pairs], dtype=float)
    if len(a) == 0 or a[:, 1].sum() == 0:
        return float("nan"), float("nan"), float("nan")
    b = a[rng.integers(0, len(a), (n, len(a)))].sum(axis=1)
    lo, hi = np.percentile(b[:, 0] / np.maximum(b[:, 1], 1e-12), [2.5, 97.5])
    return a[:, 0].sum() / a[:, 1].sum(), lo, hi


def slim(r):
    out = {k: r.get(k) for k in ("scenario", "kind", "N", "method", "success", "fail_class", "total_length", "n_zones",
                                  "conflict_pairs", "zone_length", "head_on_zones", "overlap_fraction", "search_time",
                                  "iterations")}
    out["calls"] = [(x["time"], x["iterations"]) for x in r["robots"] if x["success"]]
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("results", help="results folder of a run with fconnect+reserve and fconnect+aware")
    p.add_argument("--out", required=True)
    p.add_argument("--bootstrap", type=int, default=2000)
    p.add_argument("--seed", type=int, default=20261129)
    args = p.parse_args()
    rng = np.random.default_rng(args.seed)

    pairs, counts, meta = [], collections.Counter(), {}
    for env in sorted(os.listdir(args.results)):
        folder = os.path.join(args.results, env)
        if not os.path.isdir(folder) or env.startswith("_"):
            continue
        for name in sorted(os.listdir(folder)):
            if not name.endswith("_result.json"):
                continue
            doc = json.load(open(os.path.join(folder, name)))
            for k in ("soft_cost", "soft_push", "soft_radius", "soft_push_safe", "order", "shortcut"):
                meta[k] = doc.get(k)
            by = collections.defaultdict(dict)
            for r in doc["runs"]:
                by[(r["scenario"], r["trial"])][r["method"]] = slim(r)
            del doc
            for (sc, _), m in by.items():
                if BASE not in m or AWARE not in m:
                    continue
                b, a = m[BASE], m[AWARE]
                counts[("runs", env)] += 1
                counts[("base_ok", env)] += b["success"]
                counts[("aware_ok", env)] += a["success"]
                if b["success"] and a["success"]:
                    pairs.append((b, a, env))
                for x, lab in ((b, "base"), (a, "aware")):
                    if not x["success"]:
                        counts[(lab + "_fail", x["fail_class"])] += 1

    envs = sorted({e for (_, e) in counts if isinstance(e, str) and (("runs", e) in counts)})
    out = []
    w = out.append
    w("# I1: planner biết đường của robot khác (M5) so với M3\n")
    w("Cấu hình: soft_cost {soft_cost}, soft_push {soft_push}, soft_radius {soft_radius}, soft_push_safe {soft_push_safe}, "
      "thứ tự {order}, rút gọn {shortcut}.\n".format(**meta))
    w("Tỉ số = tổng M5 / tổng M3 trên các kịch bản cả hai thành công; CI 95% bootstrap {} lần theo kịch bản, seed {}.\n".format(args.bootstrap, args.seed))
    tot = {k: sum(counts[(k, e)] for e in envs) for k in ("runs", "base_ok", "aware_ok")}
    w("Kịch bản: {runs}. Thành công M3: {base_ok}, M5: {aware_ok}. Cả hai: {both}.\n".format(both=len(pairs), **tot))
    fails = {lab: {k[1]: v for k, v in counts.items() if k[0] == lab + "_fail"} for lab in ("base", "aware")}
    w("Thất bại M3: {}; M5: {}.\n".format(fails["base"] or "không", fails["aware"] or "không"))

    summary = {"config": meta, "counts": tot, "fails": fails, "overall": {}, "by_env": {}, "by_n": {}, "by_kind": {}}
    w("| " + " | ".join(f for f, _ in FIELDS) + " | Chồng chéo TB M3 → M5 | Không còn vùng M3 → M5 |")
    w("|" + "---|" * (len(FIELDS) + 2))
    cells = []
    for f, k in FIELDS:
        est = ratio_ci(pairs, k, rng, args.bootstrap)
        summary["overall"][k] = est
        cells.append("{:.3f} [{:.3f}; {:.3f}]".format(*est))
    ov = (float(np.mean([q[0]["overlap_fraction"] for q in pairs])), float(np.mean([q[1]["overlap_fraction"] for q in pairs])))
    free = (sum(q[0]["n_zones"] == 0 for q in pairs), sum(q[1]["n_zones"] == 0 for q in pairs))
    summary["overall"]["overlap_mean"], summary["overall"]["zone_free"] = ov, free
    w("| " + " | ".join(cells) + " | {:.3f} → {:.3f} | {} → {} |\n".format(*ov, *free))

    # cost per iteration over the planner calls both made successfully, robot by robot
    tb = ta = ib = ia = 0.0
    for b, a, _ in pairs:
        for (t0, i0), (t1, i1) in zip(b["calls"], a["calls"]):
            tb += t0; ib += i0; ta += t1; ia += i1
    if ib and ia:
        per = (ta / ia) / (tb / ib)
        summary["overall"]["time_per_iteration"] = per
        w("Thời gian mỗi vòng lặp M5 / M3: {:.3f} (tra trường mềm và kiểm tra lực đẩy).\n".format(per))

    for title, key, sel in (("môi trường", "by_env", lambda q: q[2]), ("N", "by_n", lambda q: q[0]["N"]),
                            ("loại kịch bản", "by_kind", lambda q: q[0]["kind"])):
        groups = sorted({sel(q) for q in pairs})
        w("## Theo {}\n".format(title))
        w("| {} | Cặp | Độ dài | Số vùng | Cặp xung đột | Độ dài vùng | Thời gian | Chồng chéo TB M3 → M5 |".format(title.capitalize()))
        w("|---|---|---|---|---|---|---|---|")
        for g in groups:
            rs = [q for q in pairs if sel(q) == g]
            vals = [ratio_ci(rs, k, rng, args.bootstrap // 4) for k in ("total_length", "n_zones", "conflict_pairs", "zone_length", "search_time")]
            o = (float(np.mean([q[0]["overlap_fraction"] for q in rs])), float(np.mean([q[1]["overlap_fraction"] for q in rs])))
            summary[key][str(g)] = {"pairs": len(rs), "ratios": dict(zip(("total_length", "n_zones", "conflict_pairs", "zone_length", "search_time"), vals)), "overlap_mean": o}
            w("| {} | {} | {} | {:.3f} → {:.3f} |".format(g, len(rs), " | ".join("{:.3f} [{:.2f}; {:.2f}]".format(*v) for v in vals), *o))
        w("")
        if key == "by_env":
            w("Thành công theo môi trường (M3 / M5 / số kịch bản): " + ", ".join(
                "{} {}/{}/{}".format(e, counts[("base_ok", e)], counts[("aware_ok", e)], counts[("runs", e)]) for e in envs) + ".\n")

    os.makedirs(args.out, exist_ok=True)
    open(os.path.join(args.out, "tables.md"), "w").write("\n".join(out) + "\n")
    json.dump(summary, open(os.path.join(args.out, "summary.json"), "w"), indent=1, ensure_ascii=False)
    print("\n".join(out))


if __name__ == "__main__":
    main()
