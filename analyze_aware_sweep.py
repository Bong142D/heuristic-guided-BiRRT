#!/usr/bin/env python3
"""I1 sweep table: every config against the reserve baseline of the same environment, paired by scenario.

Ratio = sum(aware) / sum(reserve) over the scenarios both solved; 95% bootstrap CI over scenarios.
Usage: python3 analyze_aware_sweep.py ~/rrt_results/multi/i1_sweep_safe
"""
import glob, json, os, random, sys

KEYS = ["total_length", "zone_length", "overlap_fraction", "n_zones", "conflict_pairs", "search_time"]


def load(path):
    d = json.load(open(path))
    if "runs" not in d:
        sys.exit("{}: no runs (keys {})".format(path, list(d)[:5]))
    return {r["scenario"]: r for r in d["runs"]}


def ratio_ci(pairs, key, boots=1000, rng=random.Random(1)):
    a = [p[0][key] for p in pairs]; b = [p[1][key] for p in pairs]
    if sum(a) == 0:
        return float("nan"), float("nan"), float("nan")
    r = sum(b) / sum(a)
    rs = []
    n = len(pairs)
    for _ in range(boots):
        idx = [rng.randrange(n) for _ in range(n)]
        sa = sum(a[i] for i in idx)
        if sa > 0:
            rs.append(sum(b[i] for i in idx) / sa)
    rs.sort()
    return r, rs[int(0.025 * len(rs))], rs[int(0.975 * len(rs)) - 1]


def main():
    root = os.path.expanduser(sys.argv[1])
    envs = sorted(d for d in os.listdir(root) if os.path.exists(os.path.join(root, d, "scenarios.json"))
                  and os.path.exists(os.path.join(root, d, "base.json")))
    configs = sorted({os.path.basename(f)[:-5] for e in envs for f in glob.glob(os.path.join(root, e, "*.json"))} - {"base", "scenarios"})
    rows = []
    for c in configs:
        allpairs, succ_b, succ_a, n = [], 0, 0, 0
        per_env = {}
        for e in envs:
            f = os.path.join(root, e, c + ".json")
            if not os.path.exists(f):
                continue
            base, aw = load(os.path.join(root, e, "base.json")), load(f)
            pairs = []
            for s in base:
                if s not in aw:
                    continue
                n += 1
                succ_b += base[s]["success"]; succ_a += aw[s]["success"]
                if base[s]["success"] and aw[s]["success"]:
                    pairs.append((base[s], aw[s]))
            allpairs += pairs
            per_env[e] = ratio_ci(pairs, "zone_length", boots=200)[0] if pairs else float("nan")
        if not allpairs:
            continue
        rows.append((c, n, succ_b, succ_a, {k: ratio_ci(allpairs, k) for k in KEYS}, per_env, len(envs) == len(per_env)))
    rows.sort(key=lambda r: r[4]["zone_length"][0])
    print("| config | runs | success M3 / M5 | " + " | ".join(KEYS) + " | zone_length by env (" + ", ".join(envs) + ") |")
    print("|" + "---|" * (4 + len(KEYS)))
    for c, n, sb, sa, st, pe, full in rows:
        cells = ["{:.3f} [{:.3f}, {:.3f}]".format(*st[k]) for k in KEYS]
        print("| {}{} | {} | {} / {} | {} | {} |".format(c, "" if full else " (partial)", n, sb, sa, " | ".join(cells),
                                                       ", ".join("{:.2f}".format(pe.get(e, float('nan'))) for e in envs)))


if __name__ == "__main__":
    main()
