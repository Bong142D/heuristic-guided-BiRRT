#!/usr/bin/env python3
"""Split the I1 search-time increase into more iterations x cost per iteration, per sweep config.

Usage: python3 aware_cost_split.py ~/rrt_results/multi/i1_sweep_safe
"""
import glob, json, os, sys

root = os.path.expanduser(sys.argv[1])
envs = [d for d in sorted(os.listdir(root)) if os.path.exists(os.path.join(root, d, "scenarios.json"))]


def per_robot(path):
    out = {}
    for r in json.load(open(path))["runs"]:
        for k, x in enumerate(r["robots"]):
            if x["success"]:
                out[(r["scenario"], k)] = (x["time"], x["iterations"])
    return out


base = {e: per_robot(os.path.join(root, e, "base.json")) for e in envs}
names = sorted({os.path.basename(f)[:-5] for e in envs for f in glob.glob(os.path.join(root, e, "c*.json"))})
print("| config | time | iterations | time per iteration |")
print("|---|---|---|---|")
for c in names:
    tb = ta = ib = ia = 0.0
    for e in envs:
        f = os.path.join(root, e, c + ".json")
        if not os.path.exists(f):
            continue
        a = per_robot(f)
        for key, (t, it) in base[e].items():
            if key in a:
                tb += t; ib += it; ta += a[key][0]; ia += a[key][1]
    if ib:
        print("| {} | {:.2f} | {:.2f} | {:.2f} |".format(c, ta / tb, ia / ib, (ta / ia) / (tb / ib)))
