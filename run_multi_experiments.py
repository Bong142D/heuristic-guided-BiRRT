#!/usr/bin/env python3
"""Run the multi-robot path planning experiments: one roslaunch per map, skipping finished maps.

Example:
  python3 generate_multi_scenarios.py --envs blobs_10 --maps 1 --N 2 4 --count 2 --out ~/rrt_results/multi/scenarios
  python3 run_multi_experiments.py --scenarios ~/rrt_results/multi/scenarios --trials 2 --out ~/rrt_results/multi/quick
  python3 check_multi_paths.py ~/rrt_results/multi/quick
  python3 analyze_multi.py ~/rrt_results/multi/quick
"""
import argparse
import json
import os
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.abspath(__file__))
DEFAULT_METHODS = "connect+independent,fconnect+independent,connect+reserve,fconnect+reserve,fconnect+separated"
CANARY_METHODS = "connect+independent,fconnect+independent"


def launch(args, pcd, scenarios, result, methods, trials, shortcut, log_path):
    cmd = [
        "roslaunch", "path_finder", "multi_robot.launch",
        "map_file:=" + pcd,
        "scenarios_file:=" + os.path.abspath(scenarios),
        "output_result:=" + os.path.abspath(result),
        "input_param:=" + os.path.abspath(args.config),
        "methods:=" + methods,
        "trials:={}".format(trials),
        "seed:={}".format(args.seed),
        "time_limit_call:={}".format(args.time_limit_call),
        "time_limit_total:={}".format(args.time_limit_total),
        "path_trials:={}".format(args.path_trials),
        "separated_max_n:={}".format(args.separated_max_n),
        "shortcut:={}".format("true" if shortcut else "false"),
        "order:=" + args.order,
    ]
    with open(log_path, "w") as log:
        subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT)


class Canary:
    """Planner speed check: a small fixed set of scenarios, always the same work for the same seed.

    Cost = planner time per iteration over the calls that found a path. The first measurement of a
    results folder becomes its reference (saved in <out>/_canary/reference.json and reused when the run
    is resumed); --canary-reference gives one from an earlier, known-good run instead.
    It only sees a slowdown that is still there before or after a map, not one inside a map that is over by then.
    """

    def __init__(self, args):
        self.args = args
        self.dir = os.path.join(args.out, "_canary")
        os.makedirs(self.dir, exist_ok=True)
        meta = json.load(open(args.canary))
        self.pcd = os.path.join(args.dataset_root, meta["map"] + ".pcd")
        ref = args.canary_reference or os.path.join(self.dir, "reference.json")
        if os.path.exists(ref):
            self.ref = json.load(open(ref))
        else:
            cost, iters = self.measure()
            self.ref = {"sec_per_iter": cost, "iterations": iters, "date": time.strftime("%Y-%m-%d %H:%M:%S")}
            json.dump(self.ref, open(os.path.join(self.dir, "reference.json"), "w"), indent=1)
        self.log("ref", "-", 1.0, self.ref["iterations"])

    def measure(self):
        out = os.path.join(self.dir, "canary.json")
        if os.path.exists(out):
            os.remove(out)
        launch(self.args, self.pcd, self.args.canary, out, CANARY_METHODS, 1, False, os.path.join(self.dir, "canary.log"))
        if not os.path.exists(out):
            sys.exit("canary run failed, see {}".format(os.path.join(self.dir, "canary.log")))
        t = n = 0
        for r in json.load(open(out))["runs"]:
            for x in r["robots"]:
                if x["success"]:
                    t += x["time"]
                    n += x["iterations"]
        return t / max(n, 1), n

    def log(self, phase, where, ratio, iters):
        line = "{} {:<6} {:<22} speed ratio {:.3f} iterations {}".format(time.strftime("%Y-%m-%d %H:%M:%S"), phase, where, ratio, iters)
        with open(os.path.join(self.dir, "canary_history.txt"), "a") as f:
            f.write(line + "\n")
        print("  [canary] " + line)

    def ratio(self, phase, where):
        cost, iters = self.measure()
        r = cost / self.ref["sec_per_iter"]
        self.log(phase, where, r, iters)
        if iters != self.ref["iterations"]:
            print("  [canary] iteration count differs from the reference ({} vs {}): planner or limits changed?".format(iters, self.ref["iterations"]))
        return r

    def slow(self, r):
        return r > 1.0 + self.args.canary_tolerance

    def wait_until_fast(self, where):
        """Before a map: wait while the machine is slow. False = still slow after every retry."""
        for attempt in range(self.args.canary_retries + 1):
            if not self.slow(self.ratio("before", where)):
                return True
            if attempt < self.args.canary_retries:
                print("  [canary] machine slower than the reference, waiting {} s".format(self.args.canary_wait))
                time.sleep(self.args.canary_wait)
        return False


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dataset-root", default="/home/huy/rrt/dataset_maps_200x200")
    p.add_argument("--scenarios", required=True, help="folder made by generate_multi_scenarios.py")
    p.add_argument("--envs", nargs="*", default=None, help="default: every environment in --scenarios")
    p.add_argument("--maps", type=int, default=5)
    p.add_argument("--map-ids", type=int, nargs="*", default=None,
                   help="run only these map numbers instead of 0..maps-1 (e.g. leave out a map used for tuning)")
    p.add_argument("--config", default=os.path.join(REPO, "src/path_finder/config/paper_table1_final.json"))
    p.add_argument("--methods", default=DEFAULT_METHODS)
    p.add_argument("--trials", type=int, default=5)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--time-limit-call", type=float, default=5.0)
    p.add_argument("--time-limit-total", type=float, default=60.0)
    p.add_argument("--path-trials", type=int, default=1,
                   help="save the paths of the first k trials of each scenario (-1 = all); only these can be checked and drawn")
    p.add_argument("--separated-max-n", type=int, default=1000, help="skip the separated methods above this many robots")
    p.add_argument("--shortcut", action="store_true", help="I3: shorten every path on the map it was planned on")
    p.add_argument("--order", default="index", choices=["index", "short_first", "long_first"],
                   help="I1: planning order of the aware methods (soft_* in --config set their strength)")
    p.add_argument("--canary", help="scenario file of a small speed check run before and after every map, "
                   "e.g. src/path_finder/config/multi_canary.json; off when not given")
    p.add_argument("--canary-reference", help="reference.json of an earlier run, instead of measuring one at the start")
    p.add_argument("--canary-tolerance", type=float, default=0.15, help="slow = planner time per iteration above (1 + this) x reference")
    p.add_argument("--canary-wait", type=int, default=300, help="seconds to wait before measuring again when slow")
    p.add_argument("--canary-retries", type=int, default=6)
    p.add_argument("--out", required=True)
    args = p.parse_args()
    canary = Canary(args) if args.canary else None

    envs = args.envs or sorted(d for d in os.listdir(args.scenarios) if os.path.isdir(os.path.join(args.scenarios, d)))
    for env in envs:
        env_out = os.path.join(args.out, env)
        os.makedirs(env_out, exist_ok=True)
        print("\n[{}]".format(env))
        for m in (args.map_ids if args.map_ids is not None else range(args.maps)):
            scenarios = os.path.join(args.scenarios, env, "map_{}.json".format(m))
            pcd = os.path.join(args.dataset_root, env, "map_{}.pcd".format(m))
            if not (os.path.exists(scenarios) and os.path.exists(pcd)):
                print("  map_{} not found, skipping".format(m))
                continue
            result = os.path.join(env_out, "map_{}_result.json".format(m))
            if os.path.exists(result):
                print("  map_{} already done, skipping".format(m))
                continue
            where = "{}/map_{}".format(env, m)
            if canary and not canary.wait_until_fast(where):
                sys.exit("machine still slow before {}: stopped. Run the same command again later.".format(where))
            t0 = time.time()
            launch(args, pcd, scenarios, result, args.methods, args.trials, args.shortcut, result.replace("_result.json", ".log"))
            status = "ok" if os.path.exists(result) else "FAILED (see the .log file)"
            print("  map_{}: {} in {:.0f}s".format(m, status, time.time() - t0))
            # a slowdown still there at the end of the map: keep the result aside and redo the map next time
            if canary and os.path.exists(result) and canary.slow(canary.ratio("after", where)):
                aside = result.replace("_result.json", "_result.slow.{}.json".format(time.strftime("%Y%m%d_%H%M%S")))
                os.rename(result, aside)
                sys.exit("machine slow after {}: result moved to {}; the map is redone when the same command runs again.".format(where, aside))
    print("\nDone.")


if __name__ == "__main__":
    main()
