#!/bin/bash
# I1 parameter sweep (task 1.10). Tuned on map_1 so that the RQ3 run on map_0 is not chosen on its own data.
# 4 environments x 40 scenarios (2 per kind and N), shortcut on, baseline fconnect+reserve once per environment,
# then fconnect+aware for every point of the grid. Safe to rerun: finished result files are skipped.
# Stage 2 (orders) runs when $ORDER_CFG is set: that config with order short_first and long_first.
source /opt/ros/noetic/setup.bash; cd ~/hgb_i1; source devel/setup.bash
O=~/rrt_results/multi/i1_sweep; mkdir -p $O/configs
R=/home/huy/rrt/dataset_maps_200x200
SC=~/rrt_results/multi/full/scenarios
ENVS="blobs_20 narrow_10 flappy_10 rooms_10"
echo "=== start $(date)"
if [ "$(systemctl is-enabled systemd-timesyncd 2>/dev/null)" != "masked" ]; then
  echo "systemd-timesyncd is not masked: the wall clock may jump. Stop."; exit 1; fi

python3 - <<PY || exit 1
import json, os, itertools
O = os.path.expanduser("$O")
c = json.load(open("src/path_finder/config/paper_table1_final.json"))
json.dump(dict(c, soft_cost=0, soft_push=0, soft_radius=0), open(O + "/configs/base.json", "w"), indent=1)
for sc, sp, sr in itertools.product([1, 3, 10], [0, 0.5, 1], [0.6, 1.2, 1.8]):
    name = "c{}_p{}_r{}".format(sc, sp, sr)
    json.dump(dict(c, soft_cost=sc, soft_push=sp, soft_radius=sr), open(O + "/configs/" + name + ".json", "w"), indent=1)
for env in "$ENVS".split():
    d = json.load(open(os.path.expanduser("$SC/{}/map_1.json".format(env))))
    seen, keep = {}, []
    for s in d["scenarios"]:
        k = (s["kind"], len(s["starts"]))
        if seen.get(k, 0) < 2:
            keep.append(s); seen[k] = seen.get(k, 0) + 1
    d["scenarios"] = keep
    os.makedirs(O + "/" + env, exist_ok=True)
    json.dump(d, open(O + "/" + env + "/scenarios.json", "w"))
    print(env, len(keep), "scenarios")
PY

run() { # env name config methods order
  local out=$O/$1/$2.json
  [ -f $out ] && return
  roslaunch path_finder multi_robot.launch map_file:=$R/$1/map_1.pcd scenarios_file:=$O/$1/scenarios.json \
    output_result:=$out input_param:=$O/configs/$3.json methods:=$4 trials:=1 seed:=1 \
    time_limit_call:=5 time_limit_total:=60 path_trials:=1 shortcut:=true order:=$5 > $O/$1/$2.log 2>&1
  echo "$(date +%H:%M:%S) $1 $2 $([ -f $out ] && echo ok || echo FAILED)"
}

if [ -n "$EXTRA" ]; then
  # second round past the edge of the grid: soft_push 1.5 and 2
  python3 - <<PY
import json, itertools
c = json.load(open("$O/configs/base.json"))
for sc, sp, sr in itertools.product([3, 10], [1.5, 2], [0.6, 1.2]):
    json.dump(dict(c, soft_cost=sc, soft_push=sp, soft_radius=sr), open("$O/configs/c{}_p{}_r{}.json".format(sc, sp, sr), "w"), indent=1)
PY
  for env in $ENVS; do
    for f in $O/configs/c*_p1.5_*.json $O/configs/c*_p2_*.json; do
      n=$(basename $f .json); run $env $n $n fconnect+aware index
    done
  done
elif [ -z "$ORDER_CFG" ]; then
  for env in $ENVS; do
    run $env base base fconnect+reserve index
    for f in $O/configs/c*.json; do
      n=$(basename $f .json); run $env $n $n fconnect+aware index
    done
  done
else
  for env in $ENVS; do
    for ord in short_first long_first; do run $env ${ORDER_CFG}_$ord $ORDER_CFG fconnect+aware $ord; done
  done
fi
echo "=== done $(date)"
