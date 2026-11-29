#!/bin/bash
# I1 sweep, round 2: soft_push_safe on (a push into an obstacle is dropped). Same map_1 scenarios as round 1.
# cost {3, 10} x push {0.5, 1, 1.5, 2} x radius {0.6, 1.2}, plus the reserve baseline again (same launch timing).
# Stage 2 (orders) when $ORDER_CFG is set. Safe to rerun: finished result files are skipped.
source /opt/ros/noetic/setup.bash; cd ~/hgb_i1; source devel/setup.bash
O1=~/rrt_results/multi/i1_sweep
O=~/rrt_results/multi/i1_sweep_safe; mkdir -p $O/configs
R=/home/huy/rrt/dataset_maps_200x200
ENVS="blobs_20 narrow_10 flappy_10 rooms_10"
echo "=== start $(date)"
if [ "$(systemctl is-enabled systemd-timesyncd 2>/dev/null)" != "masked" ]; then
  echo "systemd-timesyncd is not masked: the wall clock may jump. Stop."; exit 1; fi
python3 - <<PY || exit 1
import json, itertools, os, shutil
O, O1 = os.path.expanduser("$O"), os.path.expanduser("$O1")
c = json.load(open(O1 + "/configs/base.json"))
json.dump(c, open(O + "/configs/base.json", "w"), indent=1)
for sc, sp, sr in itertools.product([3, 10], [0.5, 1, 1.5, 2], [0.6, 1.2]):
    json.dump(dict(c, soft_cost=sc, soft_push=sp, soft_radius=sr, soft_push_safe=True),
              open(O + "/configs/c{}_p{}_r{}.json".format(sc, sp, sr), "w"), indent=1)
for env in "$ENVS".split():
    os.makedirs(O + "/" + env, exist_ok=True)
    shutil.copy(O1 + "/" + env + "/scenarios.json", O + "/" + env + "/scenarios.json")
PY
run() { # env name config methods order
  local out=$O/$1/$2.json
  [ -f $out ] && return
  roslaunch path_finder multi_robot.launch map_file:=$R/$1/map_1.pcd scenarios_file:=$O/$1/scenarios.json \
    output_result:=$out input_param:=$O/configs/$3.json methods:=$4 trials:=1 seed:=1 \
    time_limit_call:=5 time_limit_total:=60 path_trials:=1 shortcut:=true order:=$5 > $O/$1/$2.log 2>&1
  echo "$(date +%H:%M:%S) $1 $2 $([ -f $out ] && echo ok || echo FAILED)"
}
if [ -z "$ORDER_CFG" ]; then
  for env in $ENVS; do
    run $env base base fconnect+reserve index
    for f in $O/configs/c*.json; do n=$(basename $f .json); run $env $n $n fconnect+aware index; done
  done
else
  for env in $ENVS; do
    for ord in short_first long_first; do run $env ${ORDER_CFG}_$ord $ORDER_CFG fconnect+aware $ord; done
  done
fi
echo "=== done $(date)"
