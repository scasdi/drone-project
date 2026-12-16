#!/usr/bin/env bash
# run_yaw_debug.sh - one command for the yaw-debug experiment (step C):
#   1+2. start CrazySim + the Crazyswarm2 server in one go:
#        ros2 launch crazyflie_test bringup.launch.py mode:=crazysim sim_debug:=true
#        (config = common.yaml + crazysim.yaml + crazysim_debug.yaml)
#   3. record a rosbag with pose + all dbg_* topics of the enabled drones
#   4. fly `ros2 run crazyflie_examples figure8` RUNS times in a row, without restarting anything
#   5. stop everything (also on Ctrl+C) and print where the data is
#
# Usage (from a desktop terminal - the MuJoCo window needs a display):
#   bash ~/ros_ws/src/crazyflie_test/scripts/run_yaw_debug.sh      # 1 or 4 drones: follows `enabled:` in the yaml
#   RUNS=3 PAUSE=10 bash ~/ros_ws/src/crazyflie_test/scripts/run_yaw_debug.sh
#   LAYOUT=obstacles bash ~/ros_ws/src/crazyflie_test/scripts/run_yaw_debug.sh
#
# Settings (environment variables):
#   RUNS    number of figure8 flights in a row            (default 5)
#   PAUSE   seconds on the ground between flights          (default 5)
#   LAYOUT  auto      = (default) chosen from how many drones are enabled in config/crazysim.yaml:
#                       1 enabled -> single (below), 2-4 enabled -> square with that many drones
#           single    = sitl_singleagent.sh at the drone's yaml initial_position (only cf_1 enabled)
#           square    = sitl_multiagent_square.sh -n <enabled>  -> (0,0) (1,0) (0,1) (1,1) = yaml positions
#                       (4 drones = same setup as /tmp/figure8_debug)
#           obstacles = sitl_multiagent_text.sh -f spawn_obstacles_4.txt -s scene_obstacles.xml
#   MODEL   CrazySim drone model                           (default cf2x_T350)
#
# Output: /tmp/yaw_debug_<date>_<time>/  (bag/, runs.csv, bringup.log, flight_N.log,
#         crazyflies_sim.yaml = the merged config that was flown)
# Note: this script runs the simulator that lives in /mnt/Storage/simulator/CrazySim (nothing is written there
# except the firmware's own out.log/error.log, as with every normal sim launch).

set -u

RUNS=${RUNS:-5}
PAUSE=${PAUSE:-5}
LAYOUT=${LAYOUT:-auto}
MODEL=${MODEL:-cf2x_T350}

OUT=/tmp/yaw_debug_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
YAML=$OUT/crazyflies_sim.yaml   # merged copy of the config that is flown (name kept for yaw_report.py)

say() { echo -e "\e[1;36m[yaw-debug]\e[0m $*"; }

# ---- ROS environment: this one file also loads /opt/ros/humble and ~/install ----
# (ROS setup files read unset variables, so `set -u` must be off while sourcing them)
set +u
source "$HOME/ros_ws/install/setup.bash"
set -u

# ---- merged config (common + crazysim + crazysim_debug): read below and kept with the data ----
python3 - "$YAML" <<'PYEOF'
import os, sys, yaml
from ament_index_python.packages import get_package_share_directory
from crazyflie_test.config_merge import merge_yaml_files
cfg = os.path.join(get_package_share_directory('crazyflie_test'), 'config')
merged = merge_yaml_files([os.path.join(cfg, f) for f in ('common.yaml', 'crazysim.yaml', 'crazysim_debug.yaml')])
with open(sys.argv[1], 'w') as f:
    f.write('# merged by run_yaw_debug.sh from common.yaml + crazysim.yaml + crazysim_debug.yaml\n')
    yaml.safe_dump(merged, f, sort_keys=False)
PYEOF

# ---- read the yaml: enabled drones and controller ----
# Prints: <controller> <x of first enabled drone> <y of first enabled drone> <contiguous?> <enabled names...>
read -r CONTROLLER X0 Y0 CONTIG CFS < <(python3 - "$YAML" <<'EOF'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
ctrl = {1: 'PID', 2: 'Mellinger', 3: 'INDI', 4: 'Brescianini', 5: 'Lee'}.get(
    d['all']['firmware_params']['stabilizer']['controller'], '?')
names = list(d['robots'])
enabled = [n for n in names if d['robots'][n].get('enabled')]
# the simulator gives drone k port 19950+k, i.e. it always serves cf_1..cf_N:
# the enabled drones must be the first N entries of the yaml
contig = 'yes' if enabled == names[:len(enabled)] else 'no'
x0, y0 = (d['robots'][enabled[0]]['initial_position'][:2] if enabled else (0, 0))
print(ctrl, x0, y0, contig, ' '.join(enabled))
EOF
)
NUM_CFS=$(wc -w <<< "$CFS")
[ "$NUM_CFS" -ge 1 ] || { say "no drone is enabled in $YAML"; exit 1; }
[ "$CONTIG" = yes ] || { say "enabled drones ($CFS) must be the first ones in config/crazysim.yaml (cf_1, cf_1+cf_2, ...): the sim serves ports 19850.. in order"; exit 1; }

# LAYOUT (auto/single/square/obstacles) is resolved by bringup.launch.py (sim_layout:=...)
say "output folder : $OUT"
say "controller    : $CONTROLLER   enabled drones ($NUM_CFS): $CFS"
say "layout        : $LAYOUT   model: $MODEL   runs: $RUNS   pause: ${PAUSE}s"
read -r -t 5 -p "$(echo -e '\e[1;36m[yaw-debug]\e[0m') starting in 5 s (Ctrl+C to abort) " || echo

# ---- clean shutdown: bag first (so it closes properly), then sim + server (one launch) ----
BRINGUP_PID="" ; BAG_PID=""
cleanup() {
    trap - INT TERM EXIT
    say "stopping ..."
    [ -n "$BAG_PID" ] && kill -INT -- -"$BAG_PID" 2>/dev/null && sleep 2
    [ -n "$BRINGUP_PID" ] && kill -INT -- -"$BRINGUP_PID" 2>/dev/null && sleep 6
    for p in $BAG_PID $BRINGUP_PID; do kill -TERM -- -"$p" 2>/dev/null; done
    say "done. data in $OUT"
    say "  bag      : $OUT/bag"
    say "  run times: $OUT/runs.csv"
}
trap cleanup INT TERM EXIT

# ---- 1+2. simulator + Crazyswarm2 server (bringup.launch.py waits for the firmware itself) ----
say "starting CrazySim + Crazyswarm2 server (bringup.launch.py mode:=crazysim sim_debug:=true)"
setsid ros2 launch crazyflie_test bringup.launch.py mode:=crazysim sim_debug:=true \
    sim_layout:="$LAYOUT" sim_model:="$MODEL" > "$OUT/bringup.log" 2>&1 &
BRINGUP_PID=$!

for cf in $CFS; do
    for i in $(seq 120); do
        timeout 3 ros2 topic echo --once "/$cf/pose" > /dev/null 2>&1 && break
        kill -0 "$BRINGUP_PID" 2>/dev/null || { say "bringup exited - see $OUT/bringup.log"; tail -20 "$OUT/bringup.log"; exit 1; }
        sleep 1
    done
    say "  /$cf/pose is publishing"
done

# ---- 3. rosbag ----
TOPICS=()
for cf in $CFS; do
    for t in pose dbg_sp dbg_motors dbg_yaw dbg_yawpid; do TOPICS+=("/$cf/$t"); done
done
say "recording ${#TOPICS[@]} topics"
setsid ros2 bag record -o "$OUT/bag" "${TOPICS[@]}" > "$OUT/bag.log" 2>&1 &
BAG_PID=$!
sleep 3

# ---- 4. flights ----
echo "run,start_unix,end_unix,exit_code" > "$OUT/runs.csv"
for n in $(seq "$RUNS"); do
    say "flight $n/$RUNS: figure8"
    t0=$(date +%s.%N)
    timeout 180 ros2 run crazyflie_examples figure8 > "$OUT/flight_$n.log" 2>&1
    rc=$?
    t1=$(date +%s.%N)
    echo "$n,$t0,$t1,$rc" >> "$OUT/runs.csv"
    say "flight $n finished (exit $rc, $(printf '%.0f' "$(echo "$t1 - $t0" | bc)") s)"
    [ "$n" -lt "$RUNS" ] && sleep "$PAUSE"
done

sleep 3
# cleanup runs automatically on exit
