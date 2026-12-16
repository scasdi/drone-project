#!/usr/bin/env bash
# run_yaw_debug.sh - one command for the yaw-debug experiment (step C):
#   1. start CrazySim (MuJoCo + one firmware process per drone)
#   2. start the Crazyswarm2 server (cflib backend) with crazyflies_sim.yaml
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
#   LAYOUT  auto      = (default) chosen from how many drones are enabled in crazyflies_sim.yaml:
#                       1 enabled -> single (below), 2-4 enabled -> square with that many drones
#           single    = sitl_singleagent.sh at the drone's yaml initial_position (only cf_1 enabled)
#           square    = sitl_multiagent_square.sh -n <enabled>  -> (0,0) (1,0) (0,1) (1,1) = yaml positions
#                       (4 drones = same setup as /tmp/figure8_debug)
#           obstacles = sitl_multiagent_text.sh -f spawn_obstacles_4.txt -s scene_obstacles.xml
#   MODEL   CrazySim drone model                           (default cf2x_T350)
#
# Output: /tmp/yaw_debug_<date>_<time>/  (bag/, runs.csv, sim.log, server.log, flight_N.log, yaml copy)
# Note: this script runs the simulator that lives in /mnt/Storage/simulator/CrazySim (nothing is written there
# except the firmware's own out.log/error.log, as with every normal sim launch).

set -u

RUNS=${RUNS:-5}
PAUSE=${PAUSE:-5}
LAYOUT=${LAYOUT:-auto}
MODEL=${MODEL:-cf2x_T350}

FW_DIR=/mnt/Storage/simulator/CrazySim/crazyflie-firmware
LAUNCH_DIR=$FW_DIR/tools/crazyflie-simulation/simulator_files/mujoco/launch
YAML=$HOME/ros_ws/src/crazyflie_test/config/crazyflies_sim.yaml
OUT=/tmp/yaw_debug_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
cp "$YAML" "$OUT/"

say() { echo -e "\e[1;36m[yaw-debug]\e[0m $*"; }

# ---- ROS environment (same as `source ~/install/setup.bash` in a normal terminal) ----
# (ROS setup files read unset variables, so `set -u` must be off while sourcing them)
set +u
source /opt/ros/humble/setup.bash
source "$HOME/install/setup.bash"
set -u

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
[ "$CONTIG" = yes ] || { say "enabled drones ($CFS) must be the first ones in the yaml (cf_1, cf_1+cf_2, ...): the sim serves ports 19850.. in order"; exit 1; }

# LAYOUT=auto: 1 enabled drone -> single-agent launcher at the drone's yaml initial_position,
#              N enabled drones -> square launcher with N drones ((0,0) (1,0) (0,1) (1,1) = yaml positions)
if [ "$LAYOUT" = auto ]; then
    if [ "$NUM_CFS" -eq 1 ]; then LAYOUT=single; else LAYOUT=square; fi
fi
say "output folder : $OUT"
say "controller    : $CONTROLLER   enabled drones ($NUM_CFS): $CFS"
say "layout        : $LAYOUT   model: $MODEL   runs: $RUNS   pause: ${PAUSE}s"
[ "$LAYOUT" = obstacles ] && say "WARNING: spawn_obstacles_4.txt spawns at (0,0) (1,0) (0,-1) (-0.5,-1.3) but the yaml says (0,0) (1,0) (0,1) (1,1)"
read -r -t 5 -p "$(echo -e '\e[1;36m[yaw-debug]\e[0m') starting in 5 s (Ctrl+C to abort) " || echo

# ---- clean shutdown: bag first (so it closes properly), then server, then sim ----
SIM_PID="" ; SRV_PID="" ; BAG_PID=""
cleanup() {
    trap - INT TERM EXIT
    say "stopping ..."
    [ -n "$BAG_PID" ] && kill -INT -- -"$BAG_PID" 2>/dev/null && sleep 2
    [ -n "$SRV_PID" ] && kill -INT -- -"$SRV_PID" 2>/dev/null && sleep 2
    [ -n "$SIM_PID" ] && kill -INT -- -"$SIM_PID" 2>/dev/null && sleep 2
    for p in $BAG_PID $SRV_PID $SIM_PID; do kill -TERM -- -"$p" 2>/dev/null; done
    say "done. data in $OUT"
    say "  bag      : $OUT/bag"
    say "  run times: $OUT/runs.csv"
}
trap cleanup INT TERM EXIT

# ---- 1. simulator ----
case "$LAYOUT" in
    single)
        SIM_CMD=(bash "$LAUNCH_DIR/sitl_singleagent.sh" -m "$MODEL" -x "$X0" -y "$Y0")
        NUM_AGENTS=1 ;;
    square)
        SIM_CMD=(bash "$LAUNCH_DIR/sitl_multiagent_square.sh" -n "$NUM_CFS" -m "$MODEL")
        NUM_AGENTS=$NUM_CFS ;;
    obstacles)
        SIM_CMD=(bash "$LAUNCH_DIR/sitl_multiagent_text.sh" -m "$MODEL" -f spawn_obstacles_4.txt -s scene_obstacles.xml)
        NUM_AGENTS=4 ;;
    *)
        say "unknown LAYOUT=$LAYOUT (use auto, single, square or obstacles)"; exit 1 ;;
esac
say "starting simulator: ${SIM_CMD[*]}"
setsid "${SIM_CMD[@]}" > "$OUT/sim.log" 2>&1 &
SIM_PID=$!

for i in $(seq 60); do
    [ "$(grep -c 'firmware connected' "$OUT/sim.log")" -ge "$NUM_AGENTS" ] && break
    kill -0 "$SIM_PID" 2>/dev/null || { say "simulator exited - see $OUT/sim.log"; tail -20 "$OUT/sim.log"; exit 1; }
    sleep 1
done
say "simulator up ($(grep -c 'firmware connected' "$OUT/sim.log")/$NUM_AGENTS firmware connected)"
sleep 3

# ---- 2. Crazyswarm2 server ----
say "starting Crazyswarm2 server (cflib backend)"
setsid ros2 launch crazyflie launch.py backend:=cflib crazyflies_yaml_file:="$YAML" > "$OUT/server.log" 2>&1 &
SRV_PID=$!

for cf in $CFS; do
    for i in $(seq 60); do
        timeout 3 ros2 topic echo --once "/$cf/pose" > /dev/null 2>&1 && break
        kill -0 "$SRV_PID" 2>/dev/null || { say "server exited - see $OUT/server.log"; tail -20 "$OUT/server.log"; exit 1; }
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
