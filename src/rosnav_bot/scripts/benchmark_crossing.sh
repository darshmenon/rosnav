#!/bin/bash
# benchmark_crossing.sh - Nav2 against one scripted mover (crossing / head-on), one fresh headless sim per trial.
# Usage: scripts/benchmark_crossing.sh [arm...]      arm = dwb | dwbfp | cv | cvc | ttc | mppi | rpp   (default: all)
#   dwb  = Nav2 as is (reactive obstacle layer)
#   cv   = dwb + constant-velocity keepout mask (obstacle_tracker + dynamic_obstacle_predictor)
#   cvc  = cv + commit_side (dynobs_commit_side:=true): picks a side for a head-on mover, closes the other in the mask
#   ttc  = controller:=ttc (time-to-collision sampling controller, scripts/ttc_sampler.py) + tracker only (dynobs_pipeline:=external)
#   mppi = MPPI controller, no prediction
#   rpp  = Regulated Pure Pursuit controller, no prediction (controller:=rpp)
#   dwbfp = dwb with DWB checking the whole footprint (dwb_footprint:=true)
# Env: RENDER_QUALITY (off|high, default off: high = visual-only upgrade for stills/reels, docs/RENDER_QUALITY.md), SEEDS ("0 1 ... 9"), KINDS ("crossing head_on"), SPEED (0.3 m/s), TIMEOUT (60 s sim), OUT (/tmp/crossing),
#      ROS_DOMAIN_ID (206), MIN_MEM_GB (3)
# Success = goal reached in time with no contact while the robot was moving. 60 trials take roughly 2 h.
set -u
source "$(dirname "${BASH_SOURCE[0]}")/bench_load_guard.sh"; bench_load_guard
source "$(dirname "${BASH_SOURCE[0]}")/tool_checks.sh"
ARMS=${*:-dwb dwbfp cv cvc ttc mppi rpp}
SEEDS=${SEEDS:-0 1 2 3 4 5 6 7 8 9}; KINDS=${KINDS:-crossing head_on}
SPEED=${SPEED:-0.3}; TIMEOUT=${TIMEOUT:-60}; OUT=${OUT:-/tmp/crossing}; MIN_MEM_GB=${MIN_MEM_GB:-3}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-206}; export GZ_PARTITION=${GZ_PARTITION:-crossing$ROS_DOMAIN_ID}
SPAWN_X=-3.0; SPAWN_Y=0.0
REPO=$(cd "$(dirname "$0")/../../.." && pwd); mkdir -p "$OUT"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/install/setup.bash"; set -u
SRC=$REPO/src/rosnav_bot
log(){ echo "[crossing $(date +%T)] $*" | tee -a "$OUT/bench.log"; }
mine(){   # PIDs carrying BOTH this domain and this Gazebo partition (never name patterns: the machine is shared)
  local p env
  for p in $(ps -eo pid=); do
    [ "$p" = "$$" ] || [ "$p" = "$BASHPID" ] && continue; [ -r /proc/$p/environ ] || continue
    env=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null) || continue
    grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" <<<"$env" && grep -qx "GZ_PARTITION=$GZ_PARTITION" <<<"$env" || continue
    case "$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)" in *benchmark_crossing*|*claude*) continue;; esac
    echo "$p"
  done
}
kill_sim(){
  local sig pids
  for sig in INT TERM KILL; do pids=$(mine); [ -z "$pids" ] && break; kill -$sig $pids 2>/dev/null; sleep 4; done
}
[ -n "$(mine)" ] && { echo "processes already run on domain $ROS_DOMAIN_ID / partition $GZ_PARTITION; pick another" >&2; exit 3; }
free_mb(){ awk '/MemAvailable/{printf "%d", $2/1024}' /proc/meminfo; }
trap kill_sim EXIT
/usr/bin/python3 "$SRC/scripts/world_to_map.py" "$SRC/worlds/empty_room.world" --spawn $SPAWN_X $SPAWN_Y 0 \
    --out "$OUT/map_crossing" > "$OUT/map.log" 2>&1 || { log "map generation failed, see $OUT/map.log"; exit 1; }
for SEED in $SEEDS; do for KIND in $KINDS; do for ARM in $ARMS; do     # arms interleaved, so load drift hits all alike
  case $ARM in dwb) EXTRA="";; dwbfp) EXTRA="dwb_footprint:=true";; cv) EXTRA="dynobs_pipeline:=cv";; cvc) EXTRA="dynobs_pipeline:=cv dynobs_commit_side:=true";; ttc) EXTRA="controller:=ttc dynobs_pipeline:=external";; mppi) EXTRA="controller:=mppi";; rpp) EXTRA="controller:=rpp";; *) log "unknown arm $ARM"; continue;; esac
  [ "${RENDER_QUALITY:-off}" = high ] && EXTRA="$EXTRA render_quality:=high"
  ID=${ARM}_${KIND}_s$SEED; [ -s "$OUT/$ID.json" ] && { log "$ID done already"; continue; }
  kill_sim                                      # first, so the last sim's memory is back before the check
  for i in $(seq 1 20); do [ "$(free_mb)" -ge $((MIN_MEM_GB * 1000)) ] && break; sleep 30; done
  [ "$(free_mb)" -ge $((MIN_MEM_GB * 1000)) ] || { log "only $(free_mb) MB available (< $MIN_MEM_GB GB) after 10 min: stopping"; exit 3; }
  log "trial $ID"
  setsid ros2 launch rosnav_bot slam_nav.launch.py world_name:=empty_room slam:=false headless:=true rviz:=False \
      spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=0.0 map_override:="$OUT/map_crossing.yaml" max_speed:=$SPEED \
      $EXTRA > "$OUT/$ID.launch.log" 2>&1 < /dev/null &
  up=0; for i in $(seq 1 36); do grep -q "Nav2 active" "$OUT/$ID.launch.log" 2>/dev/null && { up=1; break; }; sleep 5; done
  [ $up = 1 ] || { log "  Nav2 not active after 180 s, skipped"; continue; }
  sleep 8
  tool_checks_start "$OUT/tools/$ID"
  timeout $((TIMEOUT * 4 + 90)) /usr/bin/python3 "$SRC/scripts/crossing_scenario.py" --ros-args -p use_sim_time:=true \
      -p arm:=$ARM -p kind:=$KIND -p seed:=$SEED -p robot_speed:=$SPEED -p timeout:=$(printf "%.1f" "$TIMEOUT") \
      -p spawn_x:=$SPAWN_X -p spawn_y:=$SPAWN_Y -p out:="$OUT/$ID.json" $([ "${RENDER_QUALITY:-off}" = high ] && echo "-p render_quality:=high") > "$OUT/$ID.scenario.log" 2>&1
  log "  $(grep -o 'RESULT .*' "$OUT/$ID.scenario.log" || echo 'no result')"
  tool_checks_stop | tee -a "$OUT/bench.log"
done; done; done
/usr/bin/python3 - "$SRC/scripts" "$OUT" <<'PY' | tee "$OUT/summary.md"
import glob, json, sys
sys.path.insert(0, sys.argv[1])
import crossing_core
rows = [json.load(open(f)) for f in glob.glob(sys.argv[2] + '/*_s*.json')]
print(crossing_core.summarize(rows) if rows else 'no results')
PY
