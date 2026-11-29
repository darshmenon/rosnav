# Sourced by the benchmark scripts: run nav2_doctor (and optionally percept_doctor) beside a sim trial and record
# what they report. Observers only: they never change a trial's score or pass rule.
# Env: TOOLS (1; 0 = off), NAV2_DOCTOR_SRC (~/nav2_doctor), PERCEPT_DOCTOR_SRC (~/percept_doctor),
#      TOOLS_PERCEPT (0; 1 on runs that publish Image/PointCloud2, it does not watch LaserScan), TOOLS_MAX_S (600)
TOOL_CHECK_PIDS=()
TOOL_CHECK_DIR=""
TOOL_CHECKS_SRC=$(dirname "${BASH_SOURCE[0]}")

_tool_check_one(){   # name source-dir
  local name=$1 src=$2
  [ -d "$src/$name" ] || { echo "[tools] $name not found in $src: skipped"; return 0; }
  echo "[tools] $name $(git -C "$src" log -1 --format=%h 2>/dev/null) from $src" >> "$TOOL_CHECK_DIR/versions.txt"
  ( cd "$TOOL_CHECK_DIR" && PYTHONPATH="$src:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
      exec timeout -s INT "${TOOLS_MAX_S:-600}" /usr/bin/python3 -m "$name.doctor" --json --ros-args -p use_sim_time:=true \
      > "$name.jsonl" 2> "$name.err" ) &
  TOOL_CHECK_PIDS+=($!)
}

tool_checks_start(){   # output-dir
  [ "${TOOLS:-1}" = 1 ] || return 0
  TOOL_CHECK_DIR=$1; mkdir -p "$TOOL_CHECK_DIR"; : > "$TOOL_CHECK_DIR/versions.txt"
  _tool_check_one nav2_doctor "${NAV2_DOCTOR_SRC:-$HOME/nav2_doctor}"
  [ "${TOOLS_PERCEPT:-0}" = 1 ] && _tool_check_one percept_doctor "${PERCEPT_DOCTOR_SRC:-$HOME/percept_doctor}"
  return 0
}

tool_checks_stop(){   # prints one summary line per tool
  [ ${#TOOL_CHECK_PIDS[@]} -gt 0 ] || return 0
  kill -INT "${TOOL_CHECK_PIDS[@]}" 2>/dev/null || true
  wait "${TOOL_CHECK_PIDS[@]}" 2>/dev/null || true
  TOOL_CHECK_PIDS=()
  /usr/bin/python3 "$TOOL_CHECKS_SRC/tool_report.py" "$TOOL_CHECK_DIR"
}
