#!/bin/bash
# T8 (docs/runs.md, "Fourth review", items B, C and D): cycle and scene error planned again under G4, after R13.
#   MAIN=/path/to/planner-bench scripts/history/run_t8.sh      (from a frozen copy of the code, as R13)
# - cycle, Panda (mbm_panda): every entry (C changes the Panda's rule; D: the rows carried from v0.5);
# - cycle, rail_pillars: CHOMP deterministic (B: legs that failed on joint limits);
# - scene error, Panda (mbm_panda): every entry; UR5 (mbm_ur5): the entries carried from v0.5 (D) and the knot-timed
#   entries with runs that failed on joint limits (B).
# Records replaced are moved, not deleted, to runs/<track>/before_g4/. Every other track record is a G3 record that G4
# judges identically (UR robots, no joint-limit failure of a knot-timed trajectory) and is marked so afterwards
# (scripts/history/mark_gate_rules.py --g4). Cartesian: every stored trajectory judged again (no planning). Torque: from R13's
# runs where it planned, otherwise stored trajectories judged under G4 (scripts/history/torque_t7.py, R9's stored Panda/UR5).
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"
export PLANNER_BENCH_ROOT="$MAIN"
MIN_MEM_GB=${MIN_MEM_GB:-10}; MEM_WAIT_MIN=${MEM_WAIT_MIN:-60}; MIN_FREE_GB=${MIN_FREE_GB:-8}
PB="$MAIN/.venv/bin/python -m planner_bench.cli"; PY=$MAIN/.venv/bin/python
ALL="straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin curobo curobo-cubic curobo-default curobo-patched curobo-v2 pyroki"
D_ENTRIES="straight-line vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar curobo-v2"
B_UR5="chomp-det stomp trajopt-margin pyroki curobo curobo-patched"
TRACKS=${TRACKS:-"cartesian cycle scene_error torque"}
BOARD=$MAIN/runs/logs/T8_board.log; LOG=$MAIN/runs/logs/T8.log
exec > >(tee -a "$LOG") 2>&1
board() { echo "$(date '+%F %T') mem_available_gb $(awk '/MemAvailable/ {printf "%.2f", $2/1048576}' /proc/meminfo) load $(cut -d' ' -f1-3 /proc/loadavg) disk_free_gb $(df --output=avail -BG / | tail -1 | tr -dc 0-9)"; }
say() { echo "== $(board) | $*"; }
check() {
  local g i m; g=$(df --output=avail -BG / | tail -1 | tr -dc 0-9)
  if [ "$g" -lt "$MIN_FREE_GB" ]; then say "STOP: ${g} GB free"; exit 3; fi
  for ((i = 0; i <= MEM_WAIT_MIN; i++)); do
    m=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo); [ "$m" -ge "$MIN_MEM_GB" ] && { board_ok; return 0; }
    [ "$i" = 0 ] && say "memory ${m} GB below ${MIN_MEM_GB}: waiting"; sleep 60
  done
  say "MEMORY still below ${MIN_MEM_GB} GB; going on (noted)"
  board_ok
}
board_ok() {   # R13/T8 resumption: wait while the 1-min load is above LOAD_MAX or the GPU is busy (checked every 5 min)
  local l n=0
  while true; do
    l=$(cut -d' ' -f1 /proc/loadavg)
    if awk "BEGIN {exit !($l <= ${LOAD_MAX:-2})}" && $PY scripts/run/gpu_idle.py --seconds 20 > /dev/null; then
      [ "$n" -gt 0 ] && say "board quiet again after $n wait(s)"; return 0
    fi
    n=$((n + 1)); say "WAIT: load $l or GPU busy, not timing under load (wait $n); next check in 5 min"; sleep 300
  done
}
move_entry() {   # move_entry TRACK SET ENTRY: the entry's records and pass outputs on that set -> before_g4/
  local t=$1 st=$2 p=$3 d
  for d in "records/$st/$p.json" "pass1/$st/$p" "pass2/$st/$p" "$st/$p"; do
    [ -e "$MAIN/runs/$t/$d" ] || continue
    mkdir -p "$(dirname "$MAIN/runs/$t/before_g4/$d")"; [ -e "$MAIN/runs/$t/before_g4/$d" ] || mv "$MAIN/runs/$t/$d" "$MAIN/runs/$t/before_g4/$d"
  done
}
( while true; do board >> "$BOARD"; sleep 60; done ) & MON=$!
trap 'kill $MON 2>/dev/null' EXIT
say "T8 start: $TRACKS"
for t in $TRACKS; do
  case $t in
    cartesian)
      check; $PY -c "from planner_bench.tracks import cartesian as C; C.collect('$MAIN/runs', '$MAIN/results')"; say "cartesian done" ;;
    cycle)
      for p in $ALL; do move_entry cycle mbm_panda "$p"; done; move_entry cycle rail_pillars chomp-det
      for p in $ALL; do check; say "cycle: $p"; $PB track cycle --planners "$p" --runs "$MAIN/runs" --results "$MAIN/results"; say "cycle: $p done"; done ;;
    scene_error)
      for p in $ALL; do move_entry scene_error mbm_panda "$p"; done
      for p in $D_ENTRIES $B_UR5; do move_entry scene_error mbm_ur5 "$p"; done
      for p in $ALL; do check; say "scene_error: $p"; $PB track scene-error --planners "$p" --runs "$MAIN/runs" --results "$MAIN/results"; say "scene_error: $p done"; done ;;
    torque)
      check; say "torque: R9's Panda and UR5 trajectories judged under G4 (no planning)"
      for st in mbm_panda mbm_ur5; do
        $PB bench --sets "$st" --subset r9 --collect-only --jobs 6 --planners "$(echo $ALL | tr ' ' ',')" --runs "$MAIN/runs/t7_r9" --results "$MAIN/runs/t7_r9/results" | tail -1
      done
      $PY scripts/run/torque_from_runs.py --r13 "$MAIN/runs/r13" --r12 "$MAIN/runs/r12" --r9 "$MAIN/runs/t7_r9" --results "$MAIN/results"; say "torque done" ;;
  esac
done
say "T8 done"
