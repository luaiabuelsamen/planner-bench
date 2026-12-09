#!/bin/bash
# T7 (docs/runs.md, third review item 4): the tracks under G3, after R12. Usage:
#   MAIN=/path/to/planner-bench scripts/history/run_t7.sh      (from a frozen copy of the code, as R12)
# - Cycle and scene error: on the UR5e track sets every entry; on the Panda and UR5 track sets the entries R12 planned
#   again there (REPLANNED). The earlier records of those entries are moved, not deleted, to runs/<track>/before_g3/;
#   the other entries' records stay and are marked carried afterwards (scripts/history/mark_gate_rules.py --carry).
# - Cartesian: no planning: every stored trajectory judged again under G3 (`planner-bench track cartesian --collect-only`
#   if available, else the track's collect step).
# - Torque: the UR5e and the R12-planned Panda and UR5 entries from R12's runs (computed in R12 before the deletions);
#   the carried Panda and UR5 entries from R9's stored trajectories, judged under G3 first (bench --collect-only into
#   runs/t7_r9/, nothing planned).
# Conditions as T6: memory, disk, load logged every minute (runs/logs/T7_board.log); the tracks wait for an idle GPU.
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"
export PLANNER_BENCH_ROOT="$MAIN"
MIN_MEM_GB=${MIN_MEM_GB:-10}; MEM_WAIT_MIN=${MEM_WAIT_MIN:-60}; MIN_FREE_GB=${MIN_FREE_GB:-8}
PB="$MAIN/.venv/bin/python -m planner_bench.cli"; PY=$MAIN/.venv/bin/python
ALL="straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin curobo curobo-cubic curobo-default curobo-patched curobo-v2 pyroki"
REPLANNED="ptp lin chomp chomp-det stomp trajopt trajopt-margin curobo curobo-cubic curobo-default curobo-patched pyroki"
TRACKS=${TRACKS:-"cartesian cycle scene_error torque"}
BOARD=$MAIN/runs/logs/T7_board.log; LOG=$MAIN/runs/logs/T7.log
exec > >(tee -a "$LOG") 2>&1
board() { echo "$(date '+%F %T') mem_available_gb $(awk '/MemAvailable/ {printf "%.2f", $2/1048576}' /proc/meminfo) swap_used_mb $(free -m | awk '/Swap/ {print $3}') load $(cut -d' ' -f1-3 /proc/loadavg) disk_free_gb $(df --output=avail -BG / | tail -1 | tr -dc 0-9)"; }
say() { echo "== $(board) | $*"; }
check() {
  local g i m; g=$(df --output=avail -BG / | tail -1 | tr -dc 0-9)
  if [ "$g" -lt "$MIN_FREE_GB" ]; then say "STOP: ${g} GB free"; exit 3; fi
  for ((i = 0; i <= MEM_WAIT_MIN; i++)); do
    m=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo); [ "$m" -ge "$MIN_MEM_GB" ] && return 0
    [ "$i" = 0 ] && say "memory ${m} GB below ${MIN_MEM_GB}: waiting"; sleep 60
  done
  say "MEMORY still below ${MIN_MEM_GB} GB; going on (noted)"
}
move_entry() {   # move_entry TRACK SET ENTRY: the entry's records and pass outputs on that set -> before_g3/
  local t=$1 st=$2 p=$3 d
  for d in "records/$st/$p.json" "pass1/$st/$p" "pass2/$st/$p" "$st/$p"; do
    [ -e "$MAIN/runs/$t/$d" ] || continue
    mkdir -p "$(dirname "$MAIN/runs/$t/before_g3/$d")"; [ -e "$MAIN/runs/$t/before_g3/$d" ] || mv "$MAIN/runs/$t/$d" "$MAIN/runs/$t/before_g3/$d"
  done
}

( while true; do board >> "$BOARD"; sleep 60; done ) & MON=$!
trap 'kill $MON 2>/dev/null' EXIT
say "T7 start: $TRACKS"
for t in $TRACKS; do
  case $t in
    cartesian)
      check; say "cartesian: every stored trajectory judged again (no planning)"
      $PY -c "from planner_bench.tracks import cartesian as C; C.collect('$MAIN/runs', '$MAIN/results')"; say "cartesian done" ;;
    cycle|scene_error)
      if [ "$t" = cycle ]; then UR="ur5e_pillars rail_pillars"; PM="mbm_panda"; else UR="ur5e_pillars"; PM="mbm_panda mbm_ur5"; fi
      for p in $ALL; do for st in $UR; do move_entry "$t" "$st" "$p"; done; done
      for p in $REPLANNED; do for st in $PM; do move_entry "$t" "$st" "$p"; done; done
      for p in $ALL; do
        check; say "$t: $p"
        $PB track "${t/_/-}" --planners "$p" --runs "$MAIN/runs" --results "$MAIN/results"
        say "$t: $p done"
      done ;;
    torque)
      check; say "torque: R9's Panda and UR5 trajectories judged under G3 (no planning)"
      for st in mbm_panda mbm_ur5; do
        mkdir -p "$MAIN/runs/t7_r9/$st"
        for d in "$MAIN"/runs/$st/*/; do ln -sfn "$d" "$MAIN/runs/t7_r9/$st/$(basename "$d")"; done
        $PB bench --sets "$st" --subset r9 --collect-only --jobs 6 --planners "$(echo $ALL | tr ' ' ',')" --runs "$MAIN/runs/t7_r9" --results "$MAIN/runs/t7_r9/results" | tail -1
      done
      $PY scripts/history/torque_t7.py --r12 "$MAIN/runs/r12" --r9 "$MAIN/runs/t7_r9" --results "$MAIN/results"; say "torque done" ;;
  esac
done
say "T7 done"
