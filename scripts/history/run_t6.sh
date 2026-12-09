#!/bin/bash
# The tracks for the UR5e again, on the model, gate and limits of decisions 1 to 3 (docs/runs.md, T6). Usage:
#   MAIN=/path/to/planner-bench scripts/history/run_t6.sh      (from a frozen copy of the code, as R10 and R11)
# - Cartesian: every entry of benchmark/cartesian.yaml on the 42 UR5e tool-path problems (results/tracks/cartesian.json
#   is written whole; the track has only UR5e problems). Its earlier per-entry outputs are moved to runs/cartesian/before_r11/.
# - Whole cycles: the cycles of ur5e_pillars and rail_pillars, every entry of benchmark/planners.yaml, one at a time.
# - Scene error: ur5e_pillars, every entry, one at a time.
#   For both, the earlier UR5e records are moved (not deleted) to runs/<track>/before_r11/; the Panda and UR5 records stay
#   and are not run again (the tracks keep records that exist).
# - Before every entry: at least MIN_MEM_GB of memory available (else wait, up to MEM_WAIT_MIN minutes, then go on and log
#   it), at least MIN_FREE_GB of disk (else stop); the tracks themselves wait for an idle GPU before a GPU entry. Load,
#   memory, swap and disk are logged every minute to runs/logs/T6_board.log.
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"
export PLANNER_BENCH_ROOT="$MAIN"
MIN_MEM_GB=${MIN_MEM_GB:-10}; MEM_WAIT_MIN=${MEM_WAIT_MIN:-60}; MIN_FREE_GB=${MIN_FREE_GB:-8}
PB="$MAIN/.venv/bin/python -m planner_bench.cli"
ENTRIES=${ENTRIES:-"straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin curobo curobo-default curobo-patched curobo-v2 pyroki"}
TRACKS=${TRACKS:-"cartesian cycle scene_error"}
BOARD=$MAIN/runs/logs/T6_board.log; LOG=$MAIN/runs/logs/T6.log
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
move_old() {   # move_old TRACK_DIR SET...
  local t=$1; shift
  for st in "$@"; do
    for d in records pass1 pass2 .; do              # cycle: records/, pass1/, pass2/; scene_error: records/ and <set>/ itself
      [ -e "$MAIN/runs/$t/$d/$st" ] || continue
      mkdir -p "$MAIN/runs/$t/before_r11/$d"; [ -e "$MAIN/runs/$t/before_r11/$d/$st" ] || mv "$MAIN/runs/$t/$d/$st" "$MAIN/runs/$t/before_r11/$d/"
    done
  done
}

( while true; do board >> "$BOARD"; sleep 60; done ) & MON=$!
trap 'kill $MON 2>/dev/null' EXIT
say "T6 start: $TRACKS"
for t in $TRACKS; do
  case $t in
    cartesian)
      if [ ! -e "$MAIN/runs/cartesian/before_r11" ]; then
        mkdir -p "$MAIN/runs/cartesian/before_r11"
        for d in "$MAIN"/runs/cartesian/*; do [ "$(basename "$d")" = before_r11 ] || mv "$d" "$MAIN/runs/cartesian/before_r11/"; done
      fi
      check; say "cartesian: every entry"
      $PB track cartesian --runs "$MAIN/runs" --results "$MAIN/results"; say "cartesian done" ;;
    cycle|scene_error)
      [ "$t" = cycle ] && move_old cycle ur5e_pillars rail_pillars || move_old scene_error ur5e_pillars
      for p in $ENTRIES; do
        check; say "$t: $p"
        $PB track "${t/_/-}" --planners "$p" --runs "$MAIN/runs" --results "$MAIN/results"
        say "$t: $p done"
      done ;;
  esac
done
say "T6 done"
