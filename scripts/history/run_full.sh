#!/bin/bash
# The pre-registered run of every planner on the full problem sets (docs/runs.md, run R9). Usage:
#   scripts/history/run_full.sh [SUBSET] [SEEDS]        defaults: r9 2;   log: runs/logs/R9.log
# - One planner is timed at a time; nothing is measured while a planner is being timed (measuring runs after each
#   set's planners, two planners at once).
# - The load average is logged before and after every planner.
# - Before every GPU planner the GPU must have been idle for 60 s (scripts/run/gpu_idle.py). If it is not, the script
#   waits and tries again every 10 minutes for up to GPU_WAIT_H hours, then skips that planner on that set and says
#   so. It never stops anyone's job.
# - Before every planner at least MIN_FREE_GB must be free on the disk, or the run stops.
# - A planner whose worker wrote no output (a crash outside the planner) is run once more, and that is logged.
set -uo pipefail
cd "$(dirname "$0")/../.."
source local/env.sh
SUB=${1:-r9}; SEEDS=${2:-2}
PB=.venv/bin/planner-bench; PY=.venv/bin/python
MIN_FREE_GB=${MIN_FREE_GB:-9}; GPU_WAIT_H=${GPU_WAIT_H:-6}
FULL="mbm_panda mbm_ur5 rail_pillars rail_free ur5e_pillars"
CPU="straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin"
GPU="curobo curobo-patched curobo-v2 pyroki"
# on the two six-query examples: the three new entries, and the three entries whose spline sampling was corrected
DEMO_CPU="chomp chomp-det stomp trajopt trajopt-margin"; DEMO_GPU="pyroki"

say() { echo "== $(date '+%F %T') load $(cut -d' ' -f1-3 /proc/loadavg) free $(df --output=avail -BG / | tail -1 | tr -dc 0-9) GB | $*"; }
disk() { local g; g=$(df --output=avail -BG / | tail -1 | tr -dc 0-9); if [ "$g" -lt "$MIN_FREE_GB" ]; then say "STOP: ${g} GB free, below ${MIN_FREE_GB}"; exit 3; fi; }
gpu_ok() {
  local tries=$((GPU_WAIT_H * 6 + 1))
  for ((i = 1; i <= tries; i++)); do
    if $PY scripts/run/gpu_idle.py --seconds 60; then return 0; fi
    say "GPU busy (check $i of $tries); waiting 10 minutes, not interrupting it"; sleep 600
  done
  return 1
}
plan() {   # plan SET PLANNER SEEDS [--subset NAME]
  local st=$1 p=$2 seeds=$3; shift 3
  for attempt in 1 2; do
    disk; say "start $st $p (attempt $attempt)"
    local t0; t0=$(date +%s); touch "runs/.r9_stamp"
    $PB bench --sets "$st" --planners "$p" --seeds "$seeds" --no-collect "$@"
    say "end $st $p after $(( $(date +%s) - t0 )) s"
    if [ "runs/$st/$p/timings.json" -nt "runs/.r9_stamp" ]; then return 0; fi
    say "CRASH: $st $p wrote no output"
  done
  say "GAVE UP: $st $p (two attempts without output)"; return 1
}
collect() { say "measuring $1"; $PB bench --sets "$1" --collect-only --jobs 2 "${@:2}" | tail -1; say "measured $1"; }

say "R9 start: subset $SUB, seeds $SEEDS; $(uptime)"
for st in $FULL; do
  for p in $CPU; do plan "$st" "$p" "$SEEDS" --subset "$SUB"; done
  collect "$st" --subset "$SUB"
done
for st in panda_mbm ur5e_cell; do
  for p in $DEMO_CPU; do plan "$st" "$p" 5; done
  collect "$st"
done
say "CPU planners done; GPU planners next"
for st in $FULL; do
  for p in $GPU; do
    if gpu_ok; then plan "$st" "$p" "$SEEDS" --subset "$SUB"; else say "SKIPPED: $st $p (GPU not idle for $GPU_WAIT_H h)"; fi
  done
  collect "$st" --subset "$SUB"
done
for st in panda_mbm ur5e_cell; do
  for p in $DEMO_GPU; do
    if gpu_ok; then plan "$st" "$p" 5; else say "SKIPPED: $st $p (GPU not idle for $GPU_WAIT_H h)"; fi
  done
  collect "$st"
done
say "R9 done"
