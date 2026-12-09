#!/bin/bash
# The pre-registered five-repeat run on the 230-problem subsample (docs/runs.md, run R10). Usage:
#   scripts/history/run_r10.sh [SUBSET]        default: r9;   log: runs/logs/R10.log;   output: runs/r10/
# - Runs per query come from benchmark/planners.yaml: 5 for every CPU entry, 3 for every GPU entry.
# - One planner is timed at a time. Its trajectories are measured as soon as it has finished (several at once: nothing
#   is being timed then) and deleted, except those of every tenth problem of the subsample (--keep-every 10).
# - The load average, free disk and available memory are logged before and after every planner.
# - Before every GPU planner the GPU must have been idle for 60 s (scripts/run/gpu_idle.py). If it is not, the script
#   waits and tries again every 10 minutes for up to GPU_WAIT_H hours, then skips that planner on that set and says
#   so. It never stops anyone's job.
# - Before every planner at least MIN_FREE_GB must be free on the disk, or the run stops.
# - A planner whose worker wrote no output (a crash outside the planner) is run once more, and that is logged.
# - A planner already measured on a set (runs/r10/<set>/<planner>/gated.json) is not run again: the run can be resumed.
# - While the file runs/r10/PAUSE exists, no planner is started: the run waits between two planners (and says so in the
#   log, and by the file runs/r10/PAUSED) so that other work on the board, tests or figures, never overlaps a timed plan.
# - It can run from a frozen copy of the code (a git worktree of the commit that registered the run), so that work on
#   the repository meanwhile cannot change what is being run:  MAIN=/path/to/planner-bench scripts/history/run_r10.sh
#   takes the machine paths, the Python environment and the output directory from MAIN and the code from here.
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"            # the code next to this script, whatever is installed in the environment
export PLANNER_BENCH_ROOT="$MAIN"       # paths in result files are written relative to the repository root
SUB=${1:-r9}
PB="$MAIN/.venv/bin/python -m planner_bench.cli"; PY=$MAIN/.venv/bin/python
RUNS=${RUNS:-$MAIN/runs/r10}; RES=$RUNS/results
MIN_FREE_GB=${MIN_FREE_GB:-9}; GPU_WAIT_H=${GPU_WAIT_H:-6}; JOBS=${JOBS:-6}; KEEP=${KEEP:-10}
FULL=${FULL:-"mbm_panda mbm_ur5 rail_pillars rail_free ur5e_pillars"}
CPU=${CPU-"straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin"}
GPU=${GPU-"curobo curobo-patched curobo-v2 pyroki"}
mkdir -p "$RUNS" "$RES" "$MAIN/runs/logs"

say() { echo "== $(date '+%F %T') load $(cut -d' ' -f1-3 /proc/loadavg) free $(df --output=avail -BM / | tail -1 | tr -dc 0-9) MB mem $(awk '/MemAvailable/ {printf "%.1f", $2/1048576}' /proc/meminfo) GB | $*"; }
disk() { local g; g=$(df --output=avail -BG / | tail -1 | tr -dc 0-9); if [ "$g" -lt "$MIN_FREE_GB" ]; then say "STOP: ${g} GB free, below ${MIN_FREE_GB}"; exit 3; fi; }
gpu_ok() {
  local tries=$((GPU_WAIT_H * 6 + 1))
  for ((i = 1; i <= tries; i++)); do
    if $PY scripts/run/gpu_idle.py --seconds 60 > /dev/null; then return 0; fi
    say "GPU busy (check $i of $tries); waiting 10 minutes, not interrupting it"; sleep 600
  done
  return 1
}
pause() {
  if [ -f "$RUNS/PAUSE" ]; then
    say "paused before the next planner (PAUSE file)"; touch "$RUNS/PAUSED"
    while [ -f "$RUNS/PAUSE" ]; do sleep 10; done
    rm -f "$RUNS/PAUSED"; say "resumed; waiting 30 s for the board to settle"; sleep 30
  fi
}
plan() {   # plan SET PLANNER   (runs per query: benchmark/planners.yaml)
  local st=$1 p=$2
  if [ -f "$RUNS/$st/$p/gated.json" ]; then say "already measured: $st $p"; return 0; fi
  pause
  for attempt in 1 2; do
    disk; say "start $st $p (attempt $attempt)"
    local t0; t0=$(date +%s); touch "$RUNS/.stamp"
    $PB bench --sets "$st" --planners "$p" --seeds 5 --no-collect --quiet --subset "$SUB" --runs "$RUNS" --results "$RES"
    say "end $st $p after $(( $(date +%s) - t0 )) s"
    if [ "$RUNS/$st/$p/timings.json" -nt "$RUNS/.stamp" ] && grep -q '"error":' "$RUNS/$st/$p/timings.json" && [ "$attempt" = 1 ]; then
      say "NOT BUILT: $st $p: $(grep -m1 '"error":' "$RUNS/$st/$p/timings.json" | cut -c1-200); trying once more"; sleep 20; continue
    fi
    if [ "$RUNS/$st/$p/timings.json" -nt "$RUNS/.stamp" ]; then
      say "measuring $st $p"
      $PB bench --sets "$st" --collect-only --jobs "$JOBS" --drop-trajectories --keep-every "$KEEP" --subset "$SUB" --runs "$RUNS" --results "$RES" | tail -1
      say "measured $st $p; $(du -sm "$RUNS" | cut -f1) MB kept in $RUNS"
      return 0
    fi
    say "CRASH: $st $p wrote no output"
  done
  say "GAVE UP: $st $p (two attempts without output)"; return 1
}

say "R10 start: subset $SUB; $(uptime)"
for st in $FULL; do for p in $CPU; do plan "$st" "$p"; done; done
say "CPU planners done; GPU planners next"
for st in $FULL; do
  for p in $GPU; do
    if [ -f "$RUNS/$st/$p/gated.json" ]; then say "already measured: $st $p"; continue; fi
    if gpu_ok; then plan "$st" "$p"; else say "SKIPPED: $st $p (GPU not idle for $GPU_WAIT_H h)"; fi
  done
done
say "R10 done"
