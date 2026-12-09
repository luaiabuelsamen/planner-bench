#!/bin/bash
# Plan a list of entries on a list of problem sets, one planner timed at a time, then measure, compute the torque
# track's records and drop the trajectories except every KEEP-th problem's. The engine of every planning run since
# 2026-11-26 (the record's R11, R11s, R12, R13; their invocations are in scripts/history/run_r12.sh and run_r13.sh).
#
#   scripts/run/plan.sh --sets "SET ..." --cpu "ENTRY ..." --gpu "ENTRY ..." --subset NAME --runs DIR [--tag NAME]
#                       [--setup setup.yaml] [--main /path/to/frozen/copy]
# Every flag can also be given as the environment variable of the same name in capitals (SETS, CPU, GPU, SUB, RUNS,
# TAG, SETUP, MAIN); a flag wins. Defaults: TAG R11, subset r11, setup.yaml, the three UR5e sets and the UR5e example
# with every entry, output runs/planning/<today>/, log <output>/log/<TAG>.log.
# - Runs per query from benchmark/planners.yaml: 5 for every CPU entry, 3 for every GPU entry, on the examples too.
# - After a planner is measured (several trajectories at once; nothing is timed then), the torque track's records are
#   computed from its trajectories and only then are they deleted, except every tenth problem's (scripts/run/torque_then_drop.py).
# - Before every planner: at least MIN_FREE_GB of disk (else the run stops) and at least MIN_MEM_GB of memory available
#   (else it waits, checking every minute for up to MEM_WAIT_MIN minutes, then goes on and logs it); the load average
#   is logged at the start and end of every planner. GPU planners also wait for the GPU to be idle for 60 s; with
#   LOAD_MAX set, every planner also waits for the 1-min load to be at most LOAD_MAX.
# - While <output>/PAUSE exists no planner is started (tests and figures are run only then).
# - To run from a frozen copy of the code (a git worktree of the registering commit), run that copy's plan.sh with
#   MAIN=/path/to/planner-bench: output, venv and local/env.sh are then the main checkout's.
while [ $# -gt 0 ]; do
  case "$1" in
    --sets) SETS=$2 ;; --cpu) CPU=$2 ;; --gpu) GPU=$2 ;; --subset) SUB=$2 ;; --runs) RUNS=$2 ;; --tag) TAG=$2 ;;
    --setup) SETUP=$2 ;; --main) MAIN=$2 ;; --keep) KEEP=$2 ;; --jobs) JOBS=$2 ;;
    -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
  shift 2
done
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"
export PLANNER_BENCH_ROOT="$MAIN"
SUB=${SUB:-r11}; SETUP=${SETUP:-setup.yaml}; TAG=${TAG:-R11}
PB="$MAIN/.venv/bin/python -m planner_bench.cli"; PY=$MAIN/.venv/bin/python
RUNS=${RUNS:-$MAIN/runs/planning/$(date +%F)}; RES=$RUNS/results; LOG=$RUNS/log/$TAG.log
MIN_FREE_GB=${MIN_FREE_GB:-8}; MIN_MEM_GB=${MIN_MEM_GB:-10}; MEM_WAIT_MIN=${MEM_WAIT_MIN:-60}; GPU_WAIT_H=${GPU_WAIT_H:-6}
JOBS=${JOBS:-6}; KEEP=${KEEP:-10}
SETS=${SETS:-"ur5e_rail_pillars ur5e_rail_free ur5e_pillars ur5e_cell"}
CPU=${CPU-"straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin"}
GPU=${GPU-"curobo curobo-default curobo-patched curobo-v2 pyroki"}
mkdir -p "$RUNS" "$RES" "$RUNS/log"
exec > >(tee -a "$LOG") 2>&1

say() { echo "== $(date '+%F %T') load $(cut -d' ' -f1-3 /proc/loadavg) free $(df --output=avail -BM / | tail -1 | tr -dc 0-9) MB mem $(awk '/MemAvailable/ {printf "%.1f", $2/1048576}' /proc/meminfo) GB | $*"; }
disk() { local g; g=$(df --output=avail -BG / | tail -1 | tr -dc 0-9); if [ "$g" -lt "$MIN_FREE_GB" ]; then say "STOP: ${g} GB free, below ${MIN_FREE_GB}"; exit 3; fi; }
mem() {
  local i m
  for ((i = 0; i <= MEM_WAIT_MIN; i++)); do
    m=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo)
    [ "$m" -ge "$MIN_MEM_GB" ] && return 0
    [ "$i" = 0 ] && say "memory available ${m} GB, below ${MIN_MEM_GB}: waiting"
    sleep 60
  done
  say "MEMORY: still below ${MIN_MEM_GB} GB after ${MEM_WAIT_MIN} min; going on (noted)"
}
gpu_ok() {
  local tries=$((GPU_WAIT_H * 6 + 1))
  for ((i = 1; i <= tries; i++)); do
    if $PY scripts/run/gpu_idle.py --seconds 60 > /dev/null; then return 0; fi
    say "GPU busy (check $i of $tries); waiting 10 minutes, not interrupting it"; sleep 600
  done
  return 1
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
pause() {
  if [ -f "$RUNS/PAUSE" ]; then
    say "paused before the next planner (PAUSE file)"; touch "$RUNS/PAUSED"
    while [ -f "$RUNS/PAUSE" ]; do sleep 10; done
    rm -f "$RUNS/PAUSED"; say "resumed; waiting 30 s for the board to settle"; sleep 30
  fi
}
plan() {   # plan SET PLANNER
  local st=$1 p=$2 sub=$SUB
  case "$st" in ur5e_cell|panda_6) sub=- ;; esac
  if [ -f "$RUNS/$st/$p/gated.json" ] && grep -q '"durable": true' "$RUNS/$st/$p/gated.json"; then say "already measured: $st $p"; return 0; fi
  pause
  for attempt in 1 2; do
    disk; mem; [ -n "${LOAD_MAX:-}" ] && board_ok; say "start $st $p (attempt $attempt)"
    local t0; t0=$(date +%s); touch "$RUNS/.stamp"
    $PB bench --sets "$st" --planners "$p" --seeds 5 --no-collect --quiet --subset "$SUB" --setup-name "$SETUP" --runs "$RUNS" --results "$RES"
    say "end $st $p after $(( $(date +%s) - t0 )) s"
    if [ "$RUNS/$st/$p/timings.json" -nt "$RUNS/.stamp" ] && grep -q '"error":' "$RUNS/$st/$p/timings.json" && [ "$attempt" = 1 ]; then
      say "NOT BUILT: $st $p: $(grep -m1 '"error":' "$RUNS/$st/$p/timings.json" | cut -c1-200); trying once more"; sleep 20; continue
    fi
    if [ "$RUNS/$st/$p/timings.json" -nt "$RUNS/.stamp" ]; then
      say "measuring $st $p"
      $PB bench --sets "$st" --collect-only --jobs "$JOBS" --subset "$SUB" --setup-name "$SETUP" --runs "$RUNS" --results "$RES" | tail -1
      $PY scripts/run/torque_then_drop.py "$st" "$p" "$RUNS" "$RES" "$sub" "$KEEP"
      say "measured $st $p; $(du -sm "$RUNS" | cut -f1) MB kept in $RUNS"
      return 0
    fi
    say "CRASH: $st $p wrote no output"
  done
  say "GAVE UP: $st $p (two attempts without output)"; return 1
}

say "$TAG start: subset $SUB, $SETUP; $(uptime)"
for st in $SETS; do for p in $CPU; do plan "$st" "$p"; done; done
say "CPU planners done; GPU planners next"
for st in $SETS; do
  for p in $GPU; do
    if [ -f "$RUNS/$st/$p/gated.json" ] && grep -q '"durable": true' "$RUNS/$st/$p/gated.json"; then say "already measured: $st $p"; continue; fi
    if gpu_ok; then plan "$st" "$p"; else say "SKIPPED: $st $p (GPU not idle for $GPU_WAIT_H h)"; fi
  done
done
say "$TAG done"
