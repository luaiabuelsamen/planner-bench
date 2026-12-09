#!/bin/bash
# T7 resumption after the power loss of 2026-12-02 21:21 (docs/runs.md, "T7 resumption"). Usage, from the frozen copy:
#   MAIN=/path/to/planner-bench scripts/history/run_t7_resume.sh
# - Cycle: only the entries not yet measured (records/<set>/<entry>.json absent); finished ones are kept by the track
#   code itself ("kept ... from an earlier start"). No records are moved: the moves of the first start already happened.
# - Scene error and torque: run_t7.sh unchanged (TRACKS="scene_error torque").
# - The tracks' own disk floor (8.5 GiB, tracks/common.py) is set to the job's 8 GB for this start; nothing else changes.
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"
export PLANNER_BENCH_ROOT="$MAIN"
PY=$MAIN/.venv/bin/python
LOG=$MAIN/runs/logs/T7.log
CYCLE_LEFT="curobo curobo-cubic curobo-default curobo-patched curobo-v2 pyroki"
track() { $PY "$PWD/scripts/history/pb_floor8.py" track "$1" --planners "$2" --runs "$MAIN/runs" --results "$MAIN/results"; }   # with the 8 GB floor
{
  echo "== $(date '+%F %T') | T7 resumed after the power loss; load $(cut -d' ' -f1-3 /proc/loadavg); $(df --output=avail -BM / | tail -1 | tr -dc 0-9) MB disk free; tracks' disk floor 8 GB"
  for p in $CYCLE_LEFT; do
    m=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo)
    echo "== $(date '+%F %T') | cycle: $p; load $(cut -d' ' -f1-3 /proc/loadavg); ${m} GB memory available"
    track cycle "$p"
    echo "== $(date '+%F %T') | cycle: $p done"
  done
} 2>&1 | tee -a "$LOG"
# scene error and torque as registered, through the same CLI with the 8 GB floor
sed -e 's|^PB=.*|PB="$MAIN/.venv/bin/python $PWD/scripts/history/pb_floor8.py"; PY=$MAIN/.venv/bin/python|' scripts/history/run_t7.sh > scripts/.run_t7_inner.sh
TRACKS="scene_error torque" bash scripts/.run_t7_inner.sh
