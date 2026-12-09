#!/bin/bash
# The cycle track's 16 entries that were timed on a board short of memory, again on the idle board (docs/runs.md, T4b).
#   MAIN=/path/to/planner-bench scripts/history/run_t4b.sh      (run from a frozen copy of the code, as R10 was)
# - Before it starts: at least MIN_MEM_GB of memory available and at most MAX_SWAP_MB of swap in use, or it does not start.
# - The 16 entries' earlier records and pass outputs are moved (not deleted) to runs/cycle/lowmem_2026-11-24/, so that the
#   track does not keep them; the 7 entries timed after the reboot stay where they are and are not run again.
# - The board's available memory, swap in use and load average are logged every minute to runs/logs/T4b_board.log.
# - The track itself logs load, disk and memory before and after every planner (runs/logs/T4.log) and stops under 8.5 GB
#   of free disk.
set -uo pipefail
cd "$(dirname "$0")/../.."
MAIN=${MAIN:-$PWD}
source "$MAIN/local/env.sh"
export PYTHONPATH="$PWD/src"
export PLANNER_BENCH_ROOT="$MAIN"
MIN_MEM_GB=${MIN_MEM_GB:-10}; MAX_SWAP_MB=${MAX_SWAP_MB:-256}
ENTRIES="straight-line ptp lin vamp vamp-prm vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar stomp trajopt trajopt-margin"
BOARD=$MAIN/runs/logs/T4b_board.log
board() { echo "$(date '+%F %T') mem_available_gb $(awk '/MemAvailable/ {printf "%.2f", $2/1048576}' /proc/meminfo) swap_used_mb $(free -m | awk '/Swap/ {print $3}') load $(cut -d' ' -f1-3 /proc/loadavg) disk_free_gb $(df --output=avail -BG / | tail -1 | tr -dc 0-9)"; }

mem=$(awk '/MemAvailable/ {printf "%d", $2/1048576}' /proc/meminfo); swap=$(free -m | awk '/Swap/ {print $3}')
board | tee -a "$BOARD"
if [ "$mem" -lt "$MIN_MEM_GB" ] || [ "$swap" -gt "$MAX_SWAP_MB" ]; then echo "NOT STARTED: ${mem} GB available, ${swap} MB swap in use" | tee -a "$BOARD"; exit 2; fi
if ! "$MAIN/.venv/bin/python" scripts/run/gpu_idle.py --seconds 20; then echo "NOT STARTED: GPU busy" | tee -a "$BOARD"; exit 2; fi

OLD=$MAIN/runs/cycle/lowmem_2026-11-24
for st in mbm_panda ur5e_pillars rail_pillars; do
  for p in $ENTRIES; do
    for d in records pass1 pass2; do
      src=$MAIN/runs/cycle/$d/$st/$p; [ "$d" = records ] && src=$src.json
      if [ -e "$src" ]; then mkdir -p "$OLD/$d/$st"; mv "$src" "$OLD/$d/$st/"; fi
    done
  done
done

( while true; do board >> "$BOARD"; sleep 60; done ) & MON=$!
trap 'kill $MON 2>/dev/null' EXIT
"$MAIN/.venv/bin/python" -m planner_bench.cli track cycle --planners "${ENTRIES// /,}" --runs "$MAIN/runs" --results "$MAIN/results" \
  --planners-file benchmark/planners.yaml
rc=$?
board | tee -a "$BOARD"; echo "T4b done, exit $rc" | tee -a "$BOARD"
