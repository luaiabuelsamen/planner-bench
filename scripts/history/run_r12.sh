#!/bin/bash
# R12 (docs/runs.md, third review): planning again under G3, as registered there. Two groups, one after the other,
# through scripts/run/plan.sh (one planner timed at a time; disk, memory, load and GPU checked and logged; trajectories
# measured, torque records computed, then deleted except every tenth problem's):
#   1. the UR5e: rail_pillars, rail_free, ur5e_pillars on subsample r12 and the UR5e example, every entry;
#   2. the Panda and UR5 sets on r9 and the Panda example: the entries R12 plans again there (UR5E_ONLY_ALL below).
# Log runs/logs/R12.log; output runs/r12/. Run from a frozen copy of the code (a git worktree of the registering
# commit): MAIN=/path/to/planner-bench scripts/history/run_r12.sh
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
MAIN=${MAIN:-$(dirname "$HERE")}
export MAIN TAG=R12 RUNS=$MAIN/runs/r12 SETUP=setup.yaml
ALL_CPU="straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin"
ALL_GPU="curobo curobo-cubic curobo-default curobo-patched curobo-v2 pyroki"
# group 1: the UR5e, every entry (the model changed: base spheres, rail_free's mounting plane, recovered problems)
SUB=r12 SETS="rail_pillars rail_free ur5e_pillars ur5e_cell" CPU="$ALL_CPU" GPU="$ALL_GPU" "$HERE/../run/plan.sh" || exit $?
# group 2: the Panda and UR5: the spline-timed entries, PTP and LIN, and every cuRobo v0.7 row
SUB=r9 SETS="mbm_panda mbm_ur5 panda_mbm" CPU="ptp lin chomp chomp-det stomp trajopt trajopt-margin" \
  GPU="curobo curobo-cubic curobo-default curobo-patched pyroki" "$HERE/../run/plan.sh"
