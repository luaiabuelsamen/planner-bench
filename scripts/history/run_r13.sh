#!/bin/bash
# R13 (docs/runs.md, "Fourth review"): planning again under G4, as registered there. Groups, one after the other, through
# scripts/run/plan.sh (one planner timed at a time; disk, memory, load and GPU checked and logged; trajectories measured,
# torque records computed, then deleted except every tenth problem's). Log runs/logs/R13.log; output runs/r13/.
# Run from a frozen copy of the code (a git worktree of the registering commit): MAIN=/path/to/planner-bench scripts/history/run_r13.sh
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
MAIN=${MAIN:-$(dirname "$HERE")}
export MAIN TAG=R13 RUNS=$MAIN/runs/r13 SETUP=setup.yaml
ALL_CPU="straight-line ptp lin vamp vamp-prm vamp-fcit vamp-aorrtc vamp-grrtstar ompl-rrtconnect ompl-rrtconnect-fine ompl-prm ompl-kpiece ompl-rrtstar ompl-bitstar chomp chomp-det stomp trajopt trajopt-margin"
ALL_GPU="curobo curobo-cubic curobo-default curobo-patched curobo-v2 pyroki"
# A: rail_free with the mounting plane, subsample r13, every entry
SUB=r13 SETS="rail_free" CPU="$ALL_CPU" GPU="$ALL_GPU" "$HERE/../run/plan.sh" || exit $?
# B: the knot-timed entries with runs that failed on joint limits (UR robots)
SUB=r9 SETS="mbm_ur5" CPU="chomp-det stomp trajopt trajopt-margin" GPU="pyroki curobo curobo-patched" "$HERE/../run/plan.sh" || exit $?
SUB=r12 SETS="rail_pillars" CPU="chomp-det" GPU="" "$HERE/../run/plan.sh" || exit $?
# C (and B on the Panda): the Panda entries registered in docs/runs.md (PANDA_CPU, PANDA_GPU below)
PANDA_CPU=${PANDA_CPU-"ptp lin chomp-det stomp"}; PANDA_GPU=${PANDA_GPU-"curobo curobo-cubic curobo-default curobo-patched"}
SUB=r9 SETS="mbm_panda panda_mbm" CPU="$PANDA_CPU" GPU="$PANDA_GPU" "$HERE/../run/plan.sh"
