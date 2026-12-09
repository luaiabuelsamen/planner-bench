#!/bin/bash
# Regenerate VAMP's compiled robot modules for the UR5e (scripts/build/vamp_modules/*.hh) from the benchmark's spherized URDFs
# and SRDFs, with Cricket's fkcc_gen: VAMP's own path for adding a robot (VAMP compiles each robot into the planner).
#
#   scripts/build/make_vamp_modules.sh CRICKET_DIR      # a Cricket checkout with build/fkcc_gen (github.com/CoMMALab/cricket)
#
# Configs (scripts/build/vamp_modules/*.json; CRICKET in them stands for CRICKET_DIR):
#   ur5e.json        examples/ur5e_cell/ur5e_spherized.urdf + ur5e.srdf          -> ur5e.hh        (struct UR5e)
#   ur5e_paper.json  sets/ur5e_pillars/ur5e_spherized.urdf + ur5e.srdf          -> ur5e_paper.hh  (struct UR5ePaper)
#   ur5e_rail.json   sets/ur5e_rail_pillars/ur5e_rail_spherized.urdf + ur5e_rail.srdf -> ur5e_rail.hh   (struct UR5eRail)
# The model files come from scripts/sets/make_ur5e_spheres.py. Then build VAMP with them: scripts/build/build_vamp.sh.
set -euo pipefail
CR=$(realpath "$1"); HERE=$(cd "$(dirname "$0")" && pwd); TMP=$(mktemp -d)
cd "$HERE/vamp_modules"
for cfg in ur5e ur5e_paper ur5e_rail; do
  # Cricket reads the paths relative to the config's own directory: the copy gets absolute ones
  sed "s#CRICKET#$CR#g; s#\"\.\./\.\./#\"$HERE/../../#g; s#\"output\": \"#\"output\": \"$HERE/vamp_modules/#" "$cfg.json" > "$TMP/$cfg.json"
  "$CR/build/fkcc_gen" "$TMP/$cfg.json" >/dev/null
  # VAMP registers each robot as a Python submodule under the struct's `name`, which must be the module's file name
  # (Cricket writes the lower-cased config name: "ur5epaper" for UR5ePaper, which VAMP would not find as ur5e_paper)
  sed -i "s/static constexpr const char \*name = \"[^\"]*\";/static constexpr const char *name = \"$cfg\";/" "$cfg.hh"
  echo "wrote scripts/build/vamp_modules/$cfg.hh ($(grep -c '' "$cfg.hh") lines)"
done
rm -rf "$TMP"; rm -f output.json
echo "Cricket $(git -C "$CR" rev-parse --short HEAD)"
