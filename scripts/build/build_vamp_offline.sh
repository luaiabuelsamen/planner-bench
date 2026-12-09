#!/bin/bash
# Build VAMP with the benchmark's robot modules from a local VAMP checkout, without network (third review, item 7c).
#
#   scripts/build/build_vamp_offline.sh VAMP_CHECKOUT TARGET_DIR [MODULE.hh ...]
#
# Same result as scripts/build/build_vamp.sh (VAMP 27cb9b6, its Panda and UR5 modules plus every module in
# scripts/build/vamp_modules/), but nothing is downloaded: VAMP_CHECKOUT must be a checkout of 27cb9b6 that has been built
# once (its build/<wheel tag>/ holds CPM.cmake and the sources of nanobind, nigh, pdqsort and cddlib that CPM fetched).
# The build runs in a network namespace without network (`unshare -rn`), so it fails rather than download anything.
# CMake directly, not pip (pip would fetch scikit-build-core); the package is assembled as the wheel would lay it out:
# TARGET_DIR/vamp/ (VAMP's Python package) with the extension in TARGET_DIR/vamp/_core/.
# Work files go to .scratch/ inside this repository.
set -euo pipefail
VSRC=$(realpath "$1"); TARGET=$(realpath -m "$2"); shift 2
HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(dirname "$(dirname "$HERE")")
MODS=("$@"); [ ${#MODS[@]} -gt 0 ] || MODS=("$HERE"/vamp_modules/*.hh)
[ "$(git -C "$VSRC" rev-parse --short=7 HEAD)" = 27cb9b6 ] || { echo "need VAMP 27cb9b6 in $VSRC"; exit 2; }
DEPS=$(ls -d "$VSRC"/build/*/_deps | head -1); CPM=$(ls "$VSRC"/build/*/cmake/CPM.cmake | head -1)
W="$ROOT/.scratch/vamp_offline"; rm -rf "$W"; mkdir -p "$W/bld/cmake"
mkdir -p "$W/src"; git -C "$VSRC" archive --format=tar HEAD | tar -x -C "$W/src"     # tracked files only, at 27cb9b6
cp "$CPM" "$W/bld/cmake/CPM.cmake"
names="sphere;panda;ur5"; structs="Sphere;Panda;UR5"
for m in "${MODS[@]}"; do
  cp "$m" "$W/src/src/impl/vamp/robots/"
  n=$(basename "$m" .hh); s=$(grep -m1 -oP '^struct \K\w+' "$m")
  names+=";$n"; structs+=";$s"
done
PY=${PYTHON:-$ROOT/.venv/bin/python}
unshare -rn cmake -S "$W/src" -B "$W/bld" -DCMAKE_BUILD_TYPE=Release -DVAMP_INSTALL_CPP_LIBRARY=OFF -DVAMP_BUILD_PYTHON_BINDINGS=ON \
  -DPython_EXECUTABLE="$PY" -DVAMP_ROBOT_MODULES="$names" -DVAMP_ROBOT_STRUCTS="$structs" -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
  -DCPM_nanobind_SOURCE="$DEPS/nanobind-src" -DCPM_nigh_SOURCE="$DEPS/nigh-src" -DCPM_pdqsort_SOURCE="$DEPS/pdqsort-src" \
  -DCPM_cddlib_SOURCE="$DEPS/cddlib-src" > "$W/configure.log"
unshare -rn cmake --build "$W/bld" -j "${JOBS:-3}" > "$W/build.log"
so=$(find "$W/bld" -name "_core_ext*.so" | head -1); [ -n "$so" ] || { echo "no extension built"; exit 3; }
rm -rf "$TARGET"; mkdir -p "$TARGET"
cp -r "$W/src/src/vamp" "$TARGET/vamp"; mkdir -p "$TARGET/vamp/_core"; cp "$so" "$TARGET/vamp/_core/"
echo "VAMP 27cb9b6 with modules $names in $TARGET (built offline; logs in $W)"
