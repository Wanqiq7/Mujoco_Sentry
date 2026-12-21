#!/usr/bin/env bash
# Compile the selected installation's matching sources, without route-study patches.
set -eo pipefail
here=$(dirname "$(realpath "$0")")
root=$(realpath "$here/../../..")
prefix=${NAVIGATION_PREFIX:-$HOME/Sentry/navi_minco_bit_jazzy/install}
nav=${NAVIGATION_ROOT:-$(dirname "$prefix")}
base="$prefix/minco_planner/lib/libminco_planner.so"
dest="$root/build/convoy"
mkdir -p "$dest"
exec 9>"$dest/build.lock"
flock 9
src="$nav/src/navigation/minco_planner"
key=$(sha256sum "$base" "$here"/{build_diagnostics.bash,diagnostics.hpp,diagnostics.patch} "$src/CMakeLists.txt"
      find "$src/src" "$src/include" -type f -print0 | sort -z | xargs -0 sha256sum)
digest=$(printf '%s' "$key" | sha256sum)
if [[ -s "$dest/libminco_planner.so" && -f "$dest/stamp" && $(cat "$dest/stamp") == "$digest" ]]; then exit 0; fi
source /opt/ros/jazzy/setup.bash
source "$prefix/setup.bash"
mkdir -p "$dest/source"
rsync -aL --delete "$src/" "$dest/source/"
patch --batch --fuzz=0 -d "$dest/source" -p1 < "$here/diagnostics.patch"
cp "$here/diagnostics.hpp" "$dest/source/src/minco_core/"
if command -v ccache >/dev/null; then export CMAKE_CXX_COMPILER_LAUNCHER=ccache; fi
cmake -S "$dest/source" -B "$dest/cmake" -G Ninja -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build "$dest/cmake" --target minco_planner -j "${BUILD_JOBS:-2}"
cp "$dest/cmake/libminco_planner.so" "$dest/planner.tmp"
mv "$dest/planner.tmp" "$dest/libminco_planner.so"
printf '%s\n' "$digest" > "$dest/stamp"
