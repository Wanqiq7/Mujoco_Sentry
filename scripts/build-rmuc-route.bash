#!/usr/bin/env bash
# Build and test a private planner. Only the packaged runtime files leave the scratch tree.
set -eo pipefail
root=$(dirname "$(dirname "$(realpath "$0")")")
tools="$root/tests/navigation/route_study"
dest=$1
export NAVIGATION_ROOT=$2
mkdir -p "$dest"
tmp=$(mktemp -d "$dest/build-XXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
bash "$tools/build.bash" "$tmp" --center
cmake --install "$tmp/build" --prefix "$tmp/install" --component Unspecified
mkdir "$tmp/sentry_sim_runtime"
cp "$root/ros/sentry_sim_runtime/tunnel_navigation.py" "$tmp/sentry_sim_runtime/"
for change in recheck entry; do
    patch --batch --fuzz=0 -d "$tmp" -p1 < "$tools/$change.patch"
done
mv "$tmp/install/lib/libminco_planner.so" "$dest/"
mv "$tmp/sentry_sim_runtime/tunnel_navigation.py" "$dest/tunnel_navigation_time.py"
sha256sum "$NAVIGATION_ROOT/install/minco_planner/lib/libminco_planner.so" | cut -d' ' -f1 > "$dest/base.sha256"
