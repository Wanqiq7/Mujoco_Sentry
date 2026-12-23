#!/usr/bin/env bash
# Generate the standalone Python tunnel coordinator for route studies.
set -eo pipefail
root=$(dirname "$(dirname "$(realpath "$0")")")
tools="$root/tests/navigation/route_study"
dest=$1
mkdir -p "$dest"
tmp=$(mktemp -d "$dest/build-XXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir "$tmp/sentry_sim_runtime"
cp "$root/ros/sentry_sim_runtime/tunnel_navigation.py" "$tmp/sentry_sim_runtime/"
for change in recheck entry; do
    patch --batch --fuzz=0 -d "$tmp" -p1 < "$tools/$change.patch"
done
mv "$tmp/sentry_sim_runtime/tunnel_navigation.py" "$dest/tunnel_navigation_time.py"
