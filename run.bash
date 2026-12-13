#!/usr/bin/env bash
set -euo pipefail

root=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
launcher="$root/dist/sentry/bin/sentry-sim"
if [[ ! -f "$launcher" || ! -x "$launcher" ]]; then
    printf '[run] Missing or non-executable launcher: %s. Run %s/build.bash first.\n' "$launcher" "$root" >&2
    exit 1
fi

exec "$launcher" --launch-config "$root/config/launch.yaml" --config "$root/config/simulation.yaml" "$@"
