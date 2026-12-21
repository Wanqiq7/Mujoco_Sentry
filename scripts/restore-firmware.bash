#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
target="$root/firmware"
revision=$(<"$root/firmware.revision")
if [[ ! "$revision" =~ ^[0-9a-f]{40}$ ]]; then
    echo "Invalid firmware.revision" >&2
    exit 1
fi

if [[ ! -e "$target" && ! -L "$target" ]]; then
    git clone --no-checkout --depth=1 https://github.com/Wanqiq7/PLDX_Template_mc02.git "$target"
    if ! git -C "$target" cat-file -e "$revision^{commit}" 2>/dev/null; then
        git -C "$target" fetch --depth=1 origin "$revision"
    fi
    git -C "$target" switch --detach "$revision"
elif [[ ! -e "$target/.git" || "$(git -C "$target" rev-parse HEAD)" != "$revision" ]]; then
    echo "Expected firmware at $revision. Preserve the existing directory and move it aside before retrying." >&2
    exit 1
fi

cd "$target"
git submodule update --init --depth=1 -- Middlewares/Third_Party/LibXR
python3 tools/restore_modules.py
