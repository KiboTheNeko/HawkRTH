#!/usr/bin/env bash
# Run a command inside the build container, with this repository mounted at the same path.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
podman image exists hawk-ardupilot || podman build -t hawk-ardupilot "$root/firmware"
exec podman run --rm --network=host -v "$root:$root" -w "${HAWK_DIR:-$root}" -e HOME=/tmp -e CCACHE_DIR="$root/build/ccache" \
    -e PATH="$root/build/gcc-arm-none-eabi-10-2020-q4-major/bin:/usr/lib/ccache:/usr/local/bin:/usr/bin:/bin" \
    -e GIT_CONFIG_COUNT=1 -e GIT_CONFIG_KEY_0=safe.directory -e "GIT_CONFIG_VALUE_0=*" hawk-ardupilot "$@"
