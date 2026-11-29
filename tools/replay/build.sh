#!/usr/bin/env bash
# Builds the PC replay tool from the same lib/ppg sources the firmware uses.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
mkdir -p "$root/.pio"
g++ -std=gnu++17 -O2 -Wall -Wextra -I "$root/lib/ppg/src" \
    "$root"/lib/ppg/src/*.cpp "$root/tools/replay/replay.cpp" -o "$root/.pio/replay"
echo "built $root/.pio/replay"
