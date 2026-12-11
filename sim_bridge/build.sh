#!/bin/bash
# Build the unmodified examples/lane_drive.cpp for the PC (WSL Ubuntu) against the
# fake QNX headers in fake_qnx/, linked to sim_link.cpp. Same flags as the QNX Makefile.
# Usage: build.sh [source tree with include/ and examples/ (default: this repo)] [output name]
# e.g. sources of another commit: git archive <commit> include examples | tar -x -C <dir>
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
src="${1:-$(dirname "$here")}"
name="${2:-lane_drive_sim}"
mkdir -p "$here/build"
g++ -std=gnu++17 -Wall -Wextra -Wpedantic -O2 -g \
    -I"$here/fake_qnx" -I"$src/include" $(pkg-config --cflags opencv4) \
    -o "$here/build/$name" "$src/examples/lane_drive.cpp" "$here/sim_link.cpp" \
    $(pkg-config --libs opencv4) -pthread
echo "built $here/build/$name from $src"
