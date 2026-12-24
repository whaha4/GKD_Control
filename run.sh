#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
binary=./build/linux/x86_64/release/bubin
if [[ ! -x "$binary" ]]; then
    echo "Release binary missing. Build with: xmake f -c -y -m release --type=bubin && xmake -j6" >&2
    exit 1
fi
# Forward signals directly to the controller and use its shutdown sequence.
exec "$binary"
