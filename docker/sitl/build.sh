#!/usr/bin/env bash
# Compiles the sketches with the unmodified src/ of the library for the host.
# usage: build.sh <repository> <output folder> [patch files, applied to a copy of the repository]
set -euo pipefail
SRC=$1 OUT=$2 HERE=$(cd "$(dirname "$0")" && pwd)
shift 2
mkdir -p "$OUT/overlay/util"
if [ $# -gt 0 ]; then
    mkdir -p "$OUT/source"
    cp -r "$SRC/src" "$SRC/examples" "$SRC/extras" "$OUT/source/"
    SRC=$OUT/source
    for p in "$@"; do patch -s -p1 -d "$SRC" < "$p"; done
fi
# src/util/Print.h was removed from main, but nine sketches still include it.
[ -f "$SRC/src/util/Print.h" ] || cp "$SRC/extras/deprecated/util/Print.h" "$OUT/overlay/util/Print.h"
# -fno-rtti as in the Arduino core (Robot has virtual functions that are never defined).
FLAGS=(-std=gnu++17 -O2 -w -fpermissive -fno-rtti -I"$HERE" -I"$HERE/shim" -I"$SRC/src" -I"$OUT/overlay")
mkdir -p "$OUT/obj"
objs=()
for f in "$SRC"/src/{act,comm,robot,sense,util,state/nicla}/*.cpp "$HERE/sim.cpp"; do
    o=$OUT/obj/$(basename "$f" .cpp).o
    g++ "${FLAGS[@]}" -c "$f" -o "$o"
    objs+=("$o")
done
for s in Bicopter4full MultiRobotBicopter DiffController; do
    g++ "${FLAGS[@]}" "-DSKETCH=\"$SRC/examples/$s/$s.ino\"" "$HERE/flight.cpp" "${objs[@]}" -o "$OUT/$s"
done
g++ "${FLAGS[@]}" "$HERE/mixer.cpp" "${objs[@]}" -o "$OUT/mixer"
