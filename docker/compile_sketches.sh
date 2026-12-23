#!/usr/bin/env bash
# Compiles every example sketch for the XIAO ESP32S3 and prints one line per sketch.
# AS_IS=1       compile the repository unchanged. The default adds the missing src/util/Print.h
#               (a copy of extras/deprecated/util/Print.h) to a temporary copy of the library.
# SRC=<folder>  another copy of the repository.  FQBN=<board>  another board.
set -u
SRC=${SRC:-/home/blimp/BlimpSwarm}
FQBN=${FQBN:-esp32:esp32:XIAO_ESP32S3}
WORK=$(mktemp -d)
LIB=$WORK/BlimpSwarm
mkdir -p "$LIB"
cp -r "$SRC/src" "$SRC/examples" "$SRC/library.properties" "$LIB/"
if [ "${AS_IS:-0}" != 1 ] && [ ! -f "$LIB/src/util/Print.h" ]; then
    cp "$SRC/extras/deprecated/util/Print.h" "$LIB/src/util/Print.h"
    echo "[firmware] added src/util/Print.h from extras/deprecated"
fi
ok=0; bad=0
for dir in "$LIB"/examples/*/; do
    name=$(basename "$dir")
    log=$WORK/$name.log
    if arduino-cli compile -b "$FQBN" -j "${JOBS:-2}" --library "$LIB" "$dir" >"$log" 2>&1; then
        ok=$((ok + 1))
        echo "[firmware] OK   $name: $(grep -oE 'uses [0-9]+ bytes \([0-9]+%\)|Global variables use [0-9]+ bytes \([0-9]+%\)' "$log" | tr '\n' ' ')"
    else
        bad=$((bad + 1))
        echo "[firmware] FAIL $name: $(grep -m1 -E 'error:' "$log" | sed "s#$LIB/##")"
    fi
done
[ -n "${LOG_DIR:-}" ] && cp "$WORK"/*.log "$LOG_DIR"/
echo "[firmware] $ok sketches compile, $bad fail"
if [ "$bad" -eq 0 ]; then echo "[firmware] RESULT: PASS"; else echo "[firmware] RESULT: FAIL"; exit 1; fi
