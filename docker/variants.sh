#!/usr/bin/env bash
# The pickup table of docker/REPLICATION_LOG.md (40 seeds, reported only, simulated blimp).
# Run: docker run --rm blimpswarm:demo bash /blimpswarm/docker/variants.sh
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
WORK=$(mktemp -d)
bash "$ROOT/docker/sitl/build.sh" "$ROOT" "$WORK/patch1" "$ROOT"/docker/patches/01-*.patch
bash "$ROOT/docker/sitl/build.sh" "$ROOT" "$WORK/patch2" "$ROOT"/docker/patches/02-*.patch
table() { python3 "$ROOT/docker/sitl/run_sitl.py" --pickup-only --seeds 40 --bins "$1"; }
echo "== released";                      table /opt/sitl
echo "== patch 1, detected()";           table "$WORK/patch1"
echo "== patch 2, camera offset";        table "$WORK/patch2"
echo "== both patches";                  table /opt/sitl_patched
echo "== released, WIRING=numbers";      WIRING=numbers table /opt/sitl
