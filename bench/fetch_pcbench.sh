#!/bin/bash
# Fetch the PCBench boards (unrouted KiCad boards from open-source projects, with per-board
# results of Freerouting's own runs) from the Freerouting repository, pinned to one commit.
# ~2 GB; lands in bench/data/freerouting (not committed).
set -euo pipefail
PIN=d216f906bb8dd6aff21d2c5114db194d08bd1a0f   # freerouting master, 2026-09-30
here=$(cd "$(dirname "$0")" && pwd)
dst="$here/data/freerouting"
if [[ -d "$dst/scripts/benchmark/fixtures/PCBench" ]]; then
  echo "already fetched: $dst"
  exit 0
fi
mkdir -p "$here/data"
git clone --filter=blob:none --no-checkout https://github.com/freerouting/freerouting.git "$dst"
git -C "$dst" sparse-checkout set scripts/benchmark/fixtures/PCBench scripts/benchmark/results
git -C "$dst" checkout -q "$PIN"
echo "fetched $(ls "$dst/scripts/benchmark/fixtures/PCBench" | wc -l | tr -d ' ') boards into $dst"
