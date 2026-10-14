#!/usr/bin/env bash
# CellGuard: compile the Nano firmware for every supported configuration and
# write the compiler log + Flash/RAM usage to build_reports/.
# Author: Yongho Ahn <nanhosoft@gmail.com>
#
# Requires arduino-cli with the arduino:avr core:
#   arduino-cli core update-index && arduino-cli core install arduino:avr@1.8.8
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CLI="${ARDUINO_CLI:-arduino-cli}"
OUT="$ROOT/build_reports"
mkdir -p "$OUT"
SUMMARY="$OUT/summary.txt"
{
  echo "CellGuard Nano firmware build report"
  echo "arduino-cli: $("$CLI" version | head -1)"
  "$CLI" core list | grep arduino:avr || true
  echo
} > "$SUMMARY"

build() {  # name fqbn [extra flags]
  local name="$1" fqbn="$2" flags="${3:-}"
  local log="$OUT/$name.log"
  echo "== $name ($fqbn) $flags" | tee -a "$SUMMARY"
  "$CLI" compile --fqbn "$fqbn" --warnings all --clean \
      --build-property "compiler.cpp.extra_flags=$flags" \
      --output-dir "$OUT/$name" "$ROOT/firmware/CellGuardNano" > "$log" 2>&1
  # Our sources must compile without warnings (core library warnings are ignored).
  if grep -E "CellGuardNano/.*warning" "$log"; then
    echo "warnings in project sources: see $log" | tee -a "$SUMMARY"
    exit 1
  fi
  grep -E "^(Sketch uses|Global variables use)" "$log" | tee -a "$SUMMARY"
}

build nano_optiboot   arduino:avr:nano:cpu=atmega328
build nano_oldboot    arduino:avr:nano:cpu=atmega328old
build nano_bench      arduino:avr:nano:cpu=atmega328 "-DCG_BENCH_BUILD=1"
echo "OK" | tee -a "$SUMMARY"
