#!/usr/bin/env bash
# run_synth.sh - generic synthesis and structural assertions.
# Run from the project root:  bash sim/run_synth.sh
# Fails if yosys is missing, if the multiplier count assertion fails, or if a
# latch is inferred.
set -u
YS=${YOSYS:-yosys}
if ! command -v "$YS" >/dev/null 2>&1; then
  echo "yosys not found: synthesis NOT verified on this machine" >&2
  exit 3
fi
LOG=syn/synth.log
"$YS" -s syn/synth.ys > "$LOG" 2>&1
rc=$?
if [ $rc -ne 0 ]; then
  echo "SYNTHESIS/ASSERTION FAILED, see $LOG" >&2
  grep -E "ERROR|Assert|assert" "$LOG" | head -20 >&2
  exit 1
fi
grep -qE "Number of cells" "$LOG" || { echo "no statistics produced" >&2; exit 1; }
echo "SYNTHESIS OK (no latches, one multiplier), log: $LOG"
grep -A18 "Printing statistics" "$LOG" | tail -18
