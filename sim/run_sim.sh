#!/usr/bin/env bash
# run_sim.sh - compile and run the self-checking testbench.
# Run from the project root:  bash sim/run_sim.sh
# Exits non-zero if the testbench reports a failure.
set -u
IV=${IVERILOG:-iverilog}
VV=${VVP:-vvp}
OUT=sim/dot4_mac_tb.vvp
LOG=sim/sim.log

mkdir -p sim
rm -f tb/dot4_mac.vcd

"$IV" -g2012 -Wall -o "$OUT" \
    rtl/dot4_mac.v rtl/d4_chan.v tb/dot4_mac_tb.v || exit 2

"$VV" "$OUT" | tee "$LOG"
grep -q "^PASS:" "$LOG" || { echo "SIMULATION FAILED"; exit 1; }
echo "simulation log: $LOG"
