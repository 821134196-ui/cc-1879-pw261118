#!/usr/bin/env bash
# run_gl.sh - gate-level simulation of the synthesized netlist.
# Run from the project root:  bash sim/run_gl.sh
# Requires: yosys already run (syn/dot4_mac_generic.v) and Icarus Verilog.
# Uses the yosys generic-cell simulation models (simcells.v).
set -u
IV=${IVERILOG:-iverilog}
VV=${VVP:-vvp}
NET=syn/dot4_mac_generic.v
SIMCELLS=${SIMCELLS:-/usr/share/yosys/simcells.v}

if [ ! -f "$NET" ]; then
  echo "$NET missing: run simulation/synthesis first (bash sim/run_synth.sh)" >&2
  exit 3
fi
if [ ! -f "$SIMCELLS" ]; then
  echo "simcells.v not found at $SIMCELLS: gate-level simulation NOT verified" >&2
  exit 3
fi

"$IV" -g2012 -o sim/gl.vvp "$NET" "$SIMCELLS" tb/gl/dot4_mac_gl_tb.v || exit 2
"$VV" sim/gl.vvp | tee sim/gl.log
grep -q "^GL PASS:" sim/gl.log || { echo "GATE-LEVEL SIMULATION FAILED"; exit 1; }
echo "gate-level log: sim/gl.log"
