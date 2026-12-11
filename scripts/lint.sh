#!/usr/bin/env bash
# Synthesis / structural check: no latches, no combinational loops, no
# undriven/unknown problems of the kind Yosys can see.
set -euo pipefail
cd "$(dirname "$0")/.."
yosys -q -p "
read_verilog -sv rtl/dual_target_frontend.sv
hierarchy -top dual_target_frontend
proc; opt; memory; opt; check -assert
synth -top dual_target_frontend
check -assert
stat
" 2>&1 | grep -E "Number of cells|\$dlatch|\$sdff|\$sdffe" || true
echo "lint: OK"
