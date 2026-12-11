#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
iverilog -g2012 -o /tmp/tb_dtf.vvp \
    rtl/dual_target_frontend.sv \
    tb/tb_dual_target_frontend.sv
vvp /tmp/tb_dtf.vvp
