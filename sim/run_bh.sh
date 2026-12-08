#!/bin/sh
# usage: sh run_bh.sh <rtl.sv> <test 0..13> <seed> [NTXN]
RTL=$1; T=$2; S=$3; N=${4:-40}
iverilog -g2012 -Pbridge_harness.TEST=$T -Pbridge_harness.NTXN=$N -o /tmp/bh_$T.vvp bridge_harness.sv $RTL 2>&1 | grep -v sorry | head -20
vvp /tmp/bh_$T.vvp +seed=$S | grep -E "^RESULT"
