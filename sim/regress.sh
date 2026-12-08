#!/bin/sh
# Runs every test in regress.list. usage: sh regress.sh [rtl_file]
# PASS = UVM_ERROR 0, UVM_FATAL 0 and no assertion failure line in the log.
RTL=${1:-../rtl/axi2apb_bridge.sv}
make comp RTL=$RTL || exit 1
printf "%-26s %-5s %-6s %-9s %-9s %s\n" TEST SEED STATUS UVM_ERR UVM_FATAL ASSERT_FAILS
grep -v '^#' regress.list | while read t seeds; do
  for s in $seeds; do
    make run TEST=$t SEED=$s RTL=$RTL > /dev/null 2>&1
    log=../logs/${t}_s${s}.log
    ue=$(grep 'UVM_ERROR :' $log | awk '{print $NF}');  ue=${ue:-NA}
    uf=$(grep 'UVM_FATAL :' $log | awk '{print $NF}');  uf=${uf:-NA}
    af=$(grep -ci 'assert.*fail\|failed assertion\|a_[a-z_]* *: *assertion' $log)
    st=FAIL; [ "$ue" = 0 ] && [ "$uf" = 0 ] && [ "$af" = 0 ] && st=PASS
    printf "%-26s %-5s %-6s %-9s %-9s %s\n" $t $s $st $ue $uf $af
  done
done
