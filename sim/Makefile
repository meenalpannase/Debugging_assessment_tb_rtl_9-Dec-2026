# Flow for VCS (default), Questa or Xcelium. Run from this directory.
#   make comp [RTL=../rtl/axi2apb_bridge_fixed.sv]
#   make run TEST=bridge_wrap_test SEED=1
SIM  ?= vcs
RTL  ?= ../rtl/axi2apb_bridge.sv
TEST ?= bridge_smoke_test
SEED ?= 1
SRC   = ../tb/axi_if.sv ../tb/apb_if.sv ../tb/bridge_pkg.sv $(RTL) ../tb/tb_top.sv

comp:
	@mkdir -p ../logs
ifeq ($(SIM),vcs)
	vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps -debug_access+all -o simv $(SRC)
else ifeq ($(SIM),questa)
	vlog -sv -timescale 1ns/1ps -L uvm $(SRC)
else
	xrun -c -uvm -timescale 1ns/1ps -elaborate $(SRC)
endif

run:
ifeq ($(SIM),vcs)
	./simv +UVM_TESTNAME=$(TEST) +ntb_random_seed=$(SEED) -cm assert -l ../logs/$(TEST)_s$(SEED).log
else ifeq ($(SIM),questa)
	vsim -c -sv_seed $(SEED) +UVM_TESTNAME=$(TEST) -do "run -all; quit" -l ../logs/$(TEST)_s$(SEED).log tb_top
else
	xrun -R -uvm +UVM_TESTNAME=$(TEST) -svseed $(SEED) -l ../logs/$(TEST)_s$(SEED).log
endif

clean:
	rm -rf simv* csrc work xcelium.d *.log ucli.key vc_hdrs.h DVEfiles
