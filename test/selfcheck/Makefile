# Self-check of test/pe_tb_lib.py against a stand-in DUT (no real RTL needed).
#   cd test/selfcheck && make -B
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
FST ?= -fst
SIM_BUILD = sim_build
VERILOG_SOURCES = $(PWD)/tb_selfcheck.v
TOPLEVEL = tb
COCOTB_TEST_MODULES = test_lib_selfcheck
# pe_tb_lib.py and test_lib_selfcheck.py live in test/
export PYTHONPATH := $(PWD)/..:$(PYTHONPATH)

include $(shell cocotb-config --makefiles)/Makefile.sim
