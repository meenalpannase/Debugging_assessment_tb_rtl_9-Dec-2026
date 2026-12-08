"""Syntax/semantic check of the UVM testbench + RTL with the slang front-end (pip install pyslang).
usage: UVM_SRC=/path/to/uvm-core/src python3 slang_check.py [rtl.sv]
This is a compile check only; it does not simulate."""
import pyslang, sys
import os
root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
uvm = os.environ.get("UVM_SRC", "/tmp/uvm/uvm-core/src")   # Accellera uvm-core/src
rtl = sys.argv[1] if len(sys.argv) > 1 else f"{root}/rtl/axi2apb_bridge.sv"
args = ["slang", "-I", uvm, f"{uvm}/uvm_pkg.sv",
        f"{root}/tb/axi_if.sv", f"{root}/tb/apb_if.sv", f"{root}/tb/bridge_pkg.sv",
        rtl, f"{root}/tb/tb_top.sv", "--top", "tb_top", "--timescale", "1ns/1ps",
        "-Wno-unused", "--error-limit", "200"]
d = pyslang.driver.Driver()
d.addStandardArgs()
d.parseCommandLine(" ".join(args)); d.processOptions(); d.parseAllSources()
comp = d.createCompilation()
eng = d.diagEngine
client = pyslang.TextDiagnosticClient(); client.showColors(False)
eng.addClient(client)
n_err = 0
seen = set()
for diag in comp.getAllDiagnostics():
    sev = eng.getSeverity(diag.code, diag.location)
    if sev in (pyslang.DiagnosticSeverity.Error, pyslang.DiagnosticSeverity.Fatal):
        n_err += 1
        eng.issue(diag)
out = client.getString()
# only show diagnostics located in our files
import re
blocks = out.split("\n\n")
shown = 0
for b in blocks:
    if "amba_bridge_uvm" in b or "bridge_pkg" in b:
        print(b.strip()[:700]); print(); shown += 1
print("total errors:", n_err, "| in our files:", shown)
