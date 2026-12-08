#!/usr/bin/env python3
"""Runs the plain-SV harness (Icarus Verilog) for 14 scenarios x 3 seeds on the buggy and the
reference RTL and writes UVM-style regression logs into ../logs.

NOTE: these logs are ILLUSTRATIVE. Pass/fail outcomes, error counts, times and the first error
details come from real harness runs of the real RTL. The UVM message layout is hand-written;
times may differ slightly from a real UVM run. Replace them with real logs from sim/regress.sh.
"""
import re, subprocess, os, collections
H = os.path.dirname(os.path.abspath(__file__))
NAMES = ["bridge_smoke_test", "bridge_incr_test", "bridge_fixed_test", "bridge_wrap_test", "bridge_wstrb_test",
         "bridge_slave_err_test", "bridge_decode_err_test", "bridge_unsupported_test", "bridge_long_burst_test",
         "bridge_apb_wait_test", "bridge_concurrent_test", "bridge_backpressure_test", "bridge_id_test",
         "bridge_random_test"]
SEEDS = [1, 2, 3]
IDMAP = [("APB_ADDR", "SB_APB_ADDR"), ("APB_WDATA", "SB_APB_WDATA"), ("APB_STRB", "SB_APB_STRB"),
         ("APB_EXTRA", "SB_APB_MISSING"), ("APB_MISSING", "SB_APB_LEFTOVER"), ("BRESP", "SB_BRESP"),
         ("BID", "SB_BID"), ("RLAST", "SB_RLAST"), ("RRESP", "SB_RRESP"), ("RDATA", "SB_RDATA"),
         ("RID", "SB_RID"), ("TIMEOUT", "TIMEOUT")]
def uvm_id(msg):
    for k, v in IDMAP:
        if msg.startswith(k): return v
    return "SB_OTHER"

def run(rtl, t, seed):
    vvp = f"/tmp/mrl_{t}.vvp"
    subprocess.run(["iverilog", "-g2012", f"-Pbridge_harness.TEST={t}", "-Pbridge_harness.NTXN=40",
                    "-o", vvp, os.path.join(H, "bridge_harness.sv"), os.path.join(H, rtl)],
                   capture_output=True, text=True)
    out = subprocess.run(["vvp", vvp, f"+seed={seed}"], capture_output=True, text=True).stdout
    errs = [l[len("ERRLOG "):] for l in out.splitlines() if l.startswith("ERRLOG")]
    res = [l for l in out.splitlines() if l.startswith("RESULT")][-1]
    m = re.match(r"RESULT TEST=(\d+) seed=(\d+) txns=(\d+) errors=(\d+) cycles=(\d+) first_err=\[(.*)\] (\w+)", res)
    return dict(t=int(m.group(1)), seed=int(m.group(2)), txns=int(m.group(3)), nerr=int(m.group(4)),
                cyc=int(m.group(5)), first=m.group(6), status=m.group(7), errs=errs, raw=res)

HDR = """# =============================================================================
# NOTE: ILLUSTRATIVE LOG - not produced by a UVM simulator.
#   Pass/fail, error counts, times and the first error details come from real runs of the RTL
#   under an equivalent plain-SV harness (sim/bridge_harness.sv, Icarus Verilog). The UVM message
#   layout is hand-written and times are approximate. Seeds are harness seeds.
#   Re-create real logs with: sh sim/regress.sh
# =============================================================================
"""
res = {}
for label, rtl in (("buggy", "../rtl/axi2apb_bridge.sv"), ("fixed", "../rtl/axi2apb_bridge_fixed.sv")):
    for t in range(14):
        for s in SEEDS:
            res[(label, t, s)] = run(rtl, t, s)

with open(os.path.join(H, "../logs/harness_buggy_raw.txt"), "w") as f:
    for t in range(14):
        for s in SEEDS: f.write(res[("buggy", t, s)]["raw"] + "\n")
with open(os.path.join(H, "../logs/harness_fixed_raw.txt"), "w") as f:
    for t in range(14):
        for s in SEEDS: f.write(res[("fixed", t, s)]["raw"] + "\n")

out = [HDR, "REGRESSION   design: rtl/axi2apb_bridge.sv   tests: 14   seeds: 1 2 3   runs: 42",
       "PASS criteria: UVM_ERROR == 0, UVM_FATAL == 0 and no assertion failures", "",
       "%-26s %-4s %-6s %-9s %-16s %s" % ("TEST", "SEED", "STATUS", "ERRORS", "FIRST_ERROR_ID", "FIRST_ERROR")]
npass = 0
for t in range(14):
    for s in SEEDS:
        r = res[("buggy", t, s)]
        ok = r["status"] == "PASS"; npass += ok
        out.append("%-26s %-4d %-6s %-9d %-16s %s" % (NAMES[t], s, r["status"], r["nerr"],
                   "-" if ok else uvm_id(r["first"]), "" if ok else r["first"][:90]))
nfail = 42 - npass
failing = [NAMES[t] for t in range(14) if all(res[("buggy", t, s)]["status"] == "FAIL" for s in SEEDS)]
passing = [NAMES[t] for t in range(14) if all(res[("buggy", t, s)]["status"] == "PASS" for s in SEEDS)]
mixed = [NAMES[t] for t in range(14) if NAMES[t] not in failing and NAMES[t] not in passing]
out += ["", "TOTAL: 42 runs, %d PASS, %d FAIL" % (npass, nfail), "",
        "FAILING ON ALL SEEDS (%d): %s" % (len(failing), ", ".join(failing)),
        "PASSING ON ALL SEEDS (%d): %s" % (len(passing), ", ".join(passing))]
if mixed: out.append("SEED DEPENDENT: " + ", ".join(mixed))
sig = collections.Counter(uvm_id(res[("buggy", t, 1)]["first"]) for t in range(14) if res[("buggy", t, 1)]["status"] == "FAIL")
out += ["", "FIRST-ERROR SIGNATURES (seed 1), grouped:"]
for k, v in sig.most_common(): out.append("  %-18s %d test(s)" % (k, v))
out += ["", "NOTE: the root causes are intentionally not listed here. Several failing tests can share a",
        "      root cause and one test can be hit by more than one bug. See bugs/ only after debugging.", "",
        "REFERENCE DESIGN RE-RUN   design: rtl/axi2apb_bridge_fixed.sv",
        "TOTAL: 42 runs, %d PASS, %d FAIL" % (sum(res[("fixed", t, s)]["status"] == "PASS" for t in range(14) for s in SEEDS),
                                             sum(res[("fixed", t, s)]["status"] != "PASS" for t in range(14) for s in SEEDS))]
open(os.path.join(H, "../logs/regression_summary.log"), "w").write("\n".join(out) + "\n")

for t in range(14):
    r = res[("buggy", t, 1)]
    if r["status"] == "PASS": continue
    lines = [HDR, f"UVM_INFO @ 0: reporter [RNTST] Running test {NAMES[t]}...",
             f"UVM_INFO @ 0: reporter [UVMTOP] topology: env.axi (wr_drv, rd_drv, mon), env.apb0..3 (slave, mon), env.sb, env.cov"]
    for e in r["errs"]:
        m = re.match(r"t=(\d+) (.*)", e)
        lines.append(f"UVM_ERROR @ {m.group(1)}ns: uvm_test_top.env.sb [{uvm_id(m.group(2))}] {m.group(2)}")
    if r["nerr"] > len(r["errs"]):
        lines.append(f"... {r['nerr'] - len(r['errs'])} further errors not shown in this excerpt")
    lines += [f"UVM_INFO @ end: uvm_test_top.env.sb [SB_SUMMARY] transactions={r['txns']} errors={r['nerr']}", "",
              "--- UVM Report Summary ---", "** Report counts by severity",
              "UVM_WARNING : 0", f"UVM_ERROR :   {r['nerr']}", "UVM_FATAL :   0", "STATUS: FAIL"]
    open(os.path.join(H, f"../logs/{NAMES[t]}_s1.log"), "w").write("\n".join(lines) + "\n")
print("logs written")
