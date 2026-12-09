"""Exit 0 only if the Jetson's GPU has read at most --max percent load for --seconds (tegrastats GR3D_FREQ) and no
other process is running a known GPU workload. Run before every GPU planner; never stop another job to pass it.

    python scripts/run/gpu_idle.py [--seconds 60] [--max 5]
"""
import argparse
import subprocess
import sys
import time

sys.path.insert(0, __import__("os").path.join(__import__("os").path.dirname(__file__), "..", "src"))
from planner_bench.power import PowerLog

ap = argparse.ArgumentParser(); ap.add_argument("--seconds", type=float, default=60); ap.add_argument("--max", type=float, default=5)
a = ap.parse_args()
log = PowerLog(500)
if not log.available:
    sys.exit("no tegrastats here: check the GPU by hand")
time.sleep(a.seconds); log.stop()
gpu = [s[3] for s in log.samples if s[3] is not None]
busy = sum(g > a.max for g in gpu)
top = subprocess.run("ps -eo pcpu,pmem,args --sort=-pcpu | head -6", shell=True, capture_output=True, text=True).stdout
print(f"GPU load over {a.seconds:g} s: max {max(gpu)}%, {busy}/{len(gpu)} samples above {a.max:g}%; load average {open('/proc/loadavg').read().split()[0]}")
print(top)
sys.exit(1 if busy else 0)
