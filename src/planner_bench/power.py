"""Board power and memory while a planner runs, from `tegrastats` on a Jetson (standard library only: this runs in
every planner's own environment).

tegrastats prints one line per interval with the board's input power (VDD_IN, in mW) and the RAM in use (which on a
Jetson includes GPU allocations: the memory is shared). Its own timestamp has one-second resolution, so each line is
stamped here when it arrives. Without tegrastats (any other machine) the log is empty and energy is reported as not
measured.
"""
from __future__ import annotations

import re
import shutil
import subprocess
import threading
import time

INTERVAL_MS = 100
_VDD = re.compile(r"VDD_IN (\d+)mW")
_RAM = re.compile(r"RAM (\d+)/(\d+)MB")
_GPU = re.compile(r"GR3D_FREQ (\d+)%")


def parse(line):
    """One tegrastats line -> (watts, ram_mb, gpu_percent), None where the field is missing."""
    v, r, g = _VDD.search(line), _RAM.search(line), _GPU.search(line)
    return (int(v.group(1)) / 1000.0 if v else None, int(r.group(1)) if r else None, int(g.group(1)) if g else None)


class PowerLog:
    def __init__(self, interval_ms=INTERVAL_MS):
        self.samples = []          # (unix time, watts, ram_mb, gpu_percent)
        self.proc = None
        exe = shutil.which("tegrastats")
        if not exe:
            return
        try:
            self.proc = subprocess.Popen([exe, "--interval", str(interval_ms)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        except OSError:
            return
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            w, ram, gpu = parse(line)
            if w is not None:
                self.samples.append((time.time(), w, ram, gpu))

    @property
    def available(self):
        return self.proc is not None

    def window(self, t0, t1):
        return [s for s in self.samples if t0 <= s[0] <= t1]

    def idle(self, seconds=3.0):
        """Sleep, then return (mean W, std W, mean RAM MB) over that time: the board's state before the planner loads."""
        if not self.available:
            return None, None, None
        t0 = time.time(); time.sleep(seconds); w = self.window(t0, time.time())
        if len(w) < 5:
            return None, None, None
        p = [s[1] for s in w]; m = sum(p) / len(p)
        ram = [s[2] for s in w if s[2] is not None]
        return m, (sum((x - m) ** 2 for x in p) / (len(p) - 1)) ** 0.5, (sum(ram) / len(ram) if ram else None)

    def stop(self):
        if self.proc:
            self.proc.terminate()


def peak_rss_mb():
    """Peak resident memory of this process (MB), from VmHWM. (getrusage's ru_maxrss is not used: on Linux a child
    starts with its parent's peak.) On a Jetson this leaves out GPU allocations; see the board RAM rise."""
    try:
        for line in open("/proc/self/status"):
            if line.startswith("VmHWM:"):
                return int(line.split()[1]) / 1024.0
    except OSError:
        pass
    import resource
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
