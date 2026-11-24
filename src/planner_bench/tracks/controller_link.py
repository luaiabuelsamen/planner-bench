"""Talking to a UR controller (URSim or real) for the controller track: URScript over the primary/secondary
interface, joint targets and the controller's own streams over RTDE (Universal Robots' Python RTDE client).

Why RTDE servo streaming and not the ROS driver's trajectory interface: the quantity to compare is the controller's
commanded joint stream, which RTDE gives directly at the controller's cycle with the controller's own timestamps; the
ROS driver would add ros2_control's interpolation and its own timing on top, and the driver installed here
(ur_robot_driver 2.7.0, ur_client_library 1.9.0) predates the PolyScope X release of the simulator image. The servo
call is the one the ROS driver's control script makes: servoj(q, t=cycle, lookahead_time=0.03, gain=2000).
"""
from __future__ import annotations

import socket
import time

import numpy as np

LOOKAHEAD_S, GAIN = 0.03, 2000          # servoj parameters of the UR ROS driver's external-control script
FLAG_REG, Q_REG = 24, 24                # RTDE input registers used: int 24 (0 wait, 1 stream, 2 end), double 24..29
OUT = [("timestamp", "DOUBLE"), ("target_q", "VECTOR6D"), ("actual_q", "VECTOR6D"), ("target_qd", "VECTOR6D"),
       ("robot_mode", "INT32"), ("safety_status", "INT32"), ("runtime_state", "UINT32"), ("target_speed_fraction", "DOUBLE")]
SAFETY_NORMAL = 1                       # RTDE safety_status: 1 normal, 2 reduced, 3 protective stop, ...
SAFETY = {1: "normal", 2: "reduced", 3: "protective stop", 4: "recovery", 5: "safeguard stop", 6: "system emergency stop",
          7: "robot emergency stop", 8: "violation", 9: "fault", 10: "validate joint id", 11: "undefined safety mode"}


def stream_script(cycle):
    return f"""def pb_stream():
  while read_input_integer_register({FLAG_REG}) == 0:
    sync()
  end
  while read_input_integer_register({FLAG_REG}) == 1:
    q = [read_input_float_register({Q_REG}), read_input_float_register({Q_REG + 1}), read_input_float_register({Q_REG + 2}), read_input_float_register({Q_REG + 3}), read_input_float_register({Q_REG + 4}), read_input_float_register({Q_REG + 5})]
    servoj(q, 0, 0, {cycle!r}, {LOOKAHEAD_S!r}, {GAIN})
  end
  stopj(4.0)
end
"""


class Link:
    def __init__(self, host="127.0.0.1", rtde_port=30004, script_port=30002, frequency=500):
        import rtde.rtde as rtde
        self.host, self.script_port, self.frequency = host, script_port, frequency
        self.con = rtde.RTDE(host, rtde_port); self.con.connect()
        self.version = self.con.get_controller_version()
        self.con.negotiate_protocol_version()
        if not self.con.send_output_setup([n for n, _ in OUT], [t for _, t in OUT], frequency=frequency):
            raise RuntimeError("the controller refused the RTDE output recipe")
        names = [f"input_double_register_{Q_REG + i}" for i in range(6)] + [f"input_int_register_{FLAG_REG}"]
        self.inp = self.con.send_input_setup(names, ["DOUBLE"] * 6 + ["INT32"])
        if self.inp is None:
            raise RuntimeError("the controller refused the RTDE input recipe (registers in use by another client?)")
        if not self.con.send_start():
            raise RuntimeError("RTDE did not start")
        self.cycle = 1.0 / frequency

    def state(self):
        s = self.con.receive()
        if s is None:
            raise RuntimeError("RTDE connection lost")
        return s

    def set(self, q, flag):
        for i in range(6):
            setattr(self.inp, f"input_double_register_{Q_REG + i}", float(q[i]))
        setattr(self.inp, f"input_int_register_{FLAG_REG}", int(flag))
        self.con.send(self.inp)

    def script(self, text):
        with socket.create_connection((self.host, self.script_port), timeout=5) as s:
            s.sendall(text.encode() + b"\n")

    def move_to(self, q, timeout_s=60.0, tol=2e-3):
        """movej to q and wait (wall time) until the simulated arm is there and at rest."""
        self.script("movej([" + ", ".join(repr(float(x)) for x in q) + "], a=1.4, v=1.05)")
        t0 = time.time(); last = None
        while time.time() - t0 < timeout_s:
            s = self.state()
            last = np.abs(np.array(s.actual_q) - q).max()
            if last < tol and np.abs(s.target_qd).max() < 1e-4:
                return True
        raise RuntimeError(f"movej to the start did not arrive ({last:.4f} rad away after {timeout_s:g} s; safety {SAFETY.get(self.state().safety_status)})")

    def stream(self, plan_q, tail_s=1.0):
        """Send a 1 kHz plan as one servoj target per controller cycle, clocked by the controller's own cycles.
        Returns the recording: controller time from the first target sent, target_q, actual_q, safety status, runtime state."""
        from .controller import plan_at
        self.set(plan_q[0], 0)
        self.script(stream_script(self.cycle))
        for _ in range(int(0.3 * self.frequency)):                 # let the program start and wait in its first loop
            s = self.state()
        T = (len(plan_q) - 1) * 1e-3
        t0 = s.timestamp; rec = []
        self.set(plan_at(plan_q, [self.cycle])[0], 1)              # the target for the next cycle
        while True:
            s = self.state(); t = s.timestamp - t0
            rec.append((t, list(s.target_q), list(s.actual_q), int(s.safety_status), int(s.runtime_state), float(s.target_speed_fraction)))
            if t > T + tail_s or s.safety_status != SAFETY_NORMAL:
                break
            self.set(plan_at(plan_q, [t + self.cycle])[0], 1)
        self.set(plan_q[-1], 2)
        for _ in range(int(0.2 * self.frequency)):
            self.state()
        a = lambda i: np.array([r[i] for r in rec])
        return {"t": a(0), "target_q": a(1), "actual_q": a(2), "safety_status": a(3), "runtime_state": a(4), "speed_fraction": a(5)}

    def close(self):
        try:
            self.con.send_pause(); self.con.disconnect()
        except Exception:
            pass
