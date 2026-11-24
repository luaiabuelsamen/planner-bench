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
       ("robot_mode", "INT32"), ("safety_status", "INT32"), ("runtime_state", "UINT32"), ("target_speed_fraction", "DOUBLE"),
       ("actual_TCP_pose", "VECTOR6D")]
ROBOT_MODE_RUNNING = 7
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

    def power_on(self, timeout_s=60.0):
        """Bring the robot to RUNNING with the controller's legacy primary-interface commands (there is no dashboard
        server without PolyScope). Returns the robot mode reached."""
        t0 = time.time()
        for cmd in ("power on", "brake release", "set robotmode run"):
            self.script(cmd)
            t1 = time.time()
            while time.time() - t1 < 4.0:
                s = self.state()
        while s.robot_mode != ROBOT_MODE_RUNNING and time.time() - t0 < timeout_s:
            s = self.state()
        return int(s.robot_mode)

    def ensure_normal(self, timeout_s=90.0):
        """Wait until the safety status is normal, sending the legacy unlock command every few seconds while it is
        not (a protective stop can only be unlocked some seconds after it happened). Returns (normal?, the statuses
        seen that were not normal)."""
        seen = set(); t0 = time.time(); last = 0.0
        while time.time() - t0 < timeout_s:
            s = self.state()
            if s.safety_status == SAFETY_NORMAL:
                if seen:                                             # back to normal: make sure the robot is running again
                    self.power_on(20.0)
                return True, sorted(SAFETY.get(x, str(x)) for x in seen)
            seen.add(int(s.safety_status))
            if time.time() - last > 3.0:
                self.script("set unlock protective stop"); last = time.time()
        return False, sorted(SAFETY.get(x, str(x)) for x in seen)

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
            if s.safety_status != SAFETY_NORMAL:
                raise RuntimeError(f"safety status {SAFETY.get(s.safety_status)} during the move to the start")
        raise RuntimeError(f"movej to the start did not arrive ({last:.4f} rad away after {timeout_s:g} s; safety {SAFETY.get(self.state().safety_status)})")

    def unfold(self):
        """When the controller refuses to move the arm from where it stands (a protective stop on any move of the
        base, shoulder or elbow): try single moves of wrist 1 and wrist 2 by 0.6 rad either way until one goes through.
        Returns the move that worked, e.g. 'wrist 1 by +0.6 rad', or None."""
        for j, d in ((3, 0.6), (3, -0.6), (4, 0.6), (4, -0.6)):
            self.ensure_normal(30.0)
            q = np.array(self.state().actual_q); q[j] += d
            try:
                self.move_to(q, timeout_s=30.0)
                return f"wrist {j - 2} by {d:+.1f} rad"
            except RuntimeError:
                continue
        return None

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
            rec.append((t, list(s.target_q), list(s.actual_q), int(s.safety_status), int(s.runtime_state), float(s.target_speed_fraction),
                        list(s.actual_TCP_pose)))
            if t > T + tail_s or s.safety_status != SAFETY_NORMAL:
                break
            self.set(plan_at(plan_q, [t + self.cycle])[0], 1)
        self.set(plan_q[-1], 2)
        for _ in range(int(0.2 * self.frequency)):
            self.state()
        a = lambda i: np.array([r[i] for r in rec])
        return {"t": a(0), "target_q": a(1), "actual_q": a(2), "safety_status": a(3), "runtime_state": a(4), "speed_fraction": a(5),
                "tcp_pose": a(6)}

    def program(self, plan_q, hold_s=0.5, tail_s=0.5, timeout_wall_s=600.0):
        """The same targets without a client in the loop: the plan, taken every controller cycle, written into one
        URScript program as one servoj call per cycle (then hold_s of holding the end), sent once and left to run.
        Returns the recording, with controller time from the first cycle in which the program is running."""
        from .controller import plan_at
        T = (len(plan_q) - 1) * 1e-3
        ts = np.arange(1, int(round((T + hold_s) / self.cycle)) + 1) * self.cycle
        lines = ["def pb_program():"] + ["  servoj([" + ",".join(f"{x:.6f}" for x in q) + f"],0,0,{self.cycle!r},{LOOKAHEAD_S!r},{GAIN})"
                                         for q in plan_at(plan_q, ts)] + ["  stopj(4.0)", "end", ""]
        text = "\n".join(lines)
        self.script(text)
        w0 = time.time(); rec = []; t0 = None; done = 0
        while time.time() - w0 < timeout_wall_s:
            s = self.state()
            if t0 is None:
                if s.runtime_state != 2:                       # not playing yet
                    continue
                t0 = s.timestamp
            t = s.timestamp - t0
            rec.append((t, list(s.target_q), list(s.actual_q), int(s.safety_status), int(s.runtime_state), float(s.target_speed_fraction),
                        list(s.actual_TCP_pose)))
            if s.safety_status != SAFETY_NORMAL:
                break
            if s.runtime_state != 2:
                done += 1
                if done * self.cycle > tail_s:
                    break
        if t0 is None:
            raise RuntimeError(f"the controller did not start the program ({len(text)} characters of URScript)")
        a = lambda i: np.array([r[i] for r in rec])
        return {"t": a(0), "target_q": a(1), "actual_q": a(2), "safety_status": a(3), "runtime_state": a(4), "speed_fraction": a(5),
                "tcp_pose": a(6), "script_chars": np.array(len(text))}

    def close(self):
        try:
            self.con.send_pause(); self.con.disconnect()
        except Exception:
            pass
