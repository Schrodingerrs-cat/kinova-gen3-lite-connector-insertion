"""Port of Code/IBVS/ros2_iface/insert_servo.py to a 20 Hz controller. Inputs are only what the real servo has: the marker corners, the plug pixel x
(fingertip pair) and the tool pose from the joint encoders (FK). Output: camera-frame translation velocity (m/s); the tool orientation is held by the env.
Stages: look (measure plug x) -> pre (marker to the pre goal) -> ins (marker to the insertion goal, forward motion gated by sideways error) ->
push (2 mm pieces until the marker reaches the taught seated size; if the arm stops following: back 3 mm, ring search up to 4 mm)."""
import numpy as np
import ibvs_env as E
from ibvs_env import SET, F, LM, CX, CY, CTRL, CTRL_DT, T_TOOL_CV

R_TC = T_TOOL_CV[:3, :3]


def offset(c, goal_c, goal_side):
    """Camera translation (camera frame, m) that puts the marker at the goal: marker now minus goal, from centre and side (depth = f L / side)."""
    side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)])); ctr = c.mean(0)
    Z, Zg = F * LM / side, F * LM / goal_side
    p = lambda uv, z: np.array([(uv[0] - CX) / F * z, (uv[1] - CY) / F * z, z])
    return p(ctr, Z) - p(goal_c, Zg), side


class IBVS:
    def __init__(self, wire, seat_side, plug_u_nominal, speed=None, search_m=None):
        self.w = SET["wires"][wire]; self.seat = seat_side; self.plug_nom = plug_u_nominal; self.speed = speed or CTRL["speed_m_s"]
        self.search = CTRL["search_radius_m"] if search_m is None else search_m
        self.stage, self.lost, self.shift, self.buf, self.n, self.done, self.failed, self.engaged = "look", 0, 0.0, [], 0, False, None, False
        self.hist = []; self.sub = None

    def arrived(self, c, side, goal_c, goal_side):
        return bool(np.abs(c.mean(0) - goal_c).max() <= CTRL["tol_px"] and abs(side - goal_side) <= CTRL["tol_side_px"])

    def act(self, o):
        """returns camera-frame translation velocity (3,) in m/s"""
        z = np.zeros(3)
        if self.done or self.failed: return z
        tool = o["tool_T"]; pos = tool[:3, 3]
        if self.stage == "look":                                   # measure where the plug sits between the fingertips, arm still
            self.buf.append(o["plug_u"]); self.n += 1
            if self.n >= 15:
                shift = float(np.median(self.buf)) - self.plug_nom
                self.shift = shift if abs(shift) <= 25 else 0.0     # implausible shifts are ignored, as in the real servo
                self.stage = "pre"
            return z
        if not o["valid"]:
            self.lost += 1
            if self.lost > 6: self.failed = "marker lost"
            return z
        self.lost = 0; c = o["corners"]
        if self.stage in ("pre", "ins"):
            if self.stage == "pre": gc, gs = np.array(self.w["pre"]["c"], float), self.w["pre"]["side"]
            else: gc, gs = np.add(self.w["insert"]["c"], self.w["nudge_px"]) + np.array([self.shift, 0.0]), self.w["insert"]["side"]
            d, side = offset(c, gc, gs)
            if self.arrived(c, side, gc, gs):
                if self.stage == "pre": self.stage, self.hist = "ins", []
                else: self.start_push(tool, side)
                return z
            d_go = d.copy()
            if self.stage == "ins": d_go[2] *= float(np.clip(1.0 - np.linalg.norm(d[:2]) / CTRL["align_m"], 0.0, 1.0))      # align sideways first
            ng = float(np.linalg.norm(d_go))
            if ng < 1e-6: return z
            v = min(self.speed, max(0.01, 2.0 * ng)); cmd = d_go / ng * v
            self.hist.append((pos.copy(), tool[:3, :3] @ R_TC @ cmd)); self.hist = self.hist[-20:]          # position and commanded world velocity
            if len(self.hist) == 20:                                # arm must follow the commands over the last second; no force sensor, contact shows as not moving
                expected = sum(h[1] for h in self.hist) * CTRL_DT; moved = pos - self.hist[0][0]; ne = float(np.linalg.norm(expected))
                if ne > 0.004 and float(moved @ expected) / ne < 0.3 * ne:
                    if float(np.linalg.norm(d)) <= 0.015 and self.stage == "ins": self.start_push(tool, side)      # contact within 15 mm of the goal = at the entrance
                    else: self.failed = "blocked"
                    return z
            return cmd
        return self.push(o, tool, c)

    # ---------- push with ring search ----------
    def start_push(self, tool, side):
        self.stage = "push"; self.origin = tool[:3, 3].copy(); self.R_cam = tool[:3, :3] @ R_TC; self.z_hat = self.R_cam[:, 2]
        push = F * LM * (1.0 / side - 1.0 / self.seat)
        if push <= 0.0005: self.done = self.engaged = True; return
        self.limit = push + 0.010
        ring, rad = CTRL["ring_m"], self.search
        self.offs = [(0.0, 0.0)] + [(k * ring * np.cos(t), k * ring * np.sin(t)) for k in range(1, int(round(rad / ring)) + 1) for t in np.radians(np.arange(0, 360, 45))]
        self.i = -1; self.next_offset();

    def next_offset(self):
        self.i += 1
        if self.i >= len(self.offs): self.failed = "search exhausted"; return
        self.sub = "shift" if self.i else "piece"; self.cnt = 0; self.before = None

    def here(self, pos): return float((pos - self.origin) @ self.z_hat)

    def push(self, o, tool, c):
        pos = tool[:3, 3]; z = np.zeros(3); side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
        if self.sub == "shift":                                   # back out 3 mm and move to the next offset on the ring
            dx, dy = self.offs[self.i]; target = self.origin + self.R_cam @ np.array([dx, dy, -CTRL["retreat_m"]])
            err = (self.R_cam.T @ (target - pos)); n = float(np.linalg.norm(err))
            if n < 0.0006: self.sub, self.cnt, self.before = "piece", 0, None; return z
            return err / n * min(0.01, max(0.004, 2 * n))
        if self.sub == "piece":
            if self.before is None:
                self.before = pos.copy(); self.piece = min(CTRL["push_piece_m"], self.limit - self.here(pos)); self.nsteps = max(1, int(np.ceil(self.piece / (CTRL["push_speed_m_s"] * CTRL_DT))))
                if self.piece <= 0.0005: self.sub, self.cnt = "judge", 0; return z
            self.cnt += 1
            if self.cnt <= self.nsteps: return np.array([0.0, 0.0, CTRL["push_speed_m_s"]])
            if self.cnt <= self.nsteps + 5: return z                # rest, then judge from a fresh frame
            self.sub = "judge"
        if self.sub == "judge":
            moved = float(np.linalg.norm(pos - self.before)); stalled = moved < 0.5 * self.piece
            if side >= self.seat - 0.2: self.done = self.engaged = True; return z
            if stalled or self.here(pos) >= self.limit - 0.0005: self.next_offset(); return z
            self.sub, self.before, self.cnt = "piece", None, 0
        return z
