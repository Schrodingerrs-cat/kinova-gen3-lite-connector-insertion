"""Sim of the real IBVS insertion setup. Starts at the fixed post-grasp joint pose; geometry comes from the real taught goals (assets/ibvs_setup.yaml).
Policy-visible information: joint encoders (q, dq, tool pose by FK), marker corners and the plug pixel x from the eye-in-hand camera. Nothing else.
Action: camera-frame translation velocity (3), tool orientation held by the low-level loop, like Code/IBVS/ros2_iface/insert_servo.py.
UNCALIBRATED: socket clearance (swept), hand DR ranges, plug pixel noise. Real: K, joint pose, taught goals, marker size, hand-eye."""
import os, yaml, numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
import scene, robot

HERE = os.path.dirname(os.path.abspath(__file__))
SET = yaml.safe_load(open(os.path.join(HERE, "assets/ibvs_setup.yaml")))
KC = SET["K"]; FX, FY, CX, CY, W, H = KC["fx"], KC["fy"], KC["cx"], KC["cy"], int(KC["W"]), int(KC["H"])
F = (FX + FY) / 2
LM = SET["marker_side_m"]; CTRL = SET["control"]
Q_PRE = np.radians(SET["q_pre_deg"])
WIRES = list(SET["wires"])
CLEARANCES = [float(x) for x in os.environ.get("VBRM_CLEARANCES", "0.0005").replace(":", ",").split(",")]
CTRL_DT, SUB, VMAX = 0.05, 50, 0.05
WALL_NORMAL_NOISE_DEG, WALL_DIST_NOISE = 1.0, 0.0015      # ASSUMED noise of the depth-plane wall fit and of the plug-to-wall distance (the real servo has fit_wall and clearance in ibvs/advance.py)
SOCK_NOISE = 1.0                                       # ASSUMED: pixel noise of the socket-plate detection (needs a real detector)
PX_NOISE, PLUG_NOISE = 0.65, 2.0                       # marker corner noise measured from 25 real runs; plug pixel noise is a guess
WELD_TC = float(os.environ.get("VBRM_WELD_TC", "0.001"))       # weld time constant: smaller = stiffer grip (a real pinch grip keeps the plug within ~1 deg under cable weight)
HAND_DR = dict(lat=0.002, prot=0.003, tilt=2.0, roll=2.0)           # plug in the gripper (m, deg): ASSUMED; real plug_x taught values differ by ~+-3 px (~1 mm) between wires, power sticks out ~10 mm more than aux (different connector)
BOARD_DR = dict(pos=0.002, rot=0.5)                    # wall is fixed and clamped: only session placement error
OBS_DR = dict(he_pos=0.003, he_rot=0.3, jnt_off=0.2, delay_p=0.3)   # hand-eye error (README: marker vs board hand-eye differ 4.2 mm / 0.16 deg), joint-read offset, frame delay
QLEAD = 0.06
T = lambda R, p: np.vstack([np.hstack([R, np.reshape(p, (3, 1))]), [0, 0, 0, 1]])
Rz90 = Rot.from_euler("z", 90, degrees=True).as_matrix()
T_EE_TOOL = T(Rz90, [0, 0, SET["tool_in_ee"]["z"]])
T_TOOL_CV = T(Rot.from_quat(SET["hand_eye"]["quat_xyzw"]).as_matrix(), SET["hand_eye"]["xyz"])      # tool -> camera optical (x right, y down, z forward)
D_CV = np.diag([1.0, -1.0, -1.0])                      # optical -> MuJoCo camera axes
B_AXES = np.c_[[1, 0, 0], [0, 0, 1], [0, -1, 0]]       # board axes (x right, y into wall, z up) written in optical axes


def px(uv, z): return np.array([(uv[0] - CX) / FX * z, (uv[1] - CY) / FY * z, z])


def wire_geometry(w):
    """From the taught entrance goal: nominal plug tip z in the tool frame, marker offset from the socket (board frame), seated side for power."""
    g = np.add(w["insert"]["c"], w["nudge_px"]); Z = F * LM / w["insert"]["side"]
    p_tool = T_TOOL_CV[:3, :3] @ px(g, Z) + T_TOOL_CV[:3, 3]
    z_tip = float(p_tool[2]); d = (T_TOOL_CV[:3, :3] @ B_AXES).T @ (p_tool - np.array([0, 0, z_tip]))
    return z_tip, float(d[0]), float(d[2])


# grasp the plug further back in the fingers (mm beyond the taught grasp) so it sticks out past the fingertips by more than its insertion depth.
# stall depths with the taught grasp (fingers hit the wall): usb ~12 mm of 15.3, aux ~5 of 19.1, power ~19.7 of 24; ASSUMED, to be replaced by a measured protrusion
GRASP_BACK = dict(aux=0.018, usb=0.008, power=0.009)
if os.environ.get("VBRM_GRASP_BACK"): GRASP_BACK = {k: float(v) for k, v in (x.split(":") for x in os.environ["VBRM_GRASP_BACK"].split("/"))}


def reteach(w, back):
    """re-teach the entrance goal in sim for a grasp `back` m further back: tool must stand `back` further from the wall for the tip to meet the socket entrance"""
    g = np.add(w["insert"]["c"], w["nudge_px"]); Z = F * LM / w["insert"]["side"]
    p_tool = T_TOOL_CV[:3, :3] @ px(g, Z) + T_TOOL_CV[:3, 3] + np.array([0.0, 0.0, back])
    p = T_TOOL_CV[:3, :3].T @ (p_tool - T_TOOL_CV[:3, 3])
    w["insert"]["c"] = [float(CX + FX * p[0] / p[2] - w["nudge_px"][0]), float(CY + FY * p[1] / p[2] - w["nudge_px"][1])]; w["insert"]["side"] = float(F * LM / p[2])


class IBVSEnv:
    def __init__(self, seed=0):
        self.rng = np.random.default_rng(seed)
        if not SET.get("_reteached"):
            for k, w in SET["wires"].items(): reteach(w, GRASP_BACK[k])
            SET["_reteached"] = True
        self.geo = {k: wire_geometry(v) for k, v in SET["wires"].items()}
        self.T_ee_cam = T_EE_TOOL @ T_TOOL_CV
        self.models = {(SET["wires"][k]["connector"], c): self._build(SET["wires"][k]["connector"], c) for k in WIRES for c in CLEARANCES}
        self.seat_side = {}
        for k, w in SET["wires"].items():                      # taught seated marker size
            Z = F * LM / w["insert"]["side"]
            self.seat_side[k] = F * LM / (Z - scene.CONN[w["connector"]]["depth"])   # simulated teaching from the connector depth: the real taught seated sizes (aux 104.0, usb 102.3) were taught on a board that yielded (marker grew ~1 mm for 5 mm of travel)

    def _build(self, conn, clr):
        spec = scene.build(conn, clr, robot=True, plug_pos=(0, 0.3, 0.1), cable=True, cable_len=0.30)
        ee = spec.body("end_effector_link")
        Rm = self.T_ee_cam[:3, :3] @ D_CV
        ee.add_camera(name="eih", pos=self.T_ee_cam[:3, 3], quat=Rot.from_matrix(Rm).as_quat()[[3, 0, 1, 2]], fovy=float(np.degrees(2 * np.arctan(H / 2 / FY))))
        ee.add_site(name="tip", pos=[0, 0, 0.05], size=[0.002, 0, 0]); ee.add_site(name="toolp", pos=[0, 0, SET["tool_in_ee"]["z"]], size=[0.002, 0, 0])
        spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, name="hold", name1="end_effector_link", name2="plug", objtype=mujoco.mjtObj.mjOBJ_BODY,
                          data=[0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1.0] + [0] * (mujoco.mjNEQDATA - 11), solref=[WELD_TC, 1], solimp=[0.95, 0.99, 0.001, 0.5, 2])
        for b in ["right_finger_prox_link", "right_finger_dist_link", "left_finger_prox_link", "left_finger_dist_link", "end_effector_link", "upper_wrist_link"]:
            spec.add_exclude(bodyname1=b, bodyname2="plug")
        m = spec.compile(); return m, mujoco.MjData(m)

    # ---------- geometry ----------
    def plug_T(self):
        b = self.m.body("plug").id; return T(self.d.xmat[b].reshape(3, 3), self.d.xpos[b])

    def board_T(self): return T(Rot.from_quat(self.d.mocap_quat[0][[1, 2, 3, 0]]).as_matrix(), self.d.mocap_pos[0])

    def socket_frame(self): return self.board_T() @ T(np.eye(3), [self.c["x"], 0, 0])

    def tip_in_socket(self):
        S, P = self.socket_frame(), self.plug_T()
        tip = np.linalg.inv(S) @ (P @ [0, self.c["tip_len"], 0, 1]); Rrel = S[:3, :3].T @ P[:3, :3]
        return tip[:3], float(np.degrees(np.arccos(np.clip(Rrel[1, 1], -1, 1))))

    def fk_tool(self, q):
        d2, m = self.d2, self.m; d2.qpos[:6] = q; mujoco.mj_kinematics(m, d2)
        b = m.body("end_effector_link").id; return T(d2.xmat[b].reshape(3, 3), d2.xpos[b]) @ T_EE_TOOL

    def _apply_dr(self, p):
        m, d = self.m, self.d; n = scene.CABLE["n"]
        for i in range(n):
            b = m.body(f"cable{i}").id
            m.jnt_stiffness[m.body_jntadr[b]] = p["cable_stiff"]; a = m.body_dofadr[b]; m.dof_damping[a:a + 3] = p["cable_damp"]
            k = p["cable_mass"] / n / m.body_mass[b]; m.body_mass[b] *= k; m.body_inertia[b] *= k
            for g in range(m.ngeom):
                if m.geom_bodyid[g] == b: m.geom_friction[g, 0] = p["cable_friction"]
        pb = m.body("plug").id
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == pb or m.body(m.geom_bodyid[g]).name in ("board", "world"): m.geom_friction[g, 0] = p["contact_friction"]
        mujoco.mj_setConst(m, d)

    def plug_u_nominal(self, wire):
        """pixel x of the plug tip for the nominal grasp at the post-grasp pose (what the real servo calls the taught plug_x)"""
        p = np.linalg.inv(T_TOOL_CV) @ np.r_[0, 0, self.geo[wire][0], 1]; return float(CX + FX * p[0] / p[2])

    # ---------- episode ----------
    def reset(self, wire=None, seed=None, clearance=None, obs_dr=1.0, dr=None, kappa=None):
        """kappa: curriculum difficulty in [0,1] scaling the plug-in-gripper, board and camera/encoder errors (1 = full randomisation; contact/cable randomisation unchanged)"""
        kappa = float(os.environ.get("VBRM_KAPPA", "1.0")) if kappa is None else kappa
        if seed is not None: self.rng = np.random.default_rng(seed)
        r = self.rng
        self.wire = wire or WIRES[r.integers(len(WIRES))]; w = SET["wires"][self.wire]; self.conn = w["connector"]; self.c = scene.CONN[self.conn]
        self.clr = clearance if clearance is not None else float(r.choice(CLEARANCES))
        self.m, self.d = self.models[(self.conn, self.clr)]; m, d = self.m, self.d; self.d2 = mujoco.MjData(m); mujoco.mj_resetData(m, d)
        z_tip, lx, up = self.geo[self.wire]
        # plug in the gripper: tip near the taught position, small lateral / protrusion / tilt variation
        Rh = Rot.from_euler("xy", r.uniform(-1, 1, 2) * HAND_DR["tilt"] * kappa, degrees=True).as_matrix() @ Rot.from_euler("y", r.uniform(-1, 1) * HAND_DR["roll"] * kappa, degrees=True).as_matrix()
        R0 = np.c_[[1, 0, 0], [0, 0, 1], [0, -1, 0]]
        lat = r.uniform(-1, 1, 2) * HAND_DR["lat"] * kappa; prot = r.uniform(-1, 1) * HAND_DR["prot"] * kappa; self.hand_true = np.r_[lat, prot]
        self.T_ee_plug = T_EE_TOOL @ T(Rh @ R0, [lat[0], lat[1], z_tip + prot - self.c["tip_len"]])
        qe = Rot.from_matrix(self.T_ee_plug[:3, :3]).as_quat()[[3, 0, 1, 2]]
        m.eq_data[m.equality("hold").id, 3:10] = np.r_[self.T_ee_plug[:3, 3], qe]
        m.site_pos[m.site("tip").id] = (self.T_ee_plug @ [0, self.c["tip_len"], 0, 1])[:3]
        self._apply_dr(dr or scene.sample_dr(r))
        # arm at the fixed post-grasp pose; board placed from the real start marker pixels (frontal wall)
        d.qpos[:6] = Q_PRE; self.q_cmd = Q_PRE.copy(); d.ctrl[:6] = Q_PRE; d.ctrl[6] = 0.80; mujoco.mj_forward(m, d)
        ee = m.body("end_effector_link").id; T_ee = T(d.xmat[ee].reshape(3, 3), d.xpos[ee]); T_w_cv = T_ee @ self.T_ee_cam
        sm = w["start_marker"]; Z = F * LM / sm["side"]; M = (T_w_cv @ np.r_[px(sm["c"], Z), 1])[:3]
        Rb = T_w_cv[:3, :3] @ B_AXES
        Rj = Rot.from_rotvec(np.radians(r.normal(0, BOARD_DR["rot"] * kappa, 3))).as_matrix(); Rb = Rb @ Rj
        S_w = M - Rb @ [lx, 0, up] + r.normal(0, BOARD_DR["pos"] * kappa, 3)
        B = S_w - Rb @ [self.c["x"], 0, 0]
        d.mocap_pos[0] = B; d.mocap_quat[0] = Rot.from_matrix(Rb).as_quat()[[3, 0, 1, 2]]; self.mk = (lx, up)
        Pw = T_ee @ self.T_ee_plug; adr = m.jnt_qposadr[m.body("plug").jntadr[0]]
        d.qpos[adr:adr + 7] = np.r_[Pw[:3, 3], Rot.from_matrix(Pw[:3, :3]).as_quat()[[3, 0, 1, 2]]]
        # observation-side errors
        s = obs_dr * kappa; cam = m.camera("eih").id; self.cam_nom = (m.cam_pos[cam].copy() if not hasattr(self, "_c0") else self._c0)
        key = (self.conn, self.clr)
        if not hasattr(self, "_cam0"): self._cam0 = {}
        if key not in self._cam0: self._cam0[key] = (m.cam_pos[cam].copy(), m.cam_quat[cam].copy())
        p0, q0 = self._cam0[key]
        m.cam_pos[cam] = p0 + r.normal(0, OBS_DR["he_pos"] * s, 3)
        m.cam_quat[cam] = (Rot.from_rotvec(np.radians(r.normal(0, OBS_DR["he_rot"] * s, 3))) * Rot.from_quat(q0[[1, 2, 3, 0]])).as_quat()[[3, 0, 1, 2]]
        self.jnt_off = np.radians(r.normal(0, OBS_DR["jnt_off"] * s, 6)); self.delay = bool(r.random() < OBS_DR["delay_p"] * min(s, 1.0)); self.last = None
        mujoco.mj_forward(m, d)
        for _ in range(1000): mujoco.mj_step(m, d)               # cable settles
        self.R_hold = self.fk_tool(d.qpos[:6] + self.jnt_off)[:3, :3].copy()
        self.t, self.prev_a, self.crossed, self.contact_angle, self.hold = 0, np.zeros(3), False, None, 0
        self.tool0 = self.fk_tool(d.qpos[:6] + self.jnt_off)
        return self.obs()

    # ---------- observation ----------
    def corners(self):
        m, d = self.m, self.d; B = self.board_T(); cam = m.camera("eih").id
        c, Rc = d.cam_xpos[cam], d.cam_xmat[cam].reshape(3, 3)
        lx, up = self.mk
        loc = np.array([[self.c["x"] + lx + sx * LM / 2, -0.0005, up + sz * LM / 2] for sx, sz in [(-1, 1), (1, 1), (1, -1), (-1, -1)]])
        P = (B @ np.c_[loc, np.ones(4)].T).T[:, :3]; pc = (P - c) @ Rc; depth = -pc[:, 2]
        uv = np.c_[CX + FX * pc[:, 0] / depth, CY - FY * pc[:, 1] / depth]
        ok = bool(np.all(depth > 0.05) and np.all((uv[:, 0] > 3) & (uv[:, 0] < W - 3) & (uv[:, 1] > 3) & (uv[:, 1] < H - 3)))
        if ok:
            ctr = P.mean(0); v = ctr - c; dist = np.linalg.norm(v); gid = np.zeros(1, dtype=np.int32)
            hit = mujoco.mj_ray(m, d, c, v / dist, None, 1, m.body("end_effector_link").id, gid); ok = hit < 0 or hit > dist - 0.004
        return uv, ok

    def plug_px(self):
        m, d = self.m, self.d; cam = m.camera("eih").id; Rc = d.cam_xmat[cam].reshape(3, 3)
        pc = ((self.plug_T() @ [0, self.c["tip_len"], 0, 1])[:3] - d.cam_xpos[cam]) @ Rc
        return float(CX + FX * pc[0] / -pc[2])

    def vis_points(self):
        """pixel of the plug tip and of the socket plate centre (the placeholder); the plate counts as seen if a point on its top edge is not hidden by the plug/gripper"""
        m, d = self.m, self.d; cam = m.camera("eih").id; Rc = d.cam_xmat[cam].reshape(3, 3); c = d.cam_xpos[cam]
        pr = lambda pt: (lambda pc: np.array([CX + FX * pc[0] / -pc[2], CY - FY * pc[1] / -pc[2]]))((pt - c) @ Rc)
        S = self.socket_frame(); sock = S[:3, 3]; edge = sock + S[:3, 2] * 0.012
        tip = (self.plug_T() @ [0, self.c["tip_len"], 0, 1])[:3]
        v = edge - c; dist = np.linalg.norm(v); gid = np.zeros(1, dtype=np.int32)
        hit = mujoco.mj_ray(m, d, c, v / dist, None, 1, m.body("end_effector_link").id, gid)
        uv_s = pr(sock); ok = bool((hit < 0 or hit > dist - 0.004) and 3 < uv_s[0] < W - 3 and 3 < uv_s[1] < H - 3)
        return pr(tip), uv_s, ok

    def wall_obs(self):
        """what the camera/depth gives about the wall: its normal (optical camera frame, pointing at the camera) and the plug tip's distance to the wall plane"""
        cam = self.m.camera("eih").id; Rc = self.d.cam_xmat[cam].reshape(3, 3); n = D_CV @ (Rc.T @ (-self.socket_frame()[:3, 1]))
        n = Rot.from_rotvec(np.radians(self.rng.normal(0, WALL_NORMAL_NOISE_DEG, 3))).as_matrix() @ n; tip, ang = self.tip_in_socket()
        return n / np.linalg.norm(n), float(-tip[1] + self.rng.normal(0, WALL_DIST_NOISE))

    def priv_state(self):
        """TRAINING ONLY (critic and reward): true tip pose in the socket frame, plug-board contact force, true grasp offsets"""
        m, d = self.m, self.d; tip, ang = self.tip_in_socket(); pb, bb = m.body("plug").id, m.body("board").id; f6 = np.zeros(6); force = 0.0
        for i in range(d.ncon):
            c = d.contact[i]; b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if {b1, b2} == {pb, bb}: mujoco.mj_contactForce(m, d, i, f6); force += abs(float(f6[0]))
        return np.r_[tip[0] * 1e3, tip[2] * 1e3, tip[1] * 1e3, ang, self.clr * 1e3, force, self.hand_true[0] * 1e3, self.hand_true[1] * 1e3, self.hand_true[2] * 1e3]

    def obs(self):
        uv, ok = self.corners(); uv = uv + self.rng.normal(0, PX_NOISE, uv.shape)
        wn, wd = self.wall_obs(); tip_uv, sock_uv, sock_ok = self.vis_points(); tip_uv = tip_uv + self.rng.normal(0, PLUG_NOISE, 2); sock_uv = sock_uv + self.rng.normal(0, SOCK_NOISE, 2)
        q = self.d.qpos[:6] + self.jnt_off; o = dict(wall_n=wn, wall_d=wd, tip_uv=tip_uv, sock_uv=sock_uv, sock_valid=sock_ok, corners=uv if ok else None, valid=ok, plug_u=self.plug_px() + self.rng.normal(0, PLUG_NOISE),
                                                  q=q.copy(), dq=self.d.qvel[:6].copy(), tool_T=self.fk_tool(q), prev_a=self.prev_a.copy())
        fresh = dict(corners=o["corners"], valid=o["valid"], plug_u=o["plug_u"])
        if self.delay and self.last is not None: o["corners"], o["valid"], o["plug_u"] = self.last["corners"], self.last["valid"], self.last["plug_u"]     # one-frame delay
        self.last = fresh; return o

    # ---------- step ----------
    def step(self, a):
        m, d = self.m, self.d; a = np.clip(a, -1, 1)
        T_tool = self.fk_tool(d.qpos[:6] + self.jnt_off)                  # encoders only
        v_w = T_tool[:3, :3] @ T_TOOL_CV[:3, :3] @ (a * VMAX)           # camera-frame translation -> base frame, nominal hand-eye
        rot_err = Rot.from_matrix(self.R_hold @ T_tool[:3, :3].T).as_rotvec()
        tw = np.r_[v_w, 2.0 * rot_err] * CTRL_DT                          # orientation held, like hold_R in the real servo
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jp, jr, m.site("toolp").id)
        J = np.vstack([jp, jr])[:, :6]; dq = J.T @ np.linalg.solve(J @ J.T + 4e-4 * np.eye(6), tw)
        vel = np.array(robot.VEL) * CTRL_DT; dq = dq * min(1.0, float(np.min(vel / np.maximum(np.abs(dq), 1e-12))))
        lo, hi = m.jnt_range[:6].T; lead = self.q_cmd + dq - d.qpos[:6]; lead *= min(1.0, QLEAD / max(float(np.abs(lead).max()), 1e-12))
        self.q_cmd = np.clip(d.qpos[:6] + lead, lo, hi); d.ctrl[:6] = self.q_cmd
        for _ in range(SUB): mujoco.mj_step(m, d)
        self.t += 1; self.prev_a = a
        tip, ang = self.tip_in_socket()
        if not self.crossed and tip[1] > 0.0: self.crossed = True; self.contact_angle = ang
        lat = float(np.hypot(tip[0], tip[2])); seated = tip[1] > self.c["depth"] - 0.0015 and lat < 0.0005 + self.clr and ang < 3.0      # lateral tolerance = clearance + 0.5 mm (= the original 1.0 mm rule at 0.5 mm clearance)
        self.hold = self.hold + 1 if seated else 0; success = self.hold >= 10
        ee = m.body("end_effector_link").id
        drift = np.linalg.norm(self.plug_T()[:3, 3] - (d.xpos[ee] + d.xmat[ee].reshape(3, 3) @ self.T_ee_plug[:3, 3])); bad = drift > 0.01 or not np.isfinite(d.qpos).all()
        timeout = self.t >= int(os.environ.get("VBRM_MAXSTEPS", "1200")); done = success or bad or timeout; rew = 0.0
        if done:
            th = self.contact_angle if self.contact_angle is not None else ang
            rew = float(success) - 0.3 * np.clip((th - 10.0) / 20.0, 0, 1)
        info = dict(success=success, bad=bad, timeout=timeout, depth_mm=tip[1] * 1e3, lat_mm=lat * 1e3, ang=ang, contact_angle=self.contact_angle)
        return self.obs(), rew, done, info
