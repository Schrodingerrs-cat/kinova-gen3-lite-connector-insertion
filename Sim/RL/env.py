"""Insertion env: Gen3 Lite holds a connector head (welded, pose randomised), wrist camera sees a marker above each socket.
Task: servo to the socket and insert. Frames: world z-up metres. Plug frame: +y = insertion direction, x = thin side.
UNCALIBRATED (see OBJECTIVE_AND_GATES.md): marker height above socket, intrinsics (fx from IBVS README: 1 px ~ 0.4 mm at 18 cm)."""
import os, numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
import scene, robot
try:
    import cv2
except ImportError:
    cv2 = None

CONNS = list(scene.CONN)
NSCALE = float(os.environ.get("VBRM_NOISE_SCALE", "1"))                  # stress test: multiplies all sensing noise levels
W, H, FX = 848, 480, 494.0                       # IBVS image size; fx from taught goals: marker 103 px at ~144 mm (1 px = 1.4 mm in depth)
MARKER, MARKER_UP = scene.MARKER, scene.MARKER_UP   # 30 mm marker (insertion_refs.yaml), ~50 mm above socket: UNCALIBRATED, matches camera offset in tool y
HE_P, HE_Q = [-0.0080293, -0.0495603, -0.0909769], [0.0097493, -0.0046708, -0.0127007, 0.9998609]  # Code/Calibration/calibration.yaml
CTRL_DT, SUB = 0.05, 50                          # 20 Hz policy, 1 kHz physics
OBS_DR = dict(he_pos=0.005, he_rot=1.0, jnt_off=0.3, delay_p=0.3)   # hand-eye err (m, deg), joint-read offset (deg), P(extra 1-step delay); px noise below is measured
_s = MARKER / 2
OBJ_PTS = np.array([[-_s, _s, 0], [_s, _s, 0], [_s, -_s, 0], [-_s, -_s, 0]], np.float64)               # marker corners, marker frame (x right, y up, z out of the wall)
K_CAM = np.array([[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1.0]])
R_MS = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)                                              # socket axes (x right, y into wall, z up) in marker coordinates
P_MS = np.array([0, -MARKER_UP, -0.0005])                                                              # socket origin relative to marker centre, marker coordinates
D_CV = np.diag([1.0, -1.0, -1.0])                                                                       # MuJoCo camera frame -> OpenCV camera frame
ORIENT_NOISE_DEG = float(os.environ.get("VBRM_ORIENT_NOISE", "1.0")) * NSCALE                           # assumed plug-orientation measurement noise: UNCALIBRATED, needs a real detector
DEPTH_NOISE = float(os.environ.get("VBRM_DEPTH_NOISE_MM", "1.5")) / 1000 * NSCALE                             # m, assumed D405 depth noise at 15-35 cm: UNCALIBRATED
PX_NOISE, TIP_NOISE = 0.65 * NSCALE, 2.0 * NSCALE                  # marker corner noise from 25 real runs (0.65 px); fingertip/plug-tip detector noise is a guess
QLEAD = 0.06                                     # rad, max command lead over the measured joint angle (effort limits cap the force)
VMAX, WMAX = 0.06, 0.35                          # m/s, rad/s at |action|=1
CLEARANCE = float(os.environ.get("VBRM_CLEARANCE", "0.0005"))   # socket clearance per side (m): UNCALIBRATED, swept in the robustness map
BOARD_DR_WIDE = dict(pos=(0.03, 0.02, 0.03), yaw=15.0, pitch=8.0, roll=8.0)   # stress test only
BOARD_DR_NARROW = dict(pos=(0.01, 0.01, 0.01), yaw=3.0, pitch=2.0, roll=2.0)  # clamped board, session-to-session placement: an assumption, measure it
BOARD_DR = BOARD_DR_WIDE if os.environ.get("VBRM_BOARD") == "wide" else BOARD_DR_NARROW
NORMAL_NOISE_DEG = float(os.environ.get("VBRM_NORMAL_NOISE", "1.0")) * NSCALE                           # assumed depth-plane-fit wall normal noise: UNCALIBRATED
HAND_DR = dict(lat=0.004, z=(0.045, 0.065), tilt=8.0, roll=8.0)          # plug-in-hand randomisation: always the head, never the cable; roll kept near nominal so the camera stays above the plug
ANGLE_PEN = dict(free=10.0, full=30.0, max=0.3)                          # deduct up to 0.3 when contact angle goes 10 -> 30 deg
T = lambda R, p: np.vstack([np.hstack([R, np.reshape(p, (3, 1))]), [0, 0, 0, 1]])
Rz90 = Rot.from_euler("z", 90, degrees=True).as_matrix()


class InsertEnv:
    def __init__(self, seed=0):
        self.rng = np.random.default_rng(seed)
        self.T_ee_tool = T(Rz90, [0, 0, 0.130])
        self.T_tool_cam = T(Rot.from_quat(HE_Q).as_matrix() @ Rot.from_euler("x", 180, degrees=True).as_matrix(), HE_P)
        self.T_ee_cam = self.T_ee_tool @ self.T_tool_cam
        self.clrs = [float(x) for x in os.environ.get("VBRM_CLEARANCES", str(CLEARANCE)).replace(":", ",").split(",")]   # clearance DR: one compiled model per value
        self.models = {(c, k): self._build(c, k) for c in CONNS for k in self.clrs}
        self.q_home = None
        self.cam_pos0 = {c: None for c in CONNS}
        self.T_ee_plug = self.T_ee_tool @ T(np.c_[[1, 0, 0], [0, 0, 1], [0, -1, 0]], [0, 0, 0.05])   # nominal hand pose, only used to find home

    def _build(self, conn, clr):
        spec = scene.build(conn, clr, robot=True, plug_pos=(0, 0.3, 0.1), cable=True, cable_len=0.30)
        ee = spec.body("end_effector_link")
        q = Rot.from_matrix(self.T_ee_cam[:3, :3]).as_quat()[[3, 0, 1, 2]]
        ee.add_camera(name="eih", pos=self.T_ee_cam[:3, 3], quat=q, fovy=np.degrees(2 * np.arctan(H / 2 / FX)))
        ee.add_site(name="tip", pos=[0, 0, 0.05], size=[0.002, 0, 0])
        spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, name="hold", name1="end_effector_link", name2="plug", objtype=mujoco.mjtObj.mjOBJ_BODY,
                          data=[0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1.0] + [0] * (mujoco.mjNEQDATA - 11), solref=[0.004, 1])
        for b in ["right_finger_prox_link", "right_finger_dist_link", "left_finger_prox_link", "left_finger_dist_link", "end_effector_link", "upper_wrist_link"]:
            spec.add_exclude(bodyname1=b, bodyname2="plug")
        m = spec.compile()
        return m, mujoco.MjData(m)

    # ---------- geometry helpers ----------
    def plug_T(self):
        d, m = self.d, self.m
        b = m.body("plug").id
        return T(d.xmat[b].reshape(3, 3), d.xpos[b])

    def board_T(self):
        return T(Rot.from_quat(self.d.mocap_quat[0][[1, 2, 3, 0]]).as_matrix(), self.d.mocap_pos[0])

    def socket_frame(self):
        """socket frame in world: origin at wall surface at socket, +y = insertion axis"""
        return self.board_T() @ T(np.eye(3), [self.c["x"], 0, 0])

    def tip_in_socket(self):
        """plug tip position in the socket frame (depth along +y), plug axis angle (deg), roll error (deg)"""
        S, P = self.socket_frame(), self.plug_T()
        tip = np.linalg.inv(S) @ (P @ [0, self.c["tip_len"], 0, 1])
        Rrel = S[:3, :3].T @ P[:3, :3]
        ang = np.degrees(np.arccos(np.clip(Rrel[1, 1], -1, 1)))
        roll = np.degrees(abs(Rot.from_matrix(Rrel).as_euler("YXZ")[0]))
        return tip[:3], ang, roll

    # ---------- IK ----------
    def ik(self, target_T, q0, iters=300):
        m, d2 = self.m, self.d2
        sid, ee = m.site("tip").id, m.body("end_effector_link").id
        q = q0.copy(); lo, hi = m.jnt_range[:6].T
        for _ in range(iters):
            d2.qpos[:6] = q; mujoco.mj_kinematics(m, d2); mujoco.mj_comPos(m, d2)
            R, p = d2.xmat[ee].reshape(3, 3) @ self.T_ee_plug[:3, :3], d2.site_xpos[sid]   # site orientation is not used by MuJoCo kinematics
            e = np.r_[target_T[:3, 3] - p, Rot.from_matrix(target_T[:3, :3] @ R.T).as_rotvec()]
            if np.linalg.norm(e[:3]) < 3e-4 and np.linalg.norm(e[3:]) < 2e-3: return q, True
            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d2, jp, jr, sid)
            J = np.vstack([jp, jr])[:, :6]
            q = np.clip(q + 0.7 * J.T @ np.linalg.solve(J @ J.T + 4e-4 * np.eye(6), e), lo, hi)
        return q, False

    def _apply_dr(self, p):
        m, d = self.m, self.d
        n = scene.CABLE["n"]
        for i in range(n):
            b = m.body(f"cable{i}").id
            m.jnt_stiffness[m.body_jntadr[b]] = p["cable_stiff"]
            a = m.body_dofadr[b]; m.dof_damping[a:a + 3] = p["cable_damp"]
            k = p["cable_mass"] / n / m.body_mass[b]
            m.body_mass[b] *= k; m.body_inertia[b] *= k
            for g in range(m.ngeom):
                if m.geom_bodyid[g] == b: m.geom_friction[g, 0] = p["cable_friction"]
        pb = m.body("plug").id
        for g in range(m.ngeom):                                     # plug, board, fingers: contact friction
            if m.geom_bodyid[g] == pb or m.body(m.geom_bodyid[g]).name in ("board", "world"): m.geom_friction[g, 0] = p["contact_friction"]
        mujoco.mj_setConst(m, d)

    def pose_ok(self, q):
        m, d2 = self.m, self.d2; lo, hi = m.jnt_range[:6].T
        d2.qpos[:6] = q; mujoco.mj_kinematics(m, d2); mujoco.mj_comPos(m, d2)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d2, jp, jr, m.site("tip").id)
        return bool(np.linalg.svd(np.vstack([jp, jr])[:, :6])[1].min() > 0.08 and np.minimum(q - lo, hi - q).min() > 0.25)

    def path_check(self, n=12):
        """analysis only (not used to filter starts): can the arm follow a straight tip path from the start pose to the socket entrance without a joint-limit/singularity violation or a robot-vs-static collision?"""
        q, P0, S = self.start_info; m, d2 = self.m, self.d2
        robot_b = {m.body(nm).id for nm in ("end_effector_link", "right_finger_prox_link", "right_finger_dist_link", "left_finger_prox_link", "left_finger_dist_link", "upper_wrist_link", "lower_wrist_link", "forearm_link", "arm_link", "shoulder_link")}
        static = {0, m.body("board").id}
        from scipy.spatial.transform import Slerp
        sl = Slerp([0, 1], Rot.from_matrix(np.stack([P0[:3, :3], S[:3, :3]])))
        for t in np.linspace(0, 1, n):
            tip_start = P0[:3, 3] + P0[:3, :3] @ [0, self.c["tip_len"], 0]                          # IK target is the plug TIP point
            Tw = T(sl(t).as_matrix(), (1 - t) * tip_start + t * S[:3, 3])
            q, ok = self.ik(Tw, q, iters=80)
            if not ok: return False, "ik"
            if not self.pose_ok(q): return False, "limit_or_singular"
            d2.qpos[:6] = q; mujoco.mj_forward(m, d2)
            if any((m.geom_bodyid[c.geom1] in robot_b and m.geom_bodyid[c.geom2] in static) or (m.geom_bodyid[c.geom2] in robot_b and m.geom_bodyid[c.geom1] in static) for c in d2.contact[:d2.ncon]): return False, "collision"
        return True, "ok"

    def robot_contacts(self):
        """robot links touching floor/board (cable and plug may touch)"""
        m, d = self.m, self.d
        robot_b = {m.body(n).id for n in ("end_effector_link", "right_finger_prox_link", "right_finger_dist_link", "left_finger_prox_link", "left_finger_dist_link", "upper_wrist_link", "lower_wrist_link", "forearm_link", "arm_link", "shoulder_link")}
        static = {0, m.body("board").id}
        return any((m.geom_bodyid[c.geom1] in robot_b and m.geom_bodyid[c.geom2] in static) or (m.geom_bodyid[c.geom2] in robot_b and m.geom_bodyid[c.geom1] in static) for c in d.contact[:d.ncon])

    def home(self):
        """comfortable pose: plug horizontal, plug z up (camera above), well inside limits; cached"""
        if self.q_home is not None: return self.q_home
        f = os.path.join(robot.HERE, "assets/q_home.npy")
        if os.path.exists(f): self.q_home = np.load(f); return self.q_home
        m, d2 = self.m, self.d2; lo, hi = m.jnt_range[:6].T; ee = m.body("end_effector_link").id; rng = np.random.default_rng(0); best, bs = None, -1
        for _ in range(60000):
            q = rng.uniform(lo + 0.4, hi - 0.4); d2.qpos[:6] = q; mujoco.mj_kinematics(m, d2)
            R = d2.xmat[ee].reshape(3, 3) @ self.T_ee_plug[:3, :3]; p = d2.site_xpos[m.site("tip").id]
            if abs(R[2, 1]) < 0.05 and R[2, 2] > 0.97 and 0.25 < np.hypot(p[0], p[1]) < 0.5 and 0.12 < p[2] < 0.22 and self.pose_ok(q):
                mujoco.mj_comPos(m, d2); s = np.min(np.minimum(q - lo, hi - q))
                if s > bs: best, bs = q.copy(), s
        if best is None: raise RuntimeError("no comfortable home pose")
        self.q_home = best; np.save(f, best); return best

    # ---------- episode ----------
    def reset(self, conn=None, seed=None, dr=None, start=None, obs_dr=1.0, clearance=None):
        """obs_dr: scale of observation-side randomisation (0 = off, 1 = nominal, 2 = shifted test)"""
        self.obs_scale = obs_dr; self.clr_req = clearance
        if seed is not None: self.rng = np.random.default_rng(seed)
        for _ in range(10):                                          # resample unreachable starts
            o = self._reset(conn, dr, start)
            if self.ok_reset: return o
        raise RuntimeError("no reachable start found")

    def _reset(self, conn, dr, start):
        r = self.rng
        self.conn = conn or CONNS[r.integers(3)]; self.c = scene.CONN[self.conn]
        self.clr = self.clr_req if self.clr_req is not None else float(r.choice(self.clrs))
        self.m, self.d = self.models[(self.conn, self.clr)]; self.d2 = mujoco.MjData(self.m); m, d = self.m, self.d
        cam_ = m.camera("eih").id; key = (self.conn, self.clr)
        if self.cam_pos0.get(key) is None: self.cam_pos0[key] = (m.cam_pos[cam_].copy(), m.cam_quat[cam_].copy())
        self.cam_pos0_, self.cam_quat0_ = self.cam_pos0[key]
        mujoco.mj_resetData(m, d)
        # board pose DR: rotate about board centre
        bp = r.uniform(-1, 1, 3) * BOARD_DR["pos"]
        br = Rot.from_euler("zxy", [r.uniform(-1, 1) * BOARD_DR["yaw"], r.uniform(-1, 1) * BOARD_DR["pitch"], r.uniform(-1, 1) * BOARD_DR["roll"]], degrees=True)
        d.mocap_pos[0] = scene.BOARD_P0 + bp; d.mocap_quat[0] = br.as_quat()[[3, 0, 1, 2]]
        # plug in hand DR (head held between the pads: origin near the pads, axis along approach)
        roll = r.uniform(-1, 1) * HAND_DR["roll"]
        Rh = Rot.from_euler("z", r.uniform(-1, 1) * HAND_DR["tilt"], degrees=True).as_matrix() @ Rot.from_euler("x", r.uniform(-1, 1) * HAND_DR["tilt"], degrees=True).as_matrix()
        R0 = np.c_[[1, 0, 0], [0, 0, 1], [0, -1, 0]]                     # plug x->tool x, plug y->tool z
        R_tool_plug = Rh @ R0 @ Rot.from_euler("y", roll, degrees=True).as_matrix()
        p_tool_plug = [r.uniform(-1, 1) * HAND_DR["lat"], r.uniform(-1, 1) * HAND_DR["lat"], r.uniform(*HAND_DR["z"])]
        self.T_ee_plug = self.T_ee_tool @ T(R_tool_plug, p_tool_plug)
        qe = Rot.from_matrix(self.T_ee_plug[:3, :3]).as_quat()[[3, 0, 1, 2]]
        m.eq_data[m.equality("hold").id, 3:10] = np.r_[self.T_ee_plug[:3, 3], qe]
        sid = m.site("tip").id
        m.site_pos[sid] = (self.T_ee_plug @ [0, self.c["tip_len"], 0, 1])[:3]
        m.site_quat[sid] = qe
        self.dr = dr or scene.sample_dr(r)
        self._apply_dr(self.dr)
        # start: comfortable arm pose first, board placed relative to the plug, then check the entrance is reachable
        lo, hi = m.jnt_range[:6].T
        q = np.clip(self.home() + r.normal(0, 0.25, 6), lo + 0.3, hi - 0.3)
        d2 = self.d2; d2.qpos[:6] = q; mujoco.mj_kinematics(m, d2); ee = m.body("end_effector_link").id
        Pw0 = T(d2.xmat[ee].reshape(3, 3), d2.xpos[ee]) @ self.T_ee_plug
        dist = r.uniform(0.15, 0.25) if start is None else start   # real pre-insertion: marker 353 mm vs 144 mm at entrance
        lat = r.uniform(-1, 1, 2) * 0.04
        Rb = Rot.from_euler("zxy", [r.uniform(-1, 1) * BOARD_DR["yaw"], r.uniform(-1, 1) * BOARD_DR["pitch"], r.uniform(-1, 1) * BOARD_DR["roll"]], degrees=True).as_matrix()
        S = Pw0 @ T(Rb, [lat[0], self.c["tip_len"] + dist, lat[1]])           # socket frame (entrance), +y = insertion axis
        B = S @ T(np.eye(3), [-self.c["x"], 0, 0])                          # board frame
        d.mocap_pos[0] = B[:3, 3]; d.mocap_quat[0] = Rot.from_matrix(B[:3, :3]).as_quat()[[3, 0, 1, 2]]
        self.start_info = (q.copy(), Pw0.copy(), S.copy())
        qe_, ok = self.ik(S, q)                                              # entrance reachable from here?
        self.ok_reset = ok and self.pose_ok(qe_) and self.pose_ok(q)
        d.qpos[:6] = q; self.q_cmd = q.copy(); d.ctrl[:6] = q; d.ctrl[6] = 0.80
        mujoco.mj_forward(m, d)
        ee = m.body("end_effector_link").id
        Pw = T(d.xmat[ee].reshape(3, 3), d.xpos[ee]) @ self.T_ee_plug
        pj = m.body("plug").jntadr[0]; adr = m.jnt_qposadr[pj]
        d.qpos[adr:adr + 7] = np.r_[Pw[:3, 3], Rot.from_matrix(Pw[:3, :3]).as_quat()[[3, 0, 1, 2]]]
        for _ in range(1000): mujoco.mj_step(m, d)               # let the cable settle
        self.t, self.prev_a, self.crossed, self.contact_angle, self.hold, self.push = 0, np.zeros(6), False, None, 0, False
        s = self.obs_scale; cam = m.camera("eih").id                 # hand-eye error, joint-read offset, frame delay
        m.cam_pos[cam] = self.cam_pos0_ + r.normal(0, OBS_DR["he_pos"] * s, 3)
        dr_rot = Rot.from_rotvec(np.radians(r.normal(0, OBS_DR["he_rot"] * s, 3))); m.cam_quat[cam] = (dr_rot * Rot.from_quat(self.cam_quat0_[[1, 2, 3, 0]])).as_quat()[[3, 0, 1, 2]]
        self.jnt_off = np.radians(r.normal(0, OBS_DR["jnt_off"] * s, 6)); self.delay = r.random() < OBS_DR["delay_p"] * min(s, 1.0) * (1 if s > 0 else 0); self.last_feat = None
        mujoco.mj_forward(m, d)
        self.ok_reset = self.ok_reset and not self.robot_contacts()   # robot must start clear of floor and board
        return self.obs()

    # ---------- observation ----------
    def corners_px(self):
        m, d = self.m, self.d
        B = self.board_T(); cam = m.camera("eih").id
        c, Rc = d.cam_xpos[cam], d.cam_xmat[cam].reshape(3, 3)
        loc = np.array([[self.c["x"] + sx * MARKER / 2, -0.0005, MARKER_UP + sz * MARKER / 2] for sx, sz in [(-1, 1), (1, 1), (1, -1), (-1, -1)]])
        P = (B @ np.c_[loc, np.ones(4)].T).T[:, :3]
        pc = (P - c) @ Rc                                            # camera frame, looks along -z
        depth = -pc[:, 2]
        uv = np.c_[W / 2 + FX * pc[:, 0] / depth, H / 2 - FX * pc[:, 1] / depth]
        valid = bool(np.all(depth > 0.04) and np.all((uv[:, 0] > 5) & (uv[:, 0] < W - 5) & (uv[:, 1] > 5) & (uv[:, 1] < H - 5)))
        if valid:  # occlusion by plug/fingers: ray to marker centre
            ctr = P.mean(0); v = ctr - c; dist = np.linalg.norm(v)
            geomid = np.zeros(1, dtype=np.int32)
            hit = mujoco.mj_ray(m, d, c, v / dist, None, 1, m.body("end_effector_link").id, geomid)
            valid = hit < 0 or hit > dist - 0.004
        return uv, valid, float(depth.mean())

    def tip_px(self):
        m, d = self.m, self.d
        cam = m.camera("eih").id; c, Rc = d.cam_xpos[cam], d.cam_xmat[cam].reshape(3, 3)
        pc = ((self.plug_T() @ [0, self.c["tip_len"], 0, 1])[:3] - c) @ Rc
        return np.array([W / 2 + FX * pc[0] / -pc[2], H / 2 - FX * pc[1] / -pc[2]]), -pc[2]

    def obs(self):
        uv, valid, mdepth = self.corners_px()
        uv = uv + self.rng.normal(0, PX_NOISE, uv.shape)
        f = np.r_[(uv.ravel() - np.tile([W / 2, H / 2], 4)) / 200.0, float(valid)] if valid else np.zeros(9)
        q, dq = self.d.qpos[:6], self.d.qvel[:6]
        tp_raw, tdepth = self.tip_px(); tp_raw = tp_raw + self.rng.normal(0, TIP_NOISE, 2); tp = (tp_raw - [W / 2, H / 2]) / 200.0
        f = np.r_[f, tp]
        if self.delay and self.last_feat is not None: f, self.last_feat = self.last_feat, f      # one-step frame delay
        else: self.last_feat = f
        S, P = self.socket_frame(), self.plug_T(); tip = np.linalg.inv(S) @ (P @ [0, self.c["tip_len"], 0, 1])
        priv = np.r_[tip[:3] / 0.1, Rot.from_matrix(S[:3, :3].T @ P[:3, :3]).as_rotvec()]      # diagnostics only: true tip pose in socket frame
        depth = np.array([tdepth + self.rng.normal(0, DEPTH_NOISE), (mdepth + self.rng.normal(0, DEPTH_NOISE)) if valid else 0.0]) / 0.5   # D405-like depth cues (noise is an assumption)
        cam_ = self.m.camera("eih").id; Rc = self.d.cam_xmat[cam_].reshape(3, 3)
        if os.environ.get("VBRM_ORIENT_MODE") == "nominal":                 # orientation NOT measured: assume the nominal hand mount (tilt/roll in the hand unknown)
            ee_ = self.m.body("end_effector_link").id; R_nom = self.d.xmat[ee_].reshape(3, 3) @ (Rz90 @ np.c_[[1, 0, 0], [0, 0, 1], [0, -1, 0]])
            orient = Rot.from_matrix(Rc.T @ R_nom).as_rotvec()
        else: orient = Rot.from_matrix(Rc.T @ P[:3, :3]).as_rotvec() + self.rng.normal(0, np.radians(ORIENT_NOISE_DEG), 3)   # plug orientation in the camera frame: needs a plug keypoint/pose detector
        est = np.zeros(6)                                                  # perception stage: tip pose in the socket frame from marker PnP + tip pixel/depth + plug orientation
        if valid and cv2 is not None:
            ok, rv, tv = cv2.solvePnP(OBJ_PTS, uv.astype(np.float64), K_CAM, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                T_cs = T(Rot.from_rotvec(rv.ravel()).as_matrix(), tv.ravel()) @ T(R_MS, P_MS)
                Z = tdepth + self.rng.normal(0, DEPTH_NOISE)
                T_cp = T(D_CV @ Rot.from_rotvec(orient).as_matrix(), [(tp_raw[0] - W / 2) / FX * Z, (tp_raw[1] - H / 2) / FX * Z, Z])
                T_sp = np.linalg.inv(T_cs) @ T_cp
                est = np.r_[T_sp[:3, 3] / 0.1, Rot.from_matrix(T_sp[:3, :3]).as_rotvec()]
        est2 = np.zeros(6)                                                 # perception v2: wall normal from the depth plane fit, in-plane rotation and centre from the marker
        if valid and cv2 is not None and np.any(est):
            n_cam = Rc.T @ (-self.board_T()[:3, 1])                         # wall normal toward the camera, MuJoCo camera frame
            n_cv = D_CV @ (Rot.from_rotvec(np.radians(self.rng.normal(0, NORMAL_NOISE_DEG, 3))).as_matrix() @ n_cam); n_cv /= np.linalg.norm(n_cv)
            ok, rv, tv = cv2.solvePnP(OBJ_PTS, uv.astype(np.float64), K_CAM, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            xm = Rot.from_rotvec(rv.ravel()).as_matrix()[:, 0]; xm = xm - (xm @ n_cv) * n_cv; xm /= np.linalg.norm(xm)
            R_m = np.c_[xm, np.cross(n_cv, xm), n_cv]                      # marker frame: x right, y up, z out of the wall
            ctr = uv.mean(0); Zm = mdepth + self.rng.normal(0, DEPTH_NOISE)
            T_cs = T(R_m, [(ctr[0] - W / 2) / FX * Zm, (ctr[1] - H / 2) / FX * Zm, Zm]) @ T(R_MS, P_MS)
            Z = tdepth + self.rng.normal(0, DEPTH_NOISE)
            T_cp = T(D_CV @ Rot.from_rotvec(orient).as_matrix(), [(tp_raw[0] - W / 2) / FX * Z, (tp_raw[1] - H / 2) / FX * Z, Z])
            T_sp = np.linalg.inv(T_cs) @ T_cp
            est2 = np.r_[T_sp[:3, 3] / 0.1, Rot.from_matrix(T_sp[:3, :3]).as_rotvec()]
        return dict(feat=f, depth=depth, orient=orient, est=est, est2=est2, priv=priv, valid=valid, q=(q + self.jnt_off).copy(), dq=dq.copy(), prev_a=self.prev_a.copy(), conn=CONNS.index(self.conn))

    # ---------- step ----------
    def step(self, a):
        m, d = self.m, self.d
        a = np.clip(a, -1, 1)
        P = self.plug_T()
        tw = np.r_[P[:3, :3] @ (a[:3] * VMAX), P[:3, :3] @ (a[3:] * WMAX)] * CTRL_DT   # twist at plug-frame axes, world coords
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        sid = m.site("tip").id
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jp, jr, sid)
        J = np.vstack([jp, jr])[:, :6]
        dq = J.T @ np.linalg.solve(J @ J.T + 4e-4 * np.eye(6), tw)
        vel = np.array(robot.VEL) * CTRL_DT
        dq = dq * min(1.0, float(np.min(vel / np.maximum(np.abs(dq), 1e-12))))      # scale (not clip): keeps the motion direction
        lo, hi = m.jnt_range[:6].T
        lead = self.q_cmd + dq - d.qpos[:6]
        lead *= min(1.0, QLEAD / max(float(np.abs(lead).max()), 1e-12))             # bounded lead: no wind-up when blocked, direction kept
        self.q_cmd = np.clip(d.qpos[:6] + lead, lo, hi)
        d.ctrl[:6] = self.q_cmd
        for _ in range(SUB): mujoco.mj_step(m, d)
        self.t += 1; self.prev_a = a
        tip, ang, roll = self.tip_in_socket()
        if not self.crossed and tip[1] > 0.0:                       # tip crosses the wall plane
            self.crossed = True; self.contact_angle = ang
        lat = np.hypot(tip[0], tip[2])
        seated = tip[1] > self.c["depth"] - 0.0015 and lat < 0.001 and ang < 3.0
        self.hold = self.hold + 1 if seated else 0
        success = self.hold >= 10
        drift = np.linalg.norm(self.plug_T()[:3, 3] - (d.xpos[m.body("end_effector_link").id] + d.xmat[m.body("end_effector_link").id].reshape(3, 3) @ self.T_ee_plug[:3, 3]))
        bad = drift > 0.01 or not np.isfinite(d.qpos).all()
        timeout = self.t >= 400
        done = success or bad or timeout
        rew = 0.0
        if done:
            th = self.contact_angle if self.contact_angle is not None else ang
            pen = ANGLE_PEN["max"] * np.clip((th - ANGLE_PEN["free"]) / (ANGLE_PEN["full"] - ANGLE_PEN["free"]), 0, 1)
            rew = float(success) - pen
        info = dict(success=success, bad=bad, timeout=timeout, depth_mm=tip[1] * 1e3, lat_mm=lat * 1e3, ang=ang, contact_angle=self.contact_angle)
        return self.obs(), rew, done, info

    # ---------- teacher that uses only the deployable estimate (est2), like the real IBVS ----------
    def teacher_est(self, o):
        """PBVS on the noisy relative-pose estimate with a smooth, stateless gate: forward motion slows to zero unless the estimated lateral error is small"""
        est = o["est2"]
        if not o["valid"] or not np.any(est): return np.zeros(6)
        p, rv = est[:3] * 0.1, est[3:]
        lat = np.hypot(p[0], p[2])
        goal_y = self.c["depth"] + 0.002
        if p[1] > 0.0: vy = np.clip(3.0 * (goal_y - p[1]), -0.015, 0.015)                       # inside the cavity: keep pushing gently
        elif p[1] > -0.03: vy = np.clip(3.0 * (goal_y - p[1]), 0, 0.015) * float(np.clip((0.0025 - lat) / 0.0015, 0, 1))   # near the wall: gate on estimated alignment
        else: vy = np.clip(3.0 * (-0.02 - p[1]), -0.06, 0.06)                                    # far: approach to a standoff
        v_s = np.r_[-3.0 * p[0], vy, -3.0 * p[2]]; w_s = -2.0 * rv
        R_sp = Rot.from_rotvec(rv).as_matrix()                                                    # plug axes in socket coordinates
        a = np.r_[R_sp.T @ v_s / VMAX, R_sp.T @ w_s / WMAX]
        n = np.linalg.norm(a[:3]); a[:3] = a[:3] / max(1.0, n); n = np.linalg.norm(a[3:]); a[3:] = a[3:] / max(1.0, n)
        return a

    # ---------- privileged teacher ----------
    def teacher(self):
        """PBVS with true poses: align at standoff, then push through. Action in plug-frame axes."""
        S, P = self.socket_frame(), self.plug_T()
        tip_w = (P @ [0, self.c["tip_len"], 0, 1])[:3]
        e_s = np.linalg.inv(S)[:3, :3] @ (tip_w - S[:3, 3])         # tip in socket frame
        Rrel = S[:3, :3].T @ P[:3, :3]
        rv_s = Rot.from_matrix(np.eye(3) @ Rrel.T).as_rotvec()      # rotation (socket frame) that aligns plug to socket
        lat_err = np.hypot(e_s[0], e_s[2]); ang_err = np.linalg.norm(rv_s)
        if not self.push and lat_err < 0.0008 and ang_err < np.radians(1.5) and e_s[1] > -0.03: self.push = True      # start pushing
        if self.push and lat_err > 0.003 and e_s[1] < -0.003: self.push = False                                   # lost alignment before the wall: back to standoff
        goal_y = self.c["depth"] + 0.002 if (self.push or e_s[1] > 0.0) else -0.02
        dv_s = np.r_[-e_s[0], goal_y - e_s[1], -e_s[2]]
        v_w = S[:3, :3] @ (3.0 * dv_s); w_w = S[:3, :3] @ (2.0 * rv_s)
        a = np.r_[P[:3, :3].T @ v_w / VMAX, P[:3, :3].T @ w_w / WMAX]
        if self.push: a[1] = min(a[1], 0.25)                           # slow push, lateral/angle keep correcting
        n = np.linalg.norm(a[:3]);  a[:3] = a[:3] / max(1.0, n) if n > 0 else a[:3]
        n = np.linalg.norm(a[3:]);  a[3:] = a[3:] / max(1.0, n) if n > 0 else a[3:]
        return a
