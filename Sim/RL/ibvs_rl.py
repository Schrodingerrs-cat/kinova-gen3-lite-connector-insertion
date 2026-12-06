"""RL on the IBVS setup. Two policies, PPO, sparse terminal reward from the sim (success, minus a steep-contact-angle deduction):
 residual   : RLT-style. IBVS (frozen, ibvs_ctrl.py) does the approach; from the handover at the socket entrance the policy adds a bounded residual to the IBVS push/search action.
 standalone : one policy, whole episode, from the fixed post-grasp pose; initialised by behaviour cloning of IBVS demonstrations, then fine-tuned with PPO.
Observations are only encoders (q, dq, tool pose by FK) and eye-in-hand camera features (marker corners, plug pixel x)."""
import os, collections, numpy as np, torch, torch.nn as nn
import ibvs_env as E, ibvs_ctrl as C
from ibvs_env import SET, CX, CY, VMAX, CTRL_DT, Q_PRE, WIRES, T_TOOL_CV

R_TC = T_TOOL_CV[:3, :3]


def mlp(i, o, h=128): return nn.Sequential(nn.Linear(i, h), nn.Tanh(), nn.Linear(h, h), nn.Tanh(), nn.Linear(h, o))


class AC(nn.Module):
    def __init__(self, d, mode, dp=None):
        super().__init__(); self.mode = mode; self.pi = mlp(d, 3); self.v = mlp(dp or d, 1);   # critic input dp = actor input + privileged state (training only)
        self.logstd = nn.Parameter(torch.full((3,), -1.2 if mode == "residual" else -2.0))
        if mode == "residual": nn.init.zeros_(self.pi[-1].weight); nn.init.zeros_(self.pi[-1].bias)       # starts as IBVS

    def dist(self, x): return torch.distributions.Normal(self.pi(x), self.logstd.exp())


VARIANT = os.environ.get("VBRM_REWARD", "sparse")      # sparse | lat | latdepth | latdepth_bonus | keypoint | time   (all but sparse are LABELLED shaped variants; geometry used in the reward only)
SHAPED = VARIANT not in ("sparse", "time", "observer")      # observer: only positive reward for new insertion depth, no guidance toward the hole
GAMMA = 0.995
AOBS = os.environ.get("VBRM_ACTOR_OBS", "marker")     # marker = deployable inputs; priv = teacher diagnostic that sees the true state (upper bound, never deployable)
HIST = int(os.environ.get("VBRM_HISTORY", "8"))


def phi(variant, lat_mm, depth_mm, clr_m, seat_mm):
    """potential for potential-based shaping F = gamma*phi(s') - phi(s)"""
    tol = clr_m * 1e3 + 0.5; g = float(np.clip(1.0 - (lat_mm - tol) / tol, 0.0, 1.0)); dn = float(np.clip(depth_mm / seat_mm, 0.0, 1.0))
    if variant == "lat": return -lat_mm / 5.0
    if variant in ("latdepth", "latdepth_bonus"): return -lat_mm / 5.0 + g * dn
    if variant == "keypoint":                                  # two-scale coarse-to-fine distance to the seated tip point (IndustReal/FORGE style)
        d = float(np.hypot(lat_mm, depth_mm - seat_mm)); return -(1 - np.exp(-d / 8.0)) - (1 - np.exp(-d / 1.5))
    return 0.0


FULL = os.environ.get("VBRM_FULL", "0") == "1"      # residual acts over the whole episode (look, approach, push), not only from the push handover


class RLEnv:
    def __init__(self, mode, res=0.2):
        self.env = E.IBVSEnv(seed=0); self.mode, self.res = mode, res; self.H = 300 if (mode == "residual" and not FULL) else 700

    def _vec(self, o):
        """actor input: ONLY what the real servo has: marker corners, plug pixel x, joint encoders (FK) + short memory. self.xp = actor input + privileged state (critic only)"""
        env, w = self.env, self.w; pos = o["tool_T"][:3, 3]; Rc = o["tool_T"][:3, :3] @ R_TC
        self.pos_hist.append(pos.copy())
        if o["valid"]:
            c = o["corners"]; m = c.mean(0); side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
            vis = np.r_[1.0, (m - self.gins) / 50, (side - w["insert"]["side"]) / 50, (side - env.seat_side[env.wire]) / 50, (m - [CX, CY]) / 200, ((c - m) / side).ravel()]
        else: vis = np.zeros(15)
        disp = Rc.T @ (pos - self.origin) / (0.02 if (self.mode == "residual" and not FULL) else 0.2)
        vel = Rc.T @ (pos - self.pos_hist[0]) / (len(self.pos_hist) * CTRL_DT) / 0.05
        pu = (o["plug_u"] - env.plug_u_nominal(env.wire)) / 25               # plug pixel x between the fingertips (real servo measures it)
        base = np.r_[vis, pu, np.eye(3)[WIRES.index(env.wire)], np.clip((o["q"] - Q_PRE) * 2, -3, 3), o["dq"], disp, vel, self.prev, self.k / self.H]
        if self.mode == "residual": base = np.r_[base, self.a_ref]
        self.mem.append(np.r_[vis[1:4], vis[0], disp, vel, self.prev])                 # memory: last K compact frames (stalls and marker progress show up here)
        x = np.r_[base, np.concatenate(list(self.mem))]
        pv = env.priv_state(); priv = np.r_[pv[0] / 5, pv[1] / 5, pv[2] / self.seat_mm, pv[3] / 5, pv[4], pv[5] / 5, pv[6:8] / 2, pv[8] / 3]
        self.xp = np.r_[x, priv].astype(np.float32)
        return (self.xp if AOBS == "priv" else x).astype(np.float32)

    def reset(self, seed, wire=None, clearance=None, kappa=None):
        env = self.env
        for attempt in range(5):
            o = env.reset(wire=wire, seed=seed + 100000 * attempt, clearance=clearance, kappa=kappa); self.w = SET["wires"][env.wire]
            self.ctrl = C.IBVS(env.wire, env.seat_side[env.wire], env.plug_u_nominal(env.wire)); self.gins = np.add(self.w["insert"]["c"], self.w["nudge_px"]).astype(float)
            self.pos_hist = collections.deque(maxlen=5); self.mem = collections.deque([np.zeros(13)] * HIST, maxlen=HIST); self.prev = np.zeros(3); self.k = 0; self.origin = o["tool_T"][:3, 3].copy(); self.a_ref = np.zeros(3)
            if self.mode != "residual" or FULL: self._phi0(); return self._vec(o), o
            done = False
            while not done and self.ctrl.stage != "push" and not self.ctrl.failed and env.t < 700:       # IBVS approach until the handover at the entrance
                o, r, done, info = env.step(self.ctrl.act(o) / VMAX)
            if self.ctrl.stage == "push" and not done: break
        self.origin = o["tool_T"][:3, 3].copy(); self.pos_hist.clear(); self.mem = collections.deque([np.zeros(13)] * HIST, maxlen=HIST); self.k = 0
        self.a_ref = self.ctrl.act(o) / VMAX; self.o = o; self._phi0()
        return self._vec(o), o

    def _phi0(self):
        self.best = 0.0
        tip, ang = self.env.tip_in_socket(); self.seat_mm = self.env.c["depth"] * 1e3
        self.phi = phi(VARIANT, float(np.hypot(tip[0], tip[2]) * 1e3), float(tip[1] * 1e3), self.env.clr, self.seat_mm)

    def step(self, x_act, o):
        """x_act: policy output (residual: tanh-squashed residual in [-1,1]; standalone: action). returns obs vec, reward, done, info, raw obs"""
        if self.mode == "residual": a = np.clip(self.a_ref + self.res * x_act, -1, 1)
        else: a = np.clip(x_act, -1, 1)
        o, rew, done, info = self.env.step(a); self.prev = a; self.k += 1
        if self.mode == "residual": self.a_ref = self.ctrl.act(o) / VMAX
        done = done or self.k >= self.H
        if SHAPED:                                                     # F = gamma*phi(s') - phi(s), with phi = 0 at the end of the episode
            p2 = 0.0 if done else phi(VARIANT, info["lat_mm"], info["depth_mm"], self.env.clr, self.seat_mm); rew = rew + GAMMA * p2 - self.phi; self.phi = p2
        if VARIANT == "latdepth_bonus" and info["success"]: rew += 4.0          # success bonus
        if VARIANT == "observer":                                                # sim watches the true plug: reward only NEW depth reached while inside the hole
            inside = info["lat_mm"] < self.env.clr * 1e3 + 0.5; dn = float(np.clip(info["depth_mm"] / self.seat_mm, 0, 1)) if inside else 0.0
            rew += 3.0 * max(0.0, dn - self.best); self.best = max(self.best, dn)
        if VARIANT == "time": rew -= 0.002                                       # small time cost
        return self._vec(o), rew, done, info, o


_ENV = {}


def worker(args):
    mode, res, seeds, state, explore, wire, clr = args[:7]; kappa = args[7] if len(args) > 7 else None
    torch.set_num_threads(1)
    if mode not in _ENV: _ENV[mode] = RLEnv(mode, res)
    re = _ENV[mode]; out = []
    net = None
    for s in seeds:
        x, o = re.reset(s, wire, clr, kappa)
        if net is None and state is not None: net = AC(len(x), mode, len(re.xp)); net.load_state_dict(state); net.eval()
        X, XP, Z, LP, R = [], [], [], [], []; done = False; xp = re.xp
        while not done:
            with torch.no_grad():
                if net is None: z = torch.zeros(3); lp = torch.zeros(1)
                else:
                    dist = net.dist(torch.from_numpy(x)); z = dist.sample() if explore else dist.mean; lp = dist.log_prob(z).sum(-1, keepdim=True)
            act = torch.tanh(z).numpy() if mode == "residual" else z.numpy()
            nx, rew, done, info, o = re.step(act, o)
            X.append(x); XP.append(xp); Z.append(z.numpy()); LP.append(float(lp)); R.append(rew); x = nx; xp = re.xp
        out.append(dict(X=np.array(X, np.float32), XP=np.array(XP, np.float32), Z=np.array(Z, np.float32), LP=np.array(LP, np.float32), R=np.array(R, np.float32),
                        row=dict(seed=s, wire=re.env.wire, clr=re.env.clr, success=bool(info["success"]), reward=float(R[-1]), steps=len(R), depth_mm=float(info["depth_mm"]), lat_mm=float(info["lat_mm"]),
                                 ang=float(info["ang"]), bad=bool(info["bad"]), engaged=bool(re.ctrl.engaged), contact_angle=info["contact_angle"])))
    return out


def demo_worker(args):
    """IBVS demonstrations for behaviour cloning of the standalone policy: IBVS runs, small action noise is injected for coverage, labels are the clean IBVS actions"""
    seeds, noise = args[:2]; kappas = args[2] if len(args) > 2 else [1.0]; re = _ENV.setdefault("standalone", RLEnv("standalone")); rng = np.random.default_rng(seeds[0] + 5); out = []
    for j, s in enumerate(seeds):
        x, o = re.reset(s, kappa=kappas[j % len(kappas)]); ctrl = re.ctrl; X, A = [], []; done = False; fin = 0
        while not done:
            a = ctrl.act(o) / VMAX
            X.append(x); A.append(a)
            x, rew, done, info, o = re.step(a + rng.normal(0, noise, 3), o)
            if ctrl.done or ctrl.failed:
                fin += 1
                if fin > 25: break
        out.append((np.array(X, np.float32), np.array(A, np.float32), bool(info["success"])))
    return out
