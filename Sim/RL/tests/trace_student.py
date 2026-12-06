"""Trace the student on one episode: marker validity, tip pose in the socket frame, action. Usage: trace_student.py BASE_DIR CONN SEED CLEARANCE"""
import sys, os, numpy as np, torch, collections
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.environ.setdefault("VBRM_MODE", "est2")
import env as E, dagger as DG
base_dir, conn, seed, clr = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4])
net = DG.make_net(); net.load_state_dict(torch.load(f"{base_dir}/model.pt", map_location="cpu")); net.eval()
e = E.InsertEnv(seed=0); o = e.reset(conn=None if conn == "auto" else conn, seed=seed, obs_dr=1.0, clearance=clr); print("connector drawn:", e.conn, "(must match the evaluation row)", flush=True)
hist = collections.deque([np.zeros(DG.FD)] * DG.K, maxlen=DG.K); done = False; k = 0
while not done:
    x = DG.vec(o, hist)
    with torch.no_grad(): a = net(torch.from_numpy(x)).numpy()
    o, r, done, info = e.step(a); tip, ang, roll = e.tip_in_socket()
    if k % 20 == 0 or done:
        q = e.d.qpos[:6]; lo, hi = e.m.jnt_range[:6].T
        print(k, "tip_mm", (tip * 1e3).round(1), "a", a.round(2), "| joint margin to limit deg", np.degrees(np.minimum(q - lo, hi - q)).round(0), "| qvel max", round(float(abs(e.d.qvel[:6]).max()), 3), "| robot contacts", e.robot_contacts(), "| lead", np.abs(e.q_cmd - q).max().round(3), flush=True)
    k += 1
