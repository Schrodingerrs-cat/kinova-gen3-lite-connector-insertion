"""Render recorded rollouts (npz from record_rollouts.py) to mp4: external view | plug-tip close-up | eye-in-hand camera. Local machine only (needs GL).
Usage: render_replay.py OUTDIR npz [npz ...]"""
import sys, os, numpy as np, mujoco, imageio.v2 as iio
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import env as E

out = sys.argv[1]; os.makedirs(out, exist_ok=True)
e = E.InsertEnv(seed=0); cache = {}


def cam_for(look, pos, free):
    f = look - pos; f /= np.linalg.norm(f)
    free.lookat[:] = look; free.distance = float(np.linalg.norm(look - pos)); free.azimuth = float(np.degrees(np.arctan2(f[1], f[0]))); free.elevation = float(np.degrees(np.arcsin(f[2])))


for path in sys.argv[2:]:
    z = np.load(path, allow_pickle=True); conn = str(z["conn"]); m, d = e.models[(conn, float(z["clr"]) if "clr" in z.files else e.clrs[0])]
    cam = m.camera("eih").id; m.cam_pos[cam] = z["cam_pos"]; m.cam_quat[cam] = z["cam_quat"]
    d.mocap_pos[0] = z["mocap_pos"]; d.mocap_quat[0] = z["mocap_quat"]
    if (id(m)) not in cache:
        m.vis.global_.offwidth, m.vis.global_.offheight = 848, 480
        cache[id(m)] = (mujoco.Renderer(m, 360, 480), mujoco.Renderer(m, 360, 640))
    r_side, r_eih = cache[id(m)]; free = mujoco.MjvCamera(); free.type = mujoco.mjtCamera.mjCAMERA_FREE
    Rb = Rot.from_quat(z["mocap_quat"][[1, 2, 3, 0]]).as_matrix(); sock = z["mocap_pos"] + Rb @ [E.scene.CONN[conn]["x"], 0, 0]
    pid, tl = m.body("plug").id, E.scene.CONN[conn]["tip_len"]
    frames = []; Q, I = z["qpos"], z["info"]
    for k in range(len(Q)):
        d.qpos[:] = Q[k]; mujoco.mj_forward(m, d)
        cam_for(sock, sock + Rb @ [-0.30, -0.30, 0.18], free); r_side.update_scene(d, free); a = r_side.render()          # external, from the side and above
        tip = d.xpos[pid] + d.xmat[pid].reshape(3, 3) @ [0, tl, 0]
        cam_for(tip, tip + Rb @ [0.07, -0.06, 0.04], free); r_side.update_scene(d, free); b = r_side.render()             # close-up on the plug tip
        r_eih.update_scene(d, camera="eih"); c = r_eih.render()                                                             # eye-in-hand camera (what the policy sees)
        img = Image.fromarray(np.hstack([a, b, c])); dr = ImageDraw.Draw(img)
        dep, lat, ang = I[min(k, len(I) - 1)]
        dr.rectangle([0, 0, img.width, 24], fill=(0, 0, 0))
        dr.text((6, 5), f"{str(z['policy'])}  {conn}  seed {int(z['seed'])}   t={k / 20:.1f}s   depth {dep:6.1f} mm   lateral {lat:6.1f} mm   tilt {ang:5.1f} deg", fill=(255, 255, 255))
        dr.text((6, 362), "external view", fill=(255, 255, 0)); dr.text((486, 362), "plug-tip close-up", fill=(255, 255, 0)); dr.text((1126, 362), "eye-in-hand camera (marker above socket)", fill=(255, 255, 0))
        if k == len(Q) - 1 or k >= len(Q) - 1:
            dr.rectangle([img.width // 2 - 110, 30, img.width // 2 + 110, 58], fill=(0, 120, 0) if bool(z["success"]) else (150, 0, 0))
            dr.text((img.width // 2 - 95, 38), "SUCCESS (inserted)" if bool(z["success"]) else "FAILED (timeout / not seated)", fill=(255, 255, 255))
        frames.append(np.array(img))
    frames += [frames[-1]] * 20
    name = f"{os.path.basename(os.path.dirname(path))}_{conn}_{int(z['seed'])}.mp4"
    iio.mimsave(os.path.join(out, name), frames, fps=20); print("wrote", name, len(frames), "frames", flush=True)
