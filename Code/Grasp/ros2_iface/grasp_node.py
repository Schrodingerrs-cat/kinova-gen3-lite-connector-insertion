#!/usr/bin/env python3
"""ROS 2 node of the HEAD MODE grasp: colour scan -> the cable's colour cluster is its location -> 3 close views -> plan from the coloured pixels -> pick.
The other modes (cad, strip, model, cloud, the old head grid search, /grasp/pick, /grasp/view, /grasp/execute_proposal) were archived on 2026-12-03:
archive/modes_20261203/ (the whole all-modes node is archive/modes_20261203/ros2_iface/grasp_node_all_modes.py).
Motion path = HW7's (arm.py): MoveIt only answers IK / line paths, trajectories go to the controller.

Services (std_srvs/Trigger):
  /grasp/scan_gripper  once, arm over empty table: sweep the gripper, scan the fingers -> config/gripper_scan.yaml
  /grasp/home          joint move to scan.home_joints_deg
  /grasp/open_gripper  fully open the gripper if it is not (run start check)
  /grasp/scan          7 camera poses over the workspace (colour + depth) -> merged cloud + marker cloud (voxel, no ICP)
  /grasp/color_target  merged scan: table RANSAC, above-table clusters, marker clusters -> coarse target (param connector: the cluster of that cable's colour, cables.yaml)
  /grasp/color_scan    scan -> the cluster of the cable's colour (cables.yaml) is its location -> 3 close views (down, left and right tilted in) -> home (param connector)
  /grasp/color_grasp   the first close view that sees the cable's colour goes through the coloured-pixel plan (rectangle, jaw direction, crib height, candidates)
  /grasp/allow_grasp   explicit enable; until called, /grasp/execute only checks the motion
  /grasp/execute       pre-grasp -> straight descent -> close -> lift -> held check (finger reading OR wrist camera)
  /grasp/hold_check    wrist camera hold check on its own (valid with an object lifted between the fingertips)
With dry_run:=true (default) the services that move check every IK / line with MoveIt but move nothing.
"""
import json
import pathlib
import sys
import threading
import time

import numpy as np
import rclpy
import tf2_ros
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation as Rot
from geometry_msgs.msg import Pose
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

ROOT = pathlib.Path(__file__).resolve().parents[1]
WORK = ROOT.parents[1] / "Media" / "Grasp" / "work"  # scratch output of the node (scans, plan frames); the record of a run is its folder in Media/Grasp
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "ros2_iface"))
from housing_grasp.config import load_config  # noqa: E402
from housing_grasp import cables, cad_fit  # noqa: E402
from housing_grasp.cloud_overlay import cloud_overlay  # noqa: E402
from housing_grasp.cloud_plots import plan_cloud, scan_cloud  # noqa: E402
from housing_grasp.color_marker import support_height, analyze_scan, marker_points, housing_footprint, merge_views, sticker_candidates, sticker_rect  # noqa: E402
from housing_grasp.color_marker_report import report_cloud_candidates, report_color_target  # noqa: E402
from housing_grasp.gripper import finger_points, grasp_held, measure_fingers, summarize  # noqa: E402
from housing_grasp.scan import fuse_clouds, view_cloud, view_poses  # noqa: E402
from arm import Arm  # noqa: E402
from robot_ros import Robot  # noqa: E402

BASE, TOOL = "base_link", "tool_frame"
CAM = "/camera/camera"
# the D405 driver only delivers to reliable subscribers here, and aligned depth only while raw depth is subscribed
CAM_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_msg(T):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = Rot.from_matrix(T[:3, :3]).as_quat()
    return p


def wrap180(d):
    return (np.asarray(d, float) + 180.0) % 360.0 - 180.0


def to_T(xyz, quat):
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat(quat).as_matrix()
    T[:3, 3] = xyz
    return T


class GraspNode(Node):
    def __init__(self):
        super().__init__("grasp_node")
        for name, default in (("config", str(ROOT / "config" / "grasp.yaml")), ("dry_run", True),
                              ("max_candidates", 4), ("allow_grasp", False), ("grasp_mode", "head"),
                              ("max_plan_age_s", 60.0), ("view_height_m", 0.18), ("connector", ""), ("reuse_scan", "false")):
            self.declare_parameter(name, default)
        # candidate_search: "config" (use color_marker.candidate_search) | on | off; ROS reads on/off as booleans, so the parameter must accept both types
        self.declare_parameter("candidate_search", "config", ParameterDescriptor(dynamic_typing=True))
        self.cfg = load_config(self.get_parameter("config").value, allow_unscanned=True)  # refuses unmeasured values
        gp, cam = self.cfg["gripper"], self.cfg["camera"]
        self.T_tool_tcp = to_T(gp["tcp_in_tool_xyz_m"], gp["tcp_in_tool_quat_xyzw"])
        self.T_tool_cam = to_T(cam["hand_eye_xyz_m"], cam["hand_eye_quat_xyzw"])
        self._load_gripper_tables()

        cb = ReentrantCallbackGroup()
        self.depth = self.info = self.color = self.last = self.target = self.fused = self.home_T = self.home_q = None
        for topic, typ, attr in ((f"{CAM}/aligned_depth_to_color/image_raw", Image, "depth"),
                                 (f"{CAM}/aligned_depth_to_color/camera_info", CameraInfo, "info"),
                                 (f"{CAM}/color/image_raw", Image, "color")):
            self.create_subscription(typ, topic, lambda m, a=attr: setattr(self, a, m), CAM_QOS, callback_group=cb)
        self.create_subscription(Image, f"{CAM}/depth/image_rect_raw", lambda m: None, CAM_QOS, callback_group=cb)
        self.pub_scene = self.create_publisher(PointCloud2, "/grasp/scene", LATCHED)
        self.pub_cluster = self.create_publisher(PointCloud2, "/grasp/housing_cloud", LATCHED)
        self.pub_marks = self.create_publisher(MarkerArray, "/grasp/markers", LATCHED)
        self.pub_fused = self.create_publisher(PointCloud2, "/grasp/scan_cloud", LATCHED)
        self.pub_marker = self.create_publisher(PointCloud2, "/grasp/marker_cloud", LATCHED)
        self.scan_dir = self.marker_pts = self.last_run = None
        self.tfbuf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tfbuf, self)
        # tcp must stay above the table floor (measured table height minus 5 mm)
        self.arm = Arm(Robot("grasp_robot", background=True), self.cfg["motion"], self.T_tool_tcp,
                       self.cfg["scan"]["table_z_m"] - 0.005, gp["close_cmd"])
        for name, fn in (("scan_gripper", self.scan_gripper), ("scan", self.scan), ("execute", self.execute), ("home", self.home),
                         ("color_target", self.color_target), ("allow_grasp", self.allow_grasp), ("hold_check", self.hold_check),
                         ("open_gripper", self.open_gripper), ("color_scan", self.color_scan), ("color_grasp", self.color_grasp)):
            self.create_service(Trigger, f"/grasp/{name}", self._srv(fn), callback_group=cb)
        self.lock = threading.Lock()
        self.get_logger().info("grasp_node ready (dry_run=%s)" % self.get_parameter("dry_run").value)

    def _marker_g(self, name=None):
        """color_marker settings with the colour (and head extras) of the cable `name` (default: param connector), when it is in cables.yaml; else the global colour."""
        name, g = name or self.get_parameter("connector").value, self.cfg["color_marker"]
        if name not in cables.names():
            return g
        cable = cables.load(name)[1]
        return {**g, **cables.load()[0]["search"], **cable["marker"], **cable.get("head", {})}   # the cable's own settings win

    def _srv(self, fn):
        def handler(_, resp):
            if not self.lock.acquire(blocking=False):
                resp.success, resp.message = False, "busy"
                return resp
            try:
                resp.message, resp.success = fn(), True
            except Exception as e:  # report to the caller; never leave a motion half-specified
                self.get_logger().error("%s: %s" % (fn.__name__, e))
                resp.success, resp.message = False, str(e)
            finally:
                self.lock.release()
            return resp
        return handler

    def _load_gripper_tables(self):
        tbl = self.cfg["gripper"]["position_to_width_m"]
        self.scanned = tbl is not None
        if self.scanned:
            tbl = np.array(tbl, float)  # columns: gripper position, jaw gap
            self.pos_tab, self.wid_tab = tbl[:, 0], tbl[:, 1]

    def _need_scan(self):
        if not self.scanned:
            raise RuntimeError("finger geometry unknown: run /grasp/scan_gripper first")

    def _depth_frames(self, n):
        """n fresh aligned-depth frames (m) and the tool pose in base at the last one."""
        frames, last = [], None
        t0 = time.time()
        while len(frames) < n:
            m = self.depth
            if m is not None and m.header.stamp != last:
                last = m.header.stamp
                frames.append(np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).astype(np.float32) * 1e-3)
            elif time.time() - t0 > 10:
                raise RuntimeError("no new depth frames")
            time.sleep(0.05)
        return frames, last

    def _color_bgr(self):
        m = self.color
        if m is None:
            raise RuntimeError("no colour image: is the realsense colour stream on?")
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        return np.ascontiguousarray(img[:, :, ::-1] if m.encoding == "rgb8" else img)

    def _tool_pose(self, stamp):
        t = self.tfbuf.lookup_transform(BASE, TOOL, stamp, timeout=rclpy.duration.Duration(seconds=0.5)).transform
        return to_T([t.translation.x, t.translation.y, t.translation.z], [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])

    # ---------- services ----------
    def scan_gripper(self):
        """Gripper sweep in free air; the wrist camera measures the fingers at each opening."""
        sc, dry = self.cfg["scan"], self.get_parameter("dry_run").value
        if dry:
            return "DRY RUN, gripper not moved. Would sweep positions %s with empty space between the fingers" % sc["gripper_positions"]
        self._need_arm()
        scans = []
        for pos in sc["gripper_positions"]:
            got, _ = self.arm.grip_to(pos, 10.0, rate=0.3)
            time.sleep(0.8)
            frames, _ = self._depth_frames(3)
            K = np.array(self.info.k).reshape(3, 3)
            try:
                m = measure_fingers(np.vstack([finger_points(f, K, self.T_tool_cam) for f in frames]))
            except ValueError as e:
                self.get_logger().warn("gripper position %.2f: %s" % (pos, e))
                continue
            scans.append((got, m))
            self.get_logger().info("position %.3f: gap %.1f mm, pad %.1f x %.1f mm, tip z %.1f mm" % (
                got, m["gap_m"] * 1e3, m["thickness_m"] * 1e3, m["width_m"] * 1e3, m["tip_z_m"] * 1e3))
        self.arm.grip_to(0.0, 10.0, rate=0.3)
        if len(scans) < 3:
            raise RuntimeError("fingers visible at only %d openings; move the camera so the fingertips are in view" % len(scans))
        out = summarize(scans)
        tip = out.pop("tip_z_in_tool_m")
        path = pathlib.Path(self.get_parameter("config").value).parent / "gripper_scan.yaml"
        path.write_text("# written by /grasp/scan_gripper %s from %d openings; tip z in tool frame %.4f m (HW7 touch value %.4f)\n%s" % (
            time.strftime("%Y-%m-%d %H:%M"), len(scans), tip, self.cfg["gripper"]["tcp_in_tool_xyz_m"][2], yaml.safe_dump(out)))
        self.cfg = load_config(self.get_parameter("config").value, allow_unscanned=True)
        self._load_gripper_tables()
        return "fingers %.1f x %.1f mm (visible length %.1f mm), fingertip at tool z %.1f mm (HW7 touch: %.1f mm); saved %s" % (
            out["finger_thickness_m"] * 1e3, out["finger_width_m"] * 1e3, out["finger_length_m"] * 1e3, tip * 1e3,
            self.cfg["gripper"]["tcp_in_tool_xyz_m"][2] * 1e3, path.name)

    def scan(self):
        """Visit the predefined camera poses over the workspace, capture, fuse into one dense cloud."""
        sc, dry = self.cfg["scan"], self.get_parameter("dry_run").value
        self._need_arm()
        _, stamp = self._depth_frames(1)
        T0 = self._tool_pose(stamp)  # tool orientation at scan start is kept for every view
        self.home_T, self.home_q = T0, self.arm.q_deg()
        out = WORK / "scans" / time.strftime("%Y%m%d_%H%M%S")
        views, skipped = [], []
        last = self.home_q
        jv = sc.get("views_joints_deg")  # recorded joint poses: visited as they are, no IK
        poses = view_poses(sc, T0, self.T_tool_cam) if jv is None else [None] * len(jv)
        n_views = len(poses)
        for k, T in enumerate(poses):
            q = (np.array(jv[k], float) + 180) % 360 - 180 if jv is not None else self.arm.ik_near(T, [self.home_q, last], sc["max_joint_dev_deg"])  # else: near home or near the previous view
            if q is None:
                skipped.append(k)
                continue
            bad = self.arm.joint_limit_error(q)
            if bad:
                self.get_logger().warn("scan pose %d skipped, outside the joint limits: %s" % (k + 1, bad))
                skipped.append(k)
                continue
            last = q
            if dry:
                views.append(k)
                continue
            self.arm.go_joints(q)
            time.sleep(0.7)
            frames, stamp = self._depth_frames(sc["frames_per_view"])
            depth = np.nanmedian(np.where(np.stack(frames) > 0, np.stack(frames), np.nan), 0)
            depth = np.nan_to_num(depth).astype(np.float32)
            T_BT = self._tool_pose(stamp)
            out.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(out / ("view_%02d.npz" % k), depth=depth, color=self._color_bgr(), K=np.array(self.info.k).reshape(3, 3), T_BC=T_BT @ self.T_tool_cam, T_BT=T_BT)
            views.append(k)
            self.get_logger().info("scan view %d/%d captured" % (len(views), n_views))
        if dry:
            return "DRY RUN, nothing moved: %d/%d view poses plannable, skipped %s" % (len(views), n_views, skipped)
        self.arm.go_joints(self.home_q)  # back to the start pose
        if len(views) < 2:
            raise RuntimeError("fewer than 2 views captured, skipped %s" % skipped)
        name = self.get_parameter("connector").value
        names = cables.names() if name in cables.names() else [name]   # one scan gives the marker cloud of every cable colour
        clouds, per = [], {n: [] for n in names}
        for k in views:
            v = np.load(out / ("view_%02d.npz" % k))
            clouds.append(view_cloud(v["depth"], v["K"], v["T_BC"], self.cfg["cloud"]))
            for n in names:
                per[n].append(marker_points(v["depth"], v["color"], v["K"], v["T_BC"], self._marker_g(n)))
        markers = per[name]
        if not any(len(m) for m in markers):
            raise RuntimeError("no %s marker pixels with depth in any of the %d scan views: is the %s cable (with its sticker) in the crib?" % (cables.load(name)[1]["colour"] if name in cables.names() else "colour", len(views), name))
        fused, info = fuse_clouds(clouds, voxel_m=self.cfg["cloud"]["voxel_m"], use_icp=self.cfg["scan"].get("icp", False))
        merged = {n: merge_views(m, info, self.cfg["color_marker"]["voxel_m"]) for n, m in per.items() if any(len(x) for x in m)}   # same ICP corrections as the full cloud
        for n in merged:
            if n in cables.names():
                np.save(out / ("marker_%s.npy" % n), merged[n].astype(np.float32))
        marker = merged[name]
        np.save(out / "fused_cloud.npy", fused.astype(np.float32))
        np.save(out / "marker_cloud.npy", marker.astype(np.float32))
        self.scan_dir, self.marker_pts = out, marker
        self.pub_marker.publish(self._cloud(marker))
        (out / "fusion.json").write_text(json.dumps(dict(views=views, skipped=skipped, per_view=info), indent=1))
        self.fused = fused
        self.pub_fused.publish(self._cloud(fused))
        shifts = [i["shift_mm"] for i in info[1:]]
        return "scan %s: %d views (skipped %s), %d fused points, %d marker points; %s" % (
            out.name, len(views), skipped, len(fused), len(marker),
            "ICP corrections vs earlier views: median %.1f mm, max %.1f mm" % (np.median(shifts), np.max(shifts)) if self.cfg["scan"].get("icp", False) else "no ICP (views stacked as the kinematics place them)")

    def _object_in_hand(self):
        """Wrist camera hold check (HW7 rule, same camera mount), valid after the lift: the held object stays close to the lens
        between the fingertips while the table in the lower corners is farther. Returns (held, depth between the tips, table depth)."""
        frames, _ = self._depth_frames(3)
        depth = np.median(np.stack(frames), 0)

        def med(r0, r1, c0, c1):
            d = depth[r0:r1, c0:c1]
            d = d[(d > 0.05) & (d < 1.5)]
            return float(np.median(d)) if len(d) > 200 else float("nan")
        tips = med(400, 480, 340, 510)
        table = float(np.nanmedian([med(320, 480, 0, 255), med(320, 480, 595, 848)]))
        h = self.cfg["hold_check"]
        return bool(tips < h["tip_max_m"] and table - tips > h["margin_m"]), tips, table

    def hold_check(self):
        seen, tips, table = self._object_in_hand()
        return "%s: depth between the fingertips %.3f m, table in the lower corners %.3f m (rule: tips < %.2f m and table - tips > %.2f m)" % (
            "OBJECT IN HAND" if seen else "nothing between the tips", tips, table, self.cfg["hold_check"]["tip_max_m"], self.cfg["hold_check"]["margin_m"])

    # ---------- colour marker stages ----------
    def color_target(self):
        """Coarse stage on the merged colour scan: table RANSAC, above-table clusters, marker clusters. Sets the view target."""
        d = self.scan_dir or sorted((WORK / "scans").glob("*/marker_cloud.npy"))[-1].parent
        name = self.get_parameter("connector").value
        mk = d / ("marker_%s.npy" % name) if name in cables.names() else d / "marker_cloud.npy"
        if not mk.exists():
            raise RuntimeError("the scan %s has no %s marker pixels: is the %s cable in the crib?" % (d.name, name, name))
        P, G = np.load(d / "fused_cloud.npy").astype(float), np.load(mk).astype(float)
        if name in cables.names():   # the cables sit on the crib: same-coloured things elsewhere (the dark ArUco tag, a pink object on the table) are ignored
            x0, x1, y0, y1 = np.array(cables.load()[0]["search"]["region_mm"]) / 1000
            G = G[(G[:, 0] > x0) & (G[:, 0] < x1) & (G[:, 1] > y0) & (G[:, 1] < y1)]
        r = analyze_scan(P, G, dict(self.cfg, color_marker=self._marker_g()))   # the cable's own max size (power: the whole boot)
        if r["frame"] is None:
            raise RuntimeError("no sticker-sized colour marker above the table in the merged scan %s (marker clusters: %s points; larger than marker_max_extent_m are ignored)" % (d.name, [len(c) for c in r["marker_clusters"]]))
        f = r["frame"]
        if name in cables.names():   # the colour flow of cables.yaml: one readable scan picture (the plan gets its own pictures, see _cloud_plan)
            scan_cloud(d / "plots" / ("cloud_%s.png" % name), P, G, r["marker_clusters"][0] if r["n_sticker_sized"] else None, f["centroid"], cables.load()[0]["search"]["region_mm"], name, cables.load(name)[1]["colour"])
        else:
            report_color_target(d / "plots", P, r)
        (d / "color_analysis.json").write_text(json.dumps(dict(
            scan=d.name, table_normal=r["table_n"], table_d=r["table_d"], table_inliers=r["table_inliers"],
            object_clusters=int(len(set(r["object_labels"]) - {-1})), marker_cluster_points=[len(c) for c in r["marker_clusters"]],
            frame=f), indent=1, default=lambda o: np.asarray(o).tolist()))
        self.target = f["centroid"]  # view() goes over this point
        self.pub_scene.publish(self._cloud(r["object_points"]))
        self.pub_cluster.publish(self._cloud(r["marker_clusters"][0]))
        return "merged scan %s: table tilt %.1f deg (%d inliers), %d above-table clusters, marker clusters %s; target (marker centroid) %s mm. Orientation of the merged patch is NOT used (registration smear)" % (
            d.name, np.degrees(np.arccos(r["table_n"][2])), r["table_inliers"], len(set(r["object_labels"]) - {-1}),
            [len(c) for c in r["marker_clusters"]], np.round(f["centroid"] * 1e3, 0).tolist())

    def _search_on(self):
        """Candidate search switch: node param candidate_search (config | on | off); 'config' = color_marker.candidate_search."""
        p = self.get_parameter("candidate_search").value
        if p == "config":
            return self.cfg["color_marker"]["candidate_search"]
        return p if isinstance(p, bool) else str(p).lower() in ("on", "true", "search")


    # ---------- colour mode: head mode without the scan ----------
    def color_scan(self):
        """HEAD MODE step 1: the point cloud gives the cable's location (the cluster of its sticker colour, cables.yaml), then 3 quick views of it (one straight down, two tilted
        in from the sides), then back home."""
        vc, dry = cables.load()[0]["views"], self.get_parameter("dry_run").value
        self.last = None
        self._need_arm()
        _, stamp = self._depth_frames(1)
        self.home_T, self.home_q = self._tool_pose(stamp), self.arm.q_deg()
        if dry:
            return "DRY RUN, nothing moved: a real run scans, takes the sticker cluster of the cable's colour as its location and moves over it for %d views" % len(vc["list"])
        reuse = self.get_parameter("reuse_scan").value == "true" and self.scan_dir is not None   # the pipeline allows it from the 2nd cable of a sequence on
        if reuse:
            try:
                self.color_target()
            except RuntimeError:   # the sticker is not in the saved scan: scan again
                reuse = False
        if not reuse:
            self.scan()
            self.color_target()
        tgt = np.asarray(self.target, float)
        specs = [[(e["az_deg"], vc["distance_m"] * s, e["tilt_deg"] * t) for s, t in ((1, 1), (1, 0.7), (1.2, 1), (1.2, 0.7))] for e in vc["list"]]
        plans = self._view_plans(tgt, specs, vc["tip_clear_mm"])
        out = self._capture_views(plans, vc, "color")
        (out / "target.json").write_text(json.dumps(dict(connector=self.get_parameter("connector").value, sticker_m=tgt.tolist())))
        self.color_dir = out
        return "cable at %s mm from the point cloud (%s); %d views over it, frames in %s" % (np.round(tgt[:2] * 1000), "scan %s reused" % self.scan_dir.name if reuse else "new scan", len(plans), out.name)

    def color_grasp(self):
        """HEAD MODE step 2, coloured pixels only: the first close view that sees the sticker goes through cloud mode's plan (sticker rectangle -> pads across its short side, depth below its top)."""
        self.last = None
        if self.home_T is None:
            raise RuntimeError("home pose unknown in this node session: run /grasp/color_scan first")
        d = getattr(self, "color_dir", None) or sorted((WORK / "color").glob("*/target.json"))[-1].parent
        info = json.loads((d / "target.json").read_text())
        name = self.get_parameter("connector").value
        if name and info["connector"] != name:
            raise RuntimeError("the saved views are of '%s' but the connector is '%s': run /grasp/color_scan again" % (info["connector"], name))
        g, tgt, errors = self._marker_g(), np.array(info["sticker_m"]), []
        views = [dict(np.load(p)) for p in sorted(d.glob("view_*.npz"))]
        cs = [self._view_centre(v["depth"], v["K"], v["T_BC"], v["color"], g, tgt) for v in views] if g.get("average_views") else None
        seen = [c for c in cs if c is not None] if cs else []
        for i, v in enumerate(views):
            shift, note = None, ""
            if len(seen) >= 2 and cs[i] is not None:   # a tilted view puts the cable ~9 mm toward its own camera side, the two sides cancel: plan at the mean centre of all views that see it
                shift = np.mean(seen, 0) - cs[i]
                note = " | centre = mean of %d views (this view's own centre moved %.1f mm)" % (len(seen), np.linalg.norm(shift) * 1e3)
            try:
                return self._cloud_plan(v["depth"], v["K"], v["T_BC"], v["color"], g, tgt, shift, note)
            except RuntimeError as e:
                errors.append("view %d: %s" % (i, e))
        raise RuntimeError("no close view gives a plan: " + "; ".join(errors))

    def _view_centre(self, depth, K, T_BC, color, g, target):
        """Where ONE close view puts the cable (xy, m): the rectangle centre _cloud_plan would use. None if the view gives no plan."""
        try:
            gp = marker_points(depth, color, K, T_BC, g, target)
            if "near_target_m" in g:
                gp = gp[np.linalg.norm(gp[:, :2] - np.asarray(target)[:2], axis=1) < g["near_target_m"]]
            return sticker_rect(color, K, T_BC, np.median(gp, 0), g)["center_xy"] if len(gp) >= g["min_marker_points"] else None
        except RuntimeError:
            return None

    def _view_plans(self, tgt, specs, tip_clear_mm):
        """[(azimuth deg, joints deg)]: per view the first (azimuth, distance, tilt) alternative whose fingertips stay clear and that has an IK solution."""
        Rh, plans, last = self.home_T[:3, :3] @ self.T_tool_cam[:3, :3], [], self.home_q
        for alts in specs:
            for alt in alts:
                az, T_BT = alt[0], cad_fit.close_view_pose(tgt, *alt, Rh) @ np.linalg.inv(self.T_tool_cam)
                if (T_BT @ self.T_tool_tcp)[2, 3] - tgt[2] < tip_clear_mm * 1e-3:   # fingertips would hang next to the connector
                    continue
                q = self.arm.ik_near(T_BT, [self.home_q, last], self.cfg["scan"]["max_joint_dev_deg"])
                if q is not None:
                    plans.append((az, q))
                    last = q
                    break
        if len(plans) < len(specs):
            raise RuntimeError("only %d of %d close views are reachable around %s (IK, floor or fingertip clearance %d mm): move the connector closer to the arm's centre "
                               "or change views distance_m / tilt_deg / tip_clear_mm" % (len(plans), len(specs), np.round(tgt, 3), tip_clear_mm))
        return plans

    def _capture_views(self, plans, vc, kind):
        """Move to each view, wait, save the median-depth frame as view_NN.npz in work/<kind>/<time>/, then go home. Returns the folder."""
        out = WORK / kind / time.strftime("%Y%m%d_%H%M%S")
        out.mkdir(parents=True, exist_ok=True)
        for k, (az, q) in enumerate(plans):
            self.arm.go_joints(q)
            time.sleep(vc["settle_s"])
            frames, stamp = self._depth_frames(vc["frames"])
            depth = np.nan_to_num(np.nanmedian(np.where(np.stack(frames) > 0, np.stack(frames), np.nan), 0)).astype(np.float32)
            T_BT = self._tool_pose(stamp)
            np.savez_compressed(out / ("view_%02d.npz" % k), depth=depth, color=self._color_bgr(), K=np.array(self.info.k).reshape(3, 3), T_BC=T_BT @ self.T_tool_cam, T_BT=T_BT)
            self.get_logger().info("%s view %d/%d captured (azimuth %d deg)" % (kind, k + 1, len(plans), az))
        self.arm.go_joints(self.home_q)   # close views done: back to home, the grasp is planned and run from there
        return out

    def _cloud_plan(self, depth, K, T_BC, color, g, target, shift_xy=None, note=""):
        """Cloud mode's plan from ONE close frame, from the coloured (marker) pixels only: sticker centre and height from their 3D median, axes and size from the blob in the image."""
        gc, gr = self.cfg["grasp"], self.cfg["gripper"]
        gp = marker_points(depth, color, K, T_BC, g, target)   # only the marker blob nearest to the target
        if "near_target_m" in g:   # the sticker must be where the cloud put it: a same-coloured thing elsewhere (a pink object on the table) is not it
            gp = gp[np.linalg.norm(gp[:, :2] - np.asarray(target)[:2], axis=1) < g["near_target_m"]]
        if len(gp) < g["min_marker_points"]:
            raise RuntimeError("only %d marker points in the close view: camera over the sticker? (/grasp/view)" % len(gp))
        c = np.median(gp, 0)
        gp = gp[np.linalg.norm(gp[:, :2] - c[:2], axis=1) < g["footprint_radius_m"]]  # stray marker specks elsewhere on the table are not the sticker
        rect = sticker_rect(color, K, T_BC, c, g)
        if shift_xy is not None:   # centre averaged over the views (color_grasp)
            rect = dict(rect, center_xy=rect["center_xy"] + shift_xy)
        if "jaw_yaw_deg" in g:   # predefined: the crib is fixed, and a blob's short side is a coin flip when it is nearly square. The blob only gives the sizes.
            a = np.radians(g["jaw_yaw_deg"])
            rect = dict(rect, short_axis=np.array([np.cos(a), np.sin(a)]), long_axis=np.array([-np.sin(a), np.cos(a)]))
        search, eff = self._search_on(), rect
        if g["extent_source"] == "footprint":  # axes and sizes from the head outline in the image (uses the dark body), centre from the sticker
            fp = housing_footprint(color, depth, K, T_BC, c, g)
            eff = dict(long_axis=fp["long_axis"], short_axis=fp["jaw_axis"], long_m=fp["length_m"], short_m=fp["width_m"], center_xy=rect["center_xy"])
        sz, how = g.get("support_z_m"), "fixed drop"
        if sz is not None:   # fingertips just above the crib top, pads over the whole plug: the crib top comes from the depth around the plug, the nominal value only as fallback
            Pc = cad_fit.backproject(depth, np.ones(depth.shape, bool), K, T_BC) / 1000
            m = support_height(Pc, c, g["support_ring_m"], self.cfg["scan"]["table_z_m"] + 0.015, c[2] - 0.002)
            sz, how = (m, "measured") if m is not None and abs(m - sz) <= g["support_tol_m"] else (sz, "nominal, measured %s" % ("none" if m is None else "%.1f mm" % (m * 1e3)))
        drop = c[2] - (sz + g["tip_above_support_m"]) if sz is not None else g["grasp_drop_m"]
        cands = sticker_candidates(eff, c, g, gr["finger_width_m"], gr["max_open_m"], gc["open_margin_m"], drop, search)
        if "jaw_yaw_deg" in g:   # fixed jaw direction: candidates at any other angle (+-10 deg steps, the other edge family) are dropped, not just ranked lower
            cands = [cd for cd in cands if abs((np.degrees(np.arctan2(cd["jaw"][1], cd["jaw"][0])) - g["jaw_yaw_deg"] + 90) % 180 - 90) < 1.0]
        if not cands:
            raise RuntimeError("no candidate: the sticker is wider than the gripper opening allows")
        grasps = self._grasps_from(cands)
        self.last = dict(ok=True, grasps=grasps, stamp=time.time(), cloud=gp, cluster=gp)
        run = WORK / "runs" / time.strftime("%Y%m%d_%H%M%S")
        run.mkdir(parents=True, exist_ok=True)
        self.last_run = run
        (run / "plan.json").write_text(json.dumps(dict(
            ok=True, method="marker_cloud_candidates", candidate_search=search, contact_faces=g["contact_faces"], extent_source=g["extent_source"], sticker_centroid_median_m=c, support_z_m=sz, centre_shift_xy_m=shift_xy,
            n_marker_points=len(gp), sticker_rect=rect, extents_used=eff, jaw_edge=g["jaw_edge"],
            n_candidates=len(cands), candidates=cands[:30]), indent=1, default=lambda o: np.asarray(o).tolist()))
        np.save(run / "marker_close_points.npy", gp.astype(np.float32))
        np.savez_compressed(run / "frame.npz", depth=depth, K=K, T_BC=T_BC, color=color)
        if sz is None:
            report_cloud_candidates(run / "plots", gp, rect, cands)
        else:   # colour flow: the one picture that shows where the plan lands
            t, k = np.asarray(target), cands[0]
            off = np.linalg.norm(k["p"][:2] - t[:2]) * 1e3
            caption = "jaw %.0f deg (base frame), gap %.1f mm, TCP (%.0f, %.0f, %.0f) mm\ncrib top %.1f mm (%s); the grasp point is %.0f mm from where the scan located the cable" % (
                np.degrees(np.arctan2(k["jaw"][1], k["jaw"][0])) % 180, k["width_m"] * 1e3, *(k["p"] * 1e3), sz * 1e3, how, off)
            cloud_overlay(run / "plots" / "grasp_overlay.png", color, K, T_BC, g, target, k, caption, gr["finger_width_m"] * 1e3, gr["finger_thickness_m"] * 1e3)
            name = self.get_parameter("connector").value
            plan_cloud(run / "plots" / "cloud.png", Pc, gp, k, (gr["finger_width_m"], gr["finger_thickness_m"], gr["finger_length_m"]), name, cables.load(name)[1]["colour"], sz)
        self._publish(self.last)
        b = cands[0]
        msg = "cloud mode (search %s, faces %s, extents from %s): sticker %.1f x %.1f mm; %d candidates; best: jaw along the %s edge, yaw %+.0f deg, offset %+.1f mm, pads touch faces %.1f mm wide, TCP (%.1f, %.1f, %.1f) mm, jaw (%.2f, %.2f), opening %.1f mm (run %s)" % (
            "ON" if search else "OFF", g["contact_faces"], g["extent_source"], rect["long_m"] * 1e3, rect["short_m"] * 1e3, len(cands), b["edge"], b["yaw_deg"], b["offset_m"] * 1e3, b["face_width_m"] * 1e3,
            *(b["p"] * 1e3), b["jaw"][0], b["jaw"][1], b["open_width_m"] * 1e3, run.name)
        return msg + ("" if sz is None else " | crib top %.1f mm (%s)" % (sz * 1e3, how)) + note

    def _grasps_from(self, cands):
        """Candidates -> grasp dicts (both jaw directions each, approach straight down, pre-grasp and lift along the approach), ranked."""
        gc, out = self.cfg["grasp"], []
        for cd in cands:
            z_G = np.asarray(cd.get("approach", [0.0, 0.0, -1.0]), float)   # CAD mode: down the fitted plug axis
            for flip in (1, -1):
                y = flip * np.asarray(cd["jaw"], float)
                y = (y - (y @ z_G) * z_G) / np.linalg.norm(y - (y @ z_G) * z_G)
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = np.stack([np.cross(y, z_G), y, z_G], 1), cd["p"]
                Tp, Tl = T.copy(), T.copy()
                Tp[:3, 3] -= z_G * gc["standoff_m"]
                Tl[:3, 3] -= z_G * gc["lift_m"]
                out.append(dict(T_BG=T, T_pre=Tp, T_lift=Tl, open_width_m=cd["open_width_m"], expected_closed_width_m=cd["width_m"],
                                zone_offset_m=cd["offset_m"], flip=flip, cost=cd["cost"]))
        return out

    def allow_grasp(self):
        """Explicit enable: until this is called, /grasp/execute only checks the motion."""
        self.set_parameters([Parameter("allow_grasp", Parameter.Type.BOOL, True)])
        return "grasp motion ENABLED (needs dry_run:=false too)"

    def execute(self):
        res = self.last
        if not res or not res["ok"]:
            raise RuntimeError("run /grasp/plan first")
        if time.time() - res["stamp"] > self.get_parameter("max_plan_age_s").value:
            raise RuntimeError("plan is stale, run /grasp/plan again")
        return self._run(res["grasps"][: res.get("tries") or self.get_parameter("max_candidates").value])

    def home(self):
        q = wrap180(self.cfg["scan"]["home_joints_deg"])
        self._need_arm()
        d = float(np.abs(q - self.arm.q_deg()).max())
        if self.get_parameter("dry_run").value:
            return "DRY RUN, nothing moved. Home is %.0f deg away (largest joint)" % d
        self.arm.go_joints(q)
        return "at home (was %.0f deg away)" % d

    def open_gripper(self):
        """Fully open the gripper if it is not (position > 0.05 rad = part or fully closed). Run start check; nothing moves in a dry run."""
        self._need_arm()
        pos = self.arm.grip_pos()
        if pos <= 0.05:
            return "gripper already open (%.3f rad)" % pos
        if self.get_parameter("dry_run").value:
            return "DRY RUN, gripper not moved: it is at %.3f rad (0 = open)" % pos
        self.arm.grip_to(0.0, self.cfg["gripper"]["close_effort"], rate=0.3)
        return "gripper was at %.3f rad, opened to %.3f rad" % (pos, self.arm.grip_pos())

    # ---------- the one motion path (analytic or learned grasp) ----------
    def _need_arm(self):
        if not self.arm.ready():
            raise RuntimeError("no joint states / controller actions / MoveIt IK: driver and move_group up? same ros_env.sh in every terminal?")

    def _run(self, grasps):
        self._need_scan()
        self._need_arm()
        dry, gp, log = self.get_parameter("dry_run").value, self.cfg["gripper"], []
        to_tool, dev = np.linalg.inv(self.T_tool_tcp), self.cfg["grasp"].get("max_joint_dev_deg", self.cfg["scan"]["max_joint_dev_deg"])
        chosen, i = None, 0
        while i < len(grasps) and chosen is None:  # check the whole pick of a candidate before moving: pre-grasp IK, descent, lift
            pair = grasps[i:i + 2] if grasps[i]["flip"] == 1 and i + 1 < len(grasps) and grasps[i + 1]["flip"] == -1 else grasps[i:i + 1]   # a candidate and its flipped jaw
            ok = []
            for k, g in enumerate(pair, i):
                plan, why = self.arm.plan_chain(g["T_pre"] @ to_tool, g["T_BG"] @ to_tool, g["T_lift"] @ to_tool, dev)
                line = "candidate %d (%.0f mm, flip %+d): %s" % (k, g["zone_offset_m"] * 1e3, g["flip"], why)
                log.append(line)
                if plan:
                    ok.append((abs(plan["q_pre"][5] - self.arm.q_deg()[5]), k, g, plan, line))
            if ok:   # both flips close the same way: take the one that turns the wrist less
                _, _, g, plan, line = min(ok, key=lambda t: t[:2])
                chosen = (g, plan, line)
            i += len(pair)
        self.get_logger().info("; ".join(log))
        if chosen is None:
            raise RuntimeError("no candidate passed the motion check: " + "; ".join(log))
        g, plan, line = chosen
        if dry or not self.get_parameter("allow_grasp").value:  # grasp motion needs dry_run:=false AND allow_grasp:=true
            return "NOT EXECUTED (dry_run or allow_grasp:=false), motion checked only. " + line
        self.last = None   # a plan moves the arm once; the next grasp needs a fresh plan

        if self.arm.grip_pos() > 0.05:   # left closed or part-closed: open fully first (opening only, nothing closes before the grasp)
            self.arm.grip_to(0.0, gp["close_effort"], rate=0.3)
        open_pos = float(np.interp(g["open_width_m"], self.wid_tab[::-1], self.pos_tab[::-1]))
        self.arm.approach(plan, at_pre_grasp=lambda: self.arm.grip_to(open_pos, gp["close_effort"], rate=0.3))  # the jaw opening is set up at the pre-grasp pose, just before the descent, not at the start of the long move
        pos, contact = self.arm.grip_to(gp["close_cmd"], gp["close_effort"], rate=0.2)
        held = contact or grasp_held(pos, gp)
        width = float(np.interp(pos, self.pos_tab, self.wid_tab))
        exp = g["expected_closed_width_m"]
        self.get_logger().info("gripper stopped at %.3f (empty >= %.3f), ~%.1f mm, expected %s mm: %s" % (
            pos, gp["empty_frac"] * gp["close_cmd"], width * 1e3, "?" if exp is None else "%.1f" % (exp * 1e3),
            "held" if held else "closed on nothing"))
        self.arm.retreat(plan)  # retreat either way; a failed grasp ends the cycle for a human to reset
        seen, tips, table = self._object_in_hand()  # the finger reading cannot see thin objects (HW7 docs 3.7), so the camera decides too
        self.get_logger().info("wrist camera after the lift: depth between the tips %.3f m, table %.3f m -> %s" % (tips, table, "object in hand" if seen else "nothing between the tips"))
        return "%s (finger check: %s, wrist camera: %s); fingers stopped at ~%.1f mm; camera depth between the tips %.3f m, table %.3f m" % (   # measured and reported, no longer a gate
            "held" if (held or seen) else "NOT confirmed by either check", "yes" if held else "no", "yes" if seen else "no", width * 1e3, tips, table)

    # ---------- RViz ----------
    def _cloud(self, pts):
        h = Header(frame_id=BASE, stamp=self.get_clock().now().to_msg())
        return point_cloud2.create_cloud_xyz32(h, np.asarray(pts, np.float32)[:: max(1, len(pts) // 300000)])

    def _publish(self, res):
        self.pub_scene.publish(self._cloud(res["cloud"]))
        if res["cluster"] is not None:
            self.pub_cluster.publish(self._cloud(res["cluster"]))
        gp = self.cfg["gripper"]
        ms = MarkerArray()
        ms.markers.append(Marker(action=Marker.DELETEALL))

        def cube(mid, T, size, rgba):
            m = Marker(type=Marker.CUBE, id=mid, ns="grasp")
            m.header.frame_id = BASE
            m.pose = pose_msg(T)
            m.scale.x, m.scale.y, m.scale.z = (float(s) for s in size)
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        fw, ft, fl, below = (gp["finger_width_m"], gp["finger_thickness_m"], gp["finger_length_m"], gp["finger_tip_below_tcp_m"])
        for k, g in enumerate(res["grasps"]):
            for j, sgn in enumerate((1, -1)):
                T = np.eye(4)
                T[:3, 3] = [0, sgn * (g["open_width_m"] / 2 + ft / 2), -(fl - below) / 2]
                rgba = (0.1, 0.9, 0.2, 0.9) if k == 0 else (0.9, 0.9, 0.2, 0.25)
                ms.markers.append(cube(10 + 2 * k + j, g["T_BG"] @ T, (fw, ft, fl + below), rgba))
        self.pub_marks.publish(ms)


def main():
    rclpy.init()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(GraspNode())
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
