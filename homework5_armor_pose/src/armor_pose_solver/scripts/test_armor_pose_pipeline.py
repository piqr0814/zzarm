#!/usr/bin/env python3
"""
第四讲（上）装甲板 PnP 离线合成测试 + ROS 2 全链路（mock -> detector -> pose -> save_sample -> 离线复算）验证脚本。
"""
import json
import os
import shutil
import subprocess
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory

os.environ.setdefault(
    "FASTRTPS_DEFAULT_PROFILES_FILE",
    os.path.join(get_package_share_directory("armor_detector"), "config", "fastdds_shm.xml"),
)

import cv2
import numpy as np
import rclpy
from armor_interfaces.msg import ArmorPoseArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger


def verify_synthetic_armor_pnp(pose_cli: str, cam_yml: str, pose_cfg: str):
    fs = cv2.FileStorage(cam_yml, cv2.FILE_STORAGE_READ)
    K = fs.getNode("camera_matrix").mat()
    D = fs.getNode("distortion_coefficients").mat()
    fs.release()

    hw, hh = 0.135 * 0.5, 0.055 * 0.5
    obj_pts = np.array([[-hw, -hh, 0], [hw, -hh, 0], [hw, hh, 0], [-hw, hh, 0]], dtype=np.float64)

    cases = [
        ("near_1.0m", (0.02, -0.04, 0.01), (0.00, 0.00, 1.00)),
        ("far_3.0m", (-0.03, 0.05, -0.02), (0.05, -0.03, 3.00)),
        ("edge_1.5m", (0.04, 0.10, 0.02), (0.38, 0.22, 1.50)),
        ("tilt30_1.6m", (0.12, -0.523, 0.05), (-0.12, 0.06, 1.60)),
    ]

    tmp = tempfile.mkdtemp(prefix="armor_pnp_syn_")
    try:
        print("=== 1. Armor PnP 4-Condition Synthetic Verification ===")
        for name, rv, tv in cases:
            rvec_gt = np.array(rv, dtype=np.float64)
            tvec_gt = np.array(tv, dtype=np.float64)
            proj, _ = cv2.projectPoints(obj_pts, rvec_gt, tvec_gt, K, D)
            pts = proj.reshape(4, 2)

            in_json = os.path.join(tmp, f"{name}_in.json")
            out_json = os.path.join(tmp, f"{name}_out.json")
            with open(in_json, "w") as f:
                json.dump({
                    "armors": [{"color": 0, "corners": [{"x": float(p[0]), "y": float(p[1])} for p in pts]}]
                }, f)

            subprocess.run(
                [pose_cli, "--camera-yaml", cam_yml, "--detections-json", in_json, "--pose-config", pose_cfg, "--out-json", out_json],
                check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE
            )
            with open(out_json) as f:
                res = json.load(f)
            assert len(res["poses"]) == 1
            p = res["poses"][0]
            t_est = np.array(p["tvec"])
            err_pct = np.linalg.norm(t_est - tvec_gt) / np.linalg.norm(tvec_gt) * 100.0
            print(f"  [{name:12s}] gt={tvec_gt.round(3)} est={t_est.round(4)} | pos_err={err_pct:.4f}% | RMS={p['reprojection_rms']:.4f}px")
            assert err_pct < 0.1 and p["reprojection_rms"] < 0.05
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def verify_ros2_pose_pipeline(det_bin: str, det_cfg: str, pose_bin: str, pose_cli: str, cam_yml: str, pose_cfg: str):
    print("=== 2. Armor Detector + Pose Solver ROS 2 End-to-End Verification ===")
    pkg_root = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    det_share = get_package_share_directory("armor_detector")
    live_sample = os.path.join(pkg_root, "results", "live_cond1_original.png")
    if not os.path.exists(live_sample):
        live_sample = os.path.join(det_share, "data", "offline_armor_720x432.jpg")
    pos_bgr = cv2.imread(live_sample)
    assert pos_bgr is not None
    neg_bgr = np.zeros_like(pos_bgr)

    tmp = tempfile.mkdtemp(prefix="armor_pose_ros_")
    sample_dir = os.path.join(tmp, "samples")
    det_proc = subprocess.Popen(
        [det_bin, "--ros-args", "-p", f"config_path:={det_cfg}", "-p", "mode:=hybrid"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    pose_proc = subprocess.Popen(
        [pose_bin, "--ros-args", "-p", f"camera_yaml:={cam_yml}", "-p", f"pose_config:={pose_cfg}", "-p", f"sample_dir:={sample_dir}"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )

    class Verifier(Node):
        def __init__(self):
            super().__init__("pose_pipe_verifier")
            self.lock = threading.Lock()
            self.poses = []
            self.dbg_imgs = []
            self.pub = self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
            r = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
            self.create_subscription(ArmorPoseArray, "/armor_pose/poses", self._on_p, r)
            self.create_subscription(Image, "/armor_pose/debug_image", self._on_i, r)
            self.cli = self.create_client(Trigger, "/armor_pose/save_sample")

        def _on_p(self, m):
            with self.lock:
                self.poses.append(m)

        def _on_i(self, m):
            with self.lock:
                self.dbg_imgs.append(m)

    rclpy.init()
    v = Verifier()
    ex = SingleThreadedExecutor()
    ex.add_node(v)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    try:
        t0 = time.monotonic()
        while (
            v.count_subscribers("/camera/image_raw") < 2
            or v.count_publishers("/armor_pose/poses") == 0
            or v.count_publishers("/armor_pose/debug_image") == 0
            or not v.cli.wait_for_service(timeout_sec=0.05)
        ):
            time.sleep(0.02)
            assert time.monotonic() - t0 < 10.0, "Timeout waiting for detector + pose nodes"
        time.sleep(0.25)

        def make_msg(bgr, sec, nsec):
            m = Image()
            m.header.stamp.sec = sec
            m.header.stamp.nanosec = nsec
            m.header.frame_id = "hik_camera_optical_frame"
            m.height, m.width, m.encoding, m.step = bgr.shape[0], bgr.shape[1], "bgr8", bgr.shape[1] * 3
            m.data = bgr.tobytes()
            return m

        pos_msg = make_msg(pos_bgr, 100, 1)
        neg_msg = make_msg(neg_bgr, 200, 1)

        # 预热握手
        tw = time.monotonic()
        while True:
            v.pub.publish(pos_msg)
            time.sleep(0.08)
            with v.lock:
                if len(v.poses) >= 1 and len(v.dbg_imgs) >= 1:
                    break
            assert time.monotonic() - tw < 6.0, "Warmup timeout"
        time.sleep(0.15)
        with v.lock:
            v.poses.clear()
            v.dbg_imgs.clear()

        # 1. 触发同步留样 + 发一帧真实海康 1440x1080 红3画面
        fut = v.cli.call_async(Trigger.Request())
        while not fut.done():
            time.sleep(0.01)
        assert fut.result().success

        pos_msg.header.stamp.sec = 7777
        pos_msg.header.stamp.nanosec = 888999
        v.pub.publish(pos_msg)

        ts = time.monotonic()
        while time.monotonic() - ts < 3.0:
            with v.lock:
                if len(v.poses) == 1 and len(v.dbg_imgs) == 1 and os.path.exists(os.path.join(sample_dir, "pose_sample_output.json")):
                    break
            time.sleep(0.02)
        with v.lock:
            assert len(v.poses) == 1 and len(v.dbg_imgs) == 1
            p_msg = v.poses[0]
            assert p_msg.header.stamp.sec == 7777 and p_msg.header.stamp.nanosec == 888999
            assert len(p_msg.poses) == 1
            online_pose = p_msg.poses[0]
            print(f"  [Live 1440x1080] color={online_pose.color} tvec={list(np.round(online_pose.tvec, 4))} m | RMS={online_pose.reprojection_rms:.3f} px")

        # 2. 离线 CLI 复算比对（误差 < 1e-5）
        rerun_json = os.path.join(tmp, "rerun.json")
        subprocess.run(
            [pose_cli, "--camera-yaml", cam_yml,
             "--detections-json", os.path.join(sample_dir, "pose_sample_input.json"),
             "--pose-config", pose_cfg, "--out-json", rerun_json],
            check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        with open(rerun_json) as f:
            off = json.load(f)["poses"][0]
        diff_t = max(abs(online_pose.tvec[k] - off["tvec"][k]) for k in range(3))
        diff_r = max(abs(online_pose.rvec[k] - off["rvec"][k]) for k in range(3))
        print(f"  [Offline rerun match] max_t_diff={diff_t:.8f} m, max_r_diff={diff_r:.8f} rad")
        assert diff_t < 1e-5 and diff_r < 1e-5

        # 3. 空目标帧验证：发布 poses=[] 且刷新无框 debug_image
        with v.lock:
            v.poses.clear()
            v.dbg_imgs.clear()
        neg_msg.header.stamp.sec = 7778
        neg_msg.header.stamp.nanosec = 111
        v.pub.publish(neg_msg)
        ts = time.monotonic()
        while time.monotonic() - ts < 3.0:
            with v.lock:
                if len(v.poses) == 1 and len(v.dbg_imgs) == 1:
                    break
            time.sleep(0.02)
        with v.lock:
            assert len(v.poses) == 1 and len(v.poses[0].poses) == 0
            assert len(v.dbg_imgs) == 1 and v.dbg_imgs[0].header.stamp.sec == 7778
        print("[PASS] Empty frame contract & online-offline exact match verified!")
    finally:
        ex.shutdown()
        th.join(timeout=1.0)
        v.destroy_node()
        rclpy.shutdown()
        for p in (pose_proc, det_proc):
            p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    det_share = get_package_share_directory("armor_detector")
    det_prefix = get_package_prefix("armor_detector")
    pose_share = get_package_share_directory("armor_pose_solver")
    pose_prefix = get_package_prefix("armor_pose_solver")

    cam_yml = os.path.join(pose_share, "config", "camera_default_1440x1080.yml")
    pose_cfg = os.path.join(pose_share, "config", "pose_params.yaml")
    pose_cli = os.path.join(pose_prefix, "lib", "armor_pose_solver", "armor_pose_offline_cli")
    pose_bin = os.path.join(pose_prefix, "lib", "armor_pose_solver", "armor_pose_node")
    det_bin = os.path.join(det_prefix, "lib", "armor_detector", "armor_detector_node")
    det_cfg = os.path.join(det_share, "config", "camera_params.yaml")

    verify_synthetic_armor_pnp(pose_cli, cam_yml, pose_cfg)
    verify_ros2_pose_pipeline(det_bin, det_cfg, pose_bin, pose_cli, cam_yml, pose_cfg)


if __name__ == "__main__":
    main()
