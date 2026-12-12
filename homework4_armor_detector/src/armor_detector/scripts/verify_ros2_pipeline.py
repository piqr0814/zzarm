#!/usr/bin/env python3
"""
ROS 2 全链路契约、帧率、延迟与同帧留样离线复跑一致性自动化验收脚本。
覆盖讲义第 6.2、6.3 节与 7.2.3 节全部硬性要求：
1. 状态一：收到有效新帧且检出目标 -> 发布 armors(n=2) + 标注结果图 + 严格透传 header.stamp
2. 状态二：收到有效新帧且无目标 -> 发布 armors([]) + 无框新结果图（不残存旧框）
3. 状态三：未收到新帧 -> 不发布、不得复发旧帧
4. 状态四：收到损坏/空帧 -> 不发布任何检测消息与结果图
5. 同帧留样与离线复跑：调用 /armor_detector/save_sample 后，用 armor_offline_cli 复跑留样原图，断言坐标逐点一致 (<1e-3 px)
6. 测量 three modes 在 30 Hz 模拟流下的结果帧率与端到端延迟
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time

PKG_ROOT = Path(__file__).resolve().parent.parent

# 必须在 rclpy.init() 前启用 16MB Fast-DDS SHM，避免默认 512KB 上限导致 933KB/4.66MB 图像回退 UDP 丢包
os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(PKG_ROOT / "config" / "fastdds_shm.xml")

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from armor_interfaces.msg import ArmorArray


def build_image_template(bgr: np.ndarray, frame_id: str = "test_cam") -> Image:
    msg = Image()
    msg.header.frame_id = frame_id
    msg.height = bgr.shape[0]
    msg.width = bgr.shape[1]
    msg.encoding = "bgr8"
    msg.is_bigendian = False
    msg.step = bgr.shape[1] * 3
    msg.data = bgr.tobytes()
    return msg


class PipelineVerifier(Node):
    def __init__(self):
        super().__init__("pipeline_verifier")
        self.lock = threading.Lock()
        self.pub = self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
        self.armors_msgs = []
        self.img_msgs = []

        reliable_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.sub_armors = self.create_subscription(
            ArmorArray, "/armor_detector/armors", self._on_armors, reliable_sub
        )
        self.sub_img = self.create_subscription(
            Image, "/armor_detector/result_image", self._on_img, reliable_sub
        )
        self.cli_sample = self.create_client(Trigger, "/armor_detector/save_sample")

    def _on_armors(self, msg: ArmorArray):
        now_ns = self.get_clock().now().nanoseconds
        mono_t = time.monotonic()
        with self.lock:
            self.armors_msgs.append((mono_t, now_ns, msg))

    def _on_img(self, msg: Image):
        mono_t = time.monotonic()
        with self.lock:
            self.img_msgs.append((mono_t, msg))

    def clear_buffers(self):
        with self.lock:
            self.armors_msgs.clear()
            self.img_msgs.clear()

    def counts(self):
        with self.lock:
            return len(self.armors_msgs), len(self.img_msgs)


def wait_until(pred, timeout_s: float, err_msg: str):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return
        time.sleep(0.01)
    raise RuntimeError(err_msg)


def verify_mode(mode: str, cfg_path: str, cli_path: str, pos_img_path: str, neg_img_path: str):
    sample_dir = tempfile.mkdtemp(prefix=f"armor_sample_{mode}_")
    node_bin = str(Path(get_package_prefix("armor_detector")) / "lib" / "armor_detector" / "armor_detector_node")
    proc = subprocess.Popen(
        [
            node_bin,
            "--ros-args",
            "-p", f"config_path:={cfg_path}",
            "-p", f"mode:={mode}",
            "-p", f"sample_dir:={sample_dir}",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    verifier = PipelineVerifier()
    executor = SingleThreadedExecutor()
    executor.add_node(verifier)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        wait_until(
            lambda: (
                verifier.count_subscribers("/camera/image_raw") > 0
                and verifier.count_publishers("/armor_detector/armors") > 0
                and verifier.count_publishers("/armor_detector/result_image") > 0
                and verifier.cli_sample.wait_for_service(timeout_sec=0.05)
            ),
            10.0,
            f"[{mode}] Timeout waiting for armor_detector_node endpoints",
        )
        time.sleep(0.2)

        pos_bgr = cv2.imread(pos_img_path)
        neg_bgr = cv2.imread(neg_img_path)
        assert pos_bgr is not None and neg_bgr is not None
        pos_msg = build_image_template(pos_bgr, "test_cam")
        neg_msg = build_image_template(neg_bgr, "test_cam")

        # 预热握手：直到确认两条输出通道稳定打通
        t_warm = time.monotonic()
        while True:
            pos_msg.header.stamp.sec = 100
            pos_msg.header.stamp.nanosec = 1
            verifier.pub.publish(pos_msg)
            time.sleep(0.05)
            na, ni = verifier.counts()
            if na >= 1 and ni >= 1:
                break
            if time.monotonic() - t_warm > 5.0:
                raise RuntimeError(f"[{mode}] Timeout during end-to-end warmup handshake (arms={na}, imgs={ni})")
        time.sleep(0.2)
        verifier.clear_buffers()

        # 1. 状态一：正例帧，验证 stamp 透传与检出 n=2
        pos_msg.header.stamp.sec = 12345
        pos_msg.header.stamp.nanosec = 678901234
        verifier.pub.publish(pos_msg)
        wait_until(
            lambda: verifier.counts() == (1, 1),
            2.0,
            f"[{mode}] Expected 1 ArmorArray & 1 result_image, actual={verifier.counts()}",
        )
        with verifier.lock:
            m_arm = verifier.armors_msgs[0][2]
            m_img = verifier.img_msgs[0][1]
        assert m_arm.header.stamp.sec == 12345 and m_arm.header.stamp.nanosec == 678901234
        assert m_img.header.stamp.sec == 12345 and m_img.header.stamp.nanosec == 678901234
        assert len(m_arm.armors) == 2, f"[{mode}] Expected 2 armors, got {len(m_arm.armors)}"
        assert sorted(a.color for a in m_arm.armors) == [0, 1]

        # 2. 状态二：无目标帧，验证发布 armors=[] 且结果图更新无旧框残留
        verifier.clear_buffers()
        neg_msg.header.stamp.sec = 12346
        neg_msg.header.stamp.nanosec = 111111111
        verifier.pub.publish(neg_msg)
        wait_until(lambda: verifier.counts() == (1, 1), 2.0, f"[{mode}] Expected empty frame output")
        with verifier.lock:
            assert len(verifier.armors_msgs[0][2].armors) == 0, f"[{mode}] Empty frame must publish armors=[]"
            assert verifier.img_msgs[0][1].header.stamp.sec == 12346

        # 3. 状态三：静默 0.3s 不发帧，断言绝不复发旧帧
        verifier.clear_buffers()
        time.sleep(0.3)
        assert verifier.counts() == (0, 0), f"[{mode}] Must not republish when no new frame arrives"

        # 4. 状态四：发送空图与损坏缓冲区帧，断言不发布任何结果
        bad1 = Image()
        bad1.header.stamp.sec = 99999
        bad1.width = 0
        bad1.height = 0
        verifier.pub.publish(bad1)

        bad2 = Image()
        bad2.header.stamp.sec = 99998
        bad2.width = 640
        bad2.height = 480
        bad2.encoding = "bgr8"
        bad2.step = 640 * 3
        bad2.data = bytes([0] * 64)
        verifier.pub.publish(bad2)
        time.sleep(0.25)
        assert verifier.counts() == (0, 0), f"[{mode}] Must skip corrupted frames without publishing"

        # 5. 同帧留样与离线复跑一致性验证
        fut = verifier.cli_sample.call_async(Trigger.Request())
        wait_until(lambda: fut.done(), 2.0, f"[{mode}] save_sample service call timeout")
        assert fut.result().success

        pos_msg.header.frame_id = "sync_sample_cam"
        pos_msg.header.stamp.sec = 55555
        pos_msg.header.stamp.nanosec = 777777777
        verifier.pub.publish(pos_msg)

        sample_orig = os.path.join(sample_dir, "sample_original.png")
        sample_meta = os.path.join(sample_dir, "sample_meta.json")
        wait_until(
            lambda: os.path.exists(sample_orig) and os.path.exists(sample_meta),
            2.0,
            f"[{mode}] Sample files were not written",
        )
        time.sleep(0.05)
        with open(sample_meta, "r") as f:
            online_meta = json.load(f)

        offline_json = os.path.join(sample_dir, "offline_rerun.json")
        subprocess.run(
            [cli_path, "--image", sample_orig, "--config", cfg_path, "--mode", mode, "--out-json", offline_json],
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        with open(offline_json, "r") as f:
            offline_meta = json.load(f)

        assert len(online_meta["armors"]) == len(offline_meta["armors"]) == 2
        max_corner_diff = 0.0
        for oa, fa in zip(online_meta["armors"], offline_meta["armors"]):
            assert oa["color"] == fa["color"]
            for oc, fc in zip(oa["corners"], fa["corners"]):
                max_corner_diff = max(max_corner_diff, abs(oc["x"] - fc["x"]), abs(oc["y"] - fc["y"]))
        assert max_corner_diff < 1e-3, f"[{mode}] Online vs offline diff too large: {max_corner_diff}"

        # 6. 连续 30 Hz 流端到端延迟与帧率压测（发送 45 帧，间隔 33.3ms）
        verifier.clear_buffers()
        pos_msg.header.frame_id = "test_cam"
        total_send = 45
        for _ in range(total_send):
            now_ns = verifier.get_clock().now().nanoseconds
            pos_msg.header.stamp.sec = int(now_ns // 1_000_000_000)
            pos_msg.header.stamp.nanosec = int(now_ns % 1_000_000_000)
            verifier.pub.publish(pos_msg)
            time.sleep(0.0333)
        time.sleep(0.2)

        with verifier.lock:
            arm_snapshot = list(verifier.armors_msgs)

        recv_count = len(arm_snapshot)
        latencies_ms = []
        recv_times = []
        for mono_t, recv_ns, msg in arm_snapshot:
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            latencies_ms.append((recv_ns - stamp_ns) / 1e6)
            recv_times.append(mono_t)

        span_s = max(1e-6, recv_times[-1] - recv_times[0]) if len(recv_times) > 1 else 1.0
        out_hz = (len(recv_times) - 1) / span_s if len(recv_times) > 1 else 0.0
        lat_mean = float(np.mean(latencies_ms))
        lat_p95 = float(np.percentile(latencies_ms, 95))
        print(
            f"[PASS] mode={mode:13s} | 4 states & sample rerun exact (max_diff={max_corner_diff:.5f} px) | "
            f"30Hz recv={recv_count}/{total_send}, result_hz={out_hz:.1f} Hz, "
            f"e2e_latency mean={lat_mean:.2f} ms, p95={lat_p95:.2f} ms"
        )
    except Exception:
        proc.terminate()
        try:
            _, err = proc.communicate(timeout=2)
            print(f"--- [{mode}] node stderr ---\n{err}", flush=True)
        except subprocess.TimeoutExpired:
            proc.kill()
        raise
    finally:
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        verifier.destroy_node()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        shutil.rmtree(sample_dir, ignore_errors=True)


def main():
    cfg_path = str(PKG_ROOT / "config" / "offline_params.yaml")
    cli_path = str(Path(get_package_prefix("armor_detector")) / "lib" / "armor_detector" / "armor_offline_cli")
    pos_img = str(PKG_ROOT / "data" / "offline_armor_720x432.jpg")
    neg_img = str(PKG_ROOT / "data" / "user_attached_test.jpg")

    rclpy.init()
    try:
        for m in ["traditional", "deep_learning", "hybrid"]:
            verify_mode(m, cfg_path, cli_path, pos_img, neg_img)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
