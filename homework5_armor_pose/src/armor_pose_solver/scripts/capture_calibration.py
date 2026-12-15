#!/usr/bin/env python3
"""
交互式工业相机标定图采集工具。
订阅 /camera/image_raw，实时检测 9x6 内角点与九宫格画面覆盖率：
  - [Space] 保存到标定集 (--calib-dir)
  - [h]     保存到留出验证集 (--holdout-dir，讲义要求至少 3 张)
  - [q/ESC] 退出
"""
import argparse
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class CalibCapturer(Node):
    def __init__(self, topic: str):
        super().__init__("calib_capturer")
        self.lock = threading.Lock()
        self.latest_bgr = None
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.sub = self.create_subscription(Image, topic, self._cb, qos)

    def _cb(self, msg: Image):
        if msg.encoding != "bgr8" or msg.width == 0 or msg.height == 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.step))[:, : msg.width * 3]
        bgr = arr.reshape((msg.height, msg.width, 3)).copy()
        with self.lock:
            self.latest_bgr = bgr


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/camera/image_raw")
    parser.add_argument("--calib-dir", default="calib_images")
    parser.add_argument("--holdout-dir", default="holdout_images")
    parser.add_argument("--cols", type=int, default=9)
    parser.add_argument("--rows", type=int, default=6)
    args = parser.parse_args()

    os.makedirs(args.calib_dir, exist_ok=True)
    os.makedirs(args.holdout_dir, exist_ok=True)

    rclpy.init()
    node = CalibCapturer(args.topic)
    spin_th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_th.start()

    grid_hits = np.zeros((3, 3), dtype=int)
    calib_cnt = 0
    holdout_cnt = 0

    print("等待相机图像流... 操作键: [Space]=存标定图, [h]=存留出图(>=3张), [q]=退出")
    try:
        while rclpy.ok():
            with node.lock:
                frame = None if node.latest_bgr is None else node.latest_bgr.copy()
            if frame is None:
                time.sleep(0.02)
                continue

            vis = frame.copy()
            h, w = vis.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            # 先在缩略图上快检提示用户，避免界面卡顿
            small = cv2.resize(gray, (w // 2, h // 2))
            found, corners = cv2.findChessboardCorners(
                small, (args.cols, args.rows), cv2.CALIB_CB_FAST_CHECK | cv2.CALIB_CB_ADAPTIVE_THRESH
            )
            cx_grid, cy_grid = -1, -1
            if found:
                corners_full = corners * 2.0
                cv2.drawChessboardCorners(vis, (args.cols, args.rows), corners_full, found)
                center = np.mean(corners_full.reshape(-1, 2), axis=0)
                cx_grid = int(np.clip(center[0] / (w / 3.0), 0, 2))
                cy_grid = int(np.clip(center[1] / (h / 3.0), 0, 2))

            # 画九宫格与覆盖状态
            for i in range(1, 3):
                cv2.line(vis, (w * i // 3, 0), (w * i // 3, h), (90, 90, 90), 1)
                cv2.line(vis, (0, h * i // 3), (w, h * i // 3), (90, 90, 90), 1)

            status = f"calib={calib_cnt} holdout={holdout_cnt} | board={'OK' if found else 'NOT FOUND'} | [Space]=calib [h]=holdout [q]=quit"
            cv2.putText(vis, status, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0) if found else (0, 120, 255), 2)

            disp = cv2.resize(vis, (min(1280, w), int(min(1280, w) * h / w)))
            cv2.imshow("Calibration Capture", disp)
            key = cv2.waitKey(20) & 0xFF
            if key == ord("q") or key == 27:
                break
            elif key == ord(" ") and found:
                out_p = os.path.join(args.calib_dir, f"calib_{calib_cnt:03d}.png")
                cv2.imwrite(out_p, frame)
                calib_cnt += 1
                if cx_grid >= 0:
                    grid_hits[cy_grid, cx_grid] += 1
                print(f"[CALIB SAVED] {out_p} (grid hits:\n{grid_hits})")
            elif key == ord("h") and found:
                out_p = os.path.join(args.holdout_dir, f"holdout_{holdout_cnt:03d}.png")
                cv2.imwrite(out_p, frame)
                holdout_cnt += 1
                print(f"[HOLDOUT SAVED] {out_p}")
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
