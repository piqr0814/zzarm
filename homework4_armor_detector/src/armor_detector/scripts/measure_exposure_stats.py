#!/usr/bin/env python3
"""
实机多曝光像素读数对比采集工具（供上午连接工业相机测试使用）。
订阅指定图像话题，统计当前画面下最亮灯条区域与全图背景的灰度/R-B均值与最大值。
"""
import argparse
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image


class ExposureProbeNode(Node):
    def __init__(self, topic: str, count: int):
        super().__init__("exposure_probe_node")
        self.target_count = count
        self.samples = []
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub = self.create_subscription(Image, topic, self.cb, qos)

    def cb(self, msg: Image):
        if msg.encoding != "bgr8" or msg.width == 0 or msg.height == 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.step))[:, : msg.width * 3]
        bgr = arr.reshape((msg.height, msg.width, 3))
        gray = (0.114 * bgr[:, :, 0] + 0.587 * bgr[:, :, 1] + 0.299 * bgr[:, :, 2]).astype(np.float32)
        hi = gray[gray > 100.0]
        bg_mean = float(np.mean(gray))
        hi_med = float(np.median(hi)) if hi.size > 0 else 0.0
        hi_max = float(np.max(gray))
        self.samples.append((bg_mean, hi_med, hi_max, int(hi.size)))
        if len(self.samples) >= self.target_count:
            bg = np.mean([s[0] for s in self.samples])
            med = np.mean([s[1] for s in self.samples])
            mx = np.mean([s[2] for s in self.samples])
            cnt = np.mean([s[3] for s in self.samples])
            print(f"[实测统计 {len(self.samples)} 帧均值] 全图背景均值={bg:.2f} | 高亮区域(>100)中位数={med:.1f} | 最大灰度={mx:.1f} | 高亮像素数={cnt:.0f}")
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/camera/image_raw")
    parser.add_argument("--frames", type=int, default=15)
    args = parser.parse_args()
    rclpy.init()
    node = ExposureProbeNode(args.topic, args.frames)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
