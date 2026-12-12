#!/usr/bin/env python3
"""
统计离线原图上红/蓝灯条像素与背景像素在灰度及颜色差上的分布，
输出统计表数据并生成直方图 PNG（使用 OpenCV + NumPy）。
"""
import argparse
import os
import cv2
import numpy as np


def compute_hist(vals: np.ndarray, bins: int, rng: tuple) -> np.ndarray:
    hist, _ = np.histogram(vals, bins=bins, range=rng)
    return hist


def draw_histogram_panel(
    canvas: np.ndarray,
    rect: tuple,
    bg_vals: np.ndarray,
    fg_vals: np.ndarray,
    title: str,
    xlabel: str,
    rng: tuple,
    bins: int = 50,
):
    x0, y0, w, h = rect
    pad_l, pad_r, pad_t, pad_b = 70, 20, 45, 50
    px0, py0 = x0 + pad_l, y0 + pad_t
    pw, ph = w - pad_l - pad_r, h - pad_t - pad_b

    cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), (245, 245, 245), -1)
    cv2.rectangle(canvas, (px0, py0), (px0 + pw, py0 + ph), (255, 255, 255), -1)
    cv2.rectangle(canvas, (px0, py0), (px0 + pw, py0 + ph), (160, 160, 160), 1)

    bg_hist = compute_hist(bg_vals, bins, rng)
    fg_hist = compute_hist(fg_vals, bins, rng)
    max_log = max(np.log10(max(int(bg_hist.max()), 1) + 1.0), 1.0)

    bar_w = pw / float(bins)
    for i in range(bins):
        bx1 = int(round(px0 + i * bar_w))
        bx2 = int(round(px0 + (i + 1) * bar_w)) - 1
        if bx2 < bx1:
            bx2 = bx1
        if bg_hist[i] > 0:
            bh = int(round((np.log10(bg_hist[i] + 1.0) / max_log) * (ph - 10)))
            cv2.rectangle(canvas, (bx1, py0 + ph - bh), (bx2, py0 + ph), (185, 190, 198), -1)
        if fg_hist[i] > 0:
            fh = int(round((np.log10(fg_hist[i] + 1.0) / max_log) * (ph - 10)))
            cv2.rectangle(canvas, (bx1, py0 + ph - fh), (bx2, py0 + ph), (40, 110, 235), -1)

    cv2.putText(canvas, title, (px0, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (30, 30, 30), 2, cv2.LINE_AA)
    cv2.putText(canvas, xlabel, (px0 + pw // 2 - 40, y0 + h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (40, 40, 40), 1, cv2.LINE_AA)
    cv2.putText(canvas, "log10(count)", (x0 + 6, py0 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (60, 60, 60), 1, cv2.LINE_AA)

    for tick in range(0, 6):
        tx = int(px0 + (tick / 5.0) * pw)
        val = int(round(rng[0] + (tick / 5.0) * (rng[1] - rng[0])))
        cv2.line(canvas, (tx, py0 + ph), (tx, py0 + ph + 4), (90, 90, 90), 1)
        cv2.putText(canvas, str(val), (tx - 12, py0 + ph + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (60, 60, 60), 1, cv2.LINE_AA)

    # 图例
    cv2.rectangle(canvas, (px0 + pw - 190, py0 + 10), (px0 + pw - 174, py0 + 24), (185, 190, 198), -1)
    cv2.putText(canvas, f"Background (n={len(bg_vals)})", (px0 + pw - 168, py0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (40, 40, 40), 1, cv2.LINE_AA)
    cv2.rectangle(canvas, (px0 + pw - 190, py0 + 30), (px0 + pw - 174, py0 + 44), (40, 110, 235), -1)
    cv2.putText(canvas, f"Lightbar (n={len(fg_vals)})", (px0 + pw - 168, py0 + 42), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (40, 40, 40), 1, cv2.LINE_AA)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    img = cv2.imread(args.image)
    assert img is not None, f"Cannot read {args.image}"
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    b = img[:, :, 0].astype(np.int16)
    r = img[:, :, 2].astype(np.int16)
    rb = r - b

    # 仅基于讲义离线图上红4（约 x:286..296, 349..358; y:126..153）与蓝2（x:592..600, 618..626; y:95..108）灯条区域统计
    fg_mask = np.zeros(gray.shape, dtype=bool)
    for x1, y1, x2, y2 in [
        (287, 126, 296, 153),
        (349, 126, 358, 153),
        (593, 95, 600, 108),
        (619, 95, 626, 108),
    ]:
        fg_mask[y1:y2, x1:x2] = True

    bg_mask = ~fg_mask
    # 外扩避开装甲板自身微弱晕光，以纯背景统计对比
    bg_mask[115:165, 275:370] = False
    bg_mask[88:116, 585:634] = False

    fg_gray = gray[fg_mask]
    bg_gray = gray[bg_mask]
    fg_abs_rb = np.abs(rb[fg_mask])
    bg_abs_rb = np.abs(rb[bg_mask])

    print(f"Lightbar pixels: {fg_gray.size}, Background pixels: {bg_gray.size}")
    for thr in [40, 60, 100, 150, 200]:
        fg_keep = int(np.sum(fg_gray > thr))
        bg_keep = int(np.sum(bg_gray > thr))
        print(f"  Gray > {thr:3d}: fg={fg_keep:4d} ({100.0*fg_keep/fg_gray.size:5.1f}%), bg={bg_keep:6d} ({100.0*bg_keep/bg_gray.size:5.3f}%)")
    for thr in [20, 40, 60, 100]:
        fg_keep = int(np.sum(fg_abs_rb > thr))
        bg_keep = int(np.sum(bg_abs_rb > thr))
        print(f"  |R-B|> {thr:3d}: fg={fg_keep:4d} ({100.0*fg_keep/fg_gray.size:5.1f}%), bg={bg_keep:6d} ({100.0*bg_keep/bg_gray.size:5.3f}%)")

    canvas = np.full((460, 1240, 3), 255, dtype=np.uint8)
    draw_histogram_panel(canvas, (15, 15, 595, 430), bg_gray, fg_gray, "Gray Value Distribution (Log Scale)", "Gray (0..255)", (0, 255), 51)
    draw_histogram_panel(canvas, (630, 15, 595, 430), bg_abs_rb, fg_abs_rb, "|R - B| Color Diff Distribution (Log Scale)", "|R - B| (0..255)", (0, 255), 51)

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    cv2.imwrite(args.out, canvas)
    print(f"Saved histogram figure to {args.out}")


if __name__ == "__main__":
    main()
