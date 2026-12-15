#!/usr/bin/env python3
"""
无实机条件下对 calibrate_camera_cli 的合成闭环验证脚本：
使用已知真值内参 K_gt 与畸变系数 D_gt 反向渲染 16 张不同距离/倾角/覆盖四角的 9x6 棋盘格标定图
和 4 张留出验证图，调用 calibrate_camera_cli 并核验内参恢复误差与重投影 RMS。
"""
import os
import shutil
import subprocess
import tempfile

import cv2
import numpy as np
from ament_index_python.packages import get_package_prefix


def make_chessboard_texture(cols: int = 9, rows: int = 6, sq_px: int = 80):
    # cols x rows 内角点对应 (cols+1) x (rows+1) 个方格，四周各留 1 格白边
    bw = (cols + 3) * sq_px
    bh = (rows + 3) * sq_px
    tex = np.full((bh, bw), 240, dtype=np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                x0 = (c + 1) * sq_px
                y0 = (r + 1) * sq_px
                tex[y0 : y0 + sq_px, x0 : x0 + sq_px] = 20
    # 返回纹理中 4 个外角在物体系 3D 中的对应坐标（以第 (0,0) 内角点为原点，单位 m）
    sq_m = 0.025
    # 纹理 (0, 0) 对应 X = -2*sq_m, Y = -2*sq_m; (bw, bh) 对应 X = (cols+1)*sq_m, Y = (rows+1)*sq_m
    return tex, sq_m


def render_board_view(tex: np.ndarray, sq_m: float, K: np.ndarray, D: np.ndarray, rvec: np.ndarray, tvec: np.ndarray, w: int = 1440, h: int = 1080):
    R, _ = cv2.Rodrigues(rvec)
    # 像面像素 (u, v) -> 去畸变归一化射线 (x, y, 1) -> 与板面 Z_O = 0 求交 -> 纹理像素坐标
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    pts = np.stack([uu.ravel(), vv.ravel()], axis=-1).reshape(-1, 1, 2)
    undist = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    rays = np.concatenate([undist, np.ones((undist.shape[0], 1), dtype=np.float32)], axis=1)  # Nx3 in C

    # p_C = R * p_O + t => R^T * p_C = p_O + R^T * t => lambda * (R^T * ray)_z = (R^T * t)_z
    Rt = R.T
    rays_O = rays @ Rt.T
    t_O = Rt @ tvec.reshape(3)
    denom = rays_O[:, 2]
    lam = np.where(np.abs(denom) > 1e-6, t_O[2] / denom, -1.0)
    p_O_x = lam * rays_O[:, 0] - t_O[0]
    p_O_y = lam * rays_O[:, 1] - t_O[1]

    sq_px = 80.0
    map_x = ((p_O_x / sq_m + 2.0) * sq_px).reshape(h, w).astype(np.float32)
    map_y = ((p_O_y / sq_m + 2.0) * sq_px).reshape(h, w).astype(np.float32)

    valid = (lam.reshape(h, w) > 0)
    rendered = cv2.remap(tex, map_x, map_y, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=120)
    rendered[~valid] = 120
    return cv2.cvtColor(rendered, cv2.COLOR_GRAY2BGR)


def main():
    K_gt = np.array([[1680.0, 0.0, 732.0], [0.0, 1682.0, 528.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D_gt = np.array([-0.085, 0.16, -0.0012, 0.0008, 0.0], dtype=np.float64)
    tex, sq_m = make_chessboard_texture(9, 6, 80)

    tmp = tempfile.mkdtemp(prefix="calib_syn_")
    calib_dir = os.path.join(tmp, "calib")
    holdout_dir = os.path.join(tmp, "holdout")
    debug_dir = os.path.join(tmp, "debug")
    os.makedirs(calib_dir)
    os.makedirs(holdout_dir)

    try:
        # 16 组标定姿态：覆盖远近(0.55~0.95m)、四角偏置与 ±30° 俯仰/偏航倾斜
        calib_poses = [
            ((0.0, 0.0, 0.0), (-0.10, -0.06, 0.65)),
            ((0.35, 0.15, 0.1), (-0.10, -0.06, 0.65)),
            ((-0.35, -0.18, -0.1), (-0.10, -0.06, 0.65)),
            ((0.15, 0.42, 0.08), (-0.10, -0.06, 0.70)),
            ((-0.18, -0.40, -0.08), (-0.10, -0.06, 0.70)),
            ((0.25, -0.25, 0.35), (-0.24, -0.16, 0.75)),  # 左上角
            ((-0.25, 0.25, -0.35), (0.04, -0.16, 0.75)),  # 右上角
            ((0.25, 0.25, 0.25), (-0.24, 0.06, 0.75)),    # 左下角
            ((-0.25, -0.25, -0.25), (0.04, 0.06, 0.75)),  # 右下角
            ((0.40, -0.20, 0.15), (-0.18, -0.10, 0.85)),
            ((-0.40, 0.20, -0.15), (-0.02, -0.02, 0.85)),
            ((0.10, 0.35, 0.50), (-0.12, -0.08, 0.60)),
            ((-0.10, -0.35, -0.50), (-0.08, -0.04, 0.60)),
            ((0.30, 0.30, 0.10), (-0.22, -0.12, 0.90)),
            ((-0.30, -0.30, -0.10), (0.02, 0.04, 0.90)),
            ((0.05, -0.15, 0.75), (-0.05, -0.12, 0.70)),
        ]
        for idx, (rv, tv) in enumerate(calib_poses):
            im = render_board_view(tex, sq_m, K_gt, D_gt, np.array(rv), np.array(tv))
            cv2.imwrite(os.path.join(calib_dir, f"c_{idx:02d}.png"), im)

        holdout_poses = [
            ((0.28, -0.22, 0.18), (-0.20, -0.12, 0.78)),
            ((-0.32, 0.18, -0.20), (0.02, 0.03, 0.72)),
            ((0.12, 0.38, 0.05), (-0.10, -0.06, 0.82)),
            ((-0.15, -0.32, 0.30), (-0.14, -0.05, 0.68)),
        ]
        for idx, (rv, tv) in enumerate(holdout_poses):
            im = render_board_view(tex, sq_m, K_gt, D_gt, np.array(rv), np.array(tv))
            cv2.imwrite(os.path.join(holdout_dir, f"h_{idx:02d}.png"), im)

        out_yml = os.path.join(tmp, "camera.yml")
        cli = os.path.join(get_package_prefix("armor_pose_solver"), "lib", "armor_pose_solver", "calibrate_camera_cli")
        res = subprocess.run(
            [cli, "--calib-dir", calib_dir, "--holdout-dir", holdout_dir, "--cols", "9", "--rows", "6",
             "--square-mm", "25.0", "--out-yaml", out_yml, "--out-debug-dir", debug_dir],
            check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
        )
        print(res.stdout)

        fs = cv2.FileStorage(out_yml, cv2.FILE_STORAGE_READ)
        K_est = fs.getNode("camera_matrix").mat()
        D_est = fs.getNode("distortion_coefficients").mat().ravel()
        calib_rms = fs.getNode("calib_rms").real()
        holdout_rms = fs.getNode("holdout_rms").real()
        fs.release()

        fx_err = abs(K_est[0, 0] - K_gt[0, 0]) / K_gt[0, 0] * 100.0
        fy_err = abs(K_est[1, 1] - K_gt[1, 1]) / K_gt[1, 1] * 100.0
        cx_err = abs(K_est[0, 2] - K_gt[0, 2])
        cy_err = abs(K_est[1, 2] - K_gt[1, 2])
        print(f"[CALIB ASSERT] fx_err={fx_err:.3f}% fy_err={fy_err:.3f}% cx_err={cx_err:.2f}px cy_err={cy_err:.2f}px calib_rms={calib_rms:.4f}px holdout_rms={holdout_rms:.4f}px")
        assert fx_err < 0.5 and fy_err < 0.5 and cx_err < 3.0 and cy_err < 3.0
        assert calib_rms < 0.25 and holdout_rms < 0.25
        print("[PASS] Synthetic calibration pipeline verified!")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
