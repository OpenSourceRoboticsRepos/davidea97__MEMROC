#!/usr/bin/env python3
"""Generate a synthetic MEMROC dataset with known ground truth.

Mimics the paper's synthetic setup (Sec. IV): a ground robot with three front-facing
cameras, a 5x4 checkerboard with 10 cm squares, N planar robot poses at various
distances/orientations in front of the board, per-pose images, ground+board point
clouds in each camera frame, and odometry relative to the starting pose, optionally
corrupted with Gaussian noise sigma_t = lambda*0.2 cm (x, y), sigma_r = lambda*0.01 rad (yaw).

Output layout (what ./MEMROC <folder> expects):
  <out>/CalibrationInfo.yaml
  <out>/camera{1,2,3}/{image/NNNN.png, pose/NNNN.csv, clouds/NNNN.txt, intrinsic_pars_file.yaml}
  <out>/GT/gt_cam{i}.csv   (4x4 camera-to-robot transform, space separated)
"""
import argparse
import os

import cv2
import numpy as np

W, H = 1280, 720
FX = FY = 1108.509382382374
CX, CY = 640.5, 360.5
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1.0]])

ROWS, COLS, SQ = 5, 4, 0.10  # inner corners along board x / board y, square size [m]


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def T(R, t):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


# optical frame (x right, y down, z forward) expressed in a base-aligned frame (x fwd, y left, z up)
R_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


def camera_extrinsics():
    """Ground-truth camera-to-robot transforms (base frame on the floor)."""
    cams = [  # (x, y, z, yaw, pitch-down, roll) [m, deg]
        (0.35, 0.20, 0.55, 8.0, 6.0, 1.5),
        (0.40, 0.00, 0.65, 0.0, 8.0, 0.0),
        (0.35, -0.20, 0.55, -8.0, 6.0, -1.5),
    ]
    X = []
    for x, y, z, yaw, pitch, roll in cams:
        R = rot_z(np.radians(yaw)) @ rot_y(np.radians(pitch)) @ R_OPT @ rot_z(np.radians(roll))
        X.append(T(R, [x, y, z]))
    return X


def board_pose(tilt_deg):
    """World pose of the board frame (origin at first inner corner, x right / y down as seen by robot)."""
    Rb = np.column_stack([[0, -1, 0], [0, 0, -1], [1, 0, 0]]).astype(float)
    Rb = rot_z(np.radians(tilt_deg)) @ Rb
    return T(Rb, [3.0, 0.25, 0.75])


def board_texture(px=60):
    nx, ny = ROWS + 1, COLS + 1
    tex = np.full(((ny + 2) * px, (nx + 2) * px), 255, np.uint8)
    for j in range(ny):
        for i in range(nx):
            if (i + j) % 2 == 0:
                tex[(j + 1) * px:(j + 2) * px, (i + 1) * px:(i + 2) * px] = 0
    # texture pixel -> board metric (first inner corner at texture pixel (2px, 2px))
    A = np.array([[SQ / px, 0, -2 * SQ], [0, SQ / px, -2 * SQ], [0, 0, 1]])
    return tex, A


def board_corners():
    return np.array([[j * SQ, i * SQ, 0] for i in range(COLS) for j in range(ROWS)], float)


def board_outline():
    return np.array([[-SQ, -SQ, 0], [ROWS * SQ, -SQ, 0], [ROWS * SQ, COLS * SQ, 0], [-SQ, COLS * SQ, 0]], float)


def project(T_cam_world, Pw):
    Pc = (T_cam_world[:3, :3] @ Pw.T).T + T_cam_world[:3, 3]
    uv = (K @ Pc.T).T
    return uv[:, :2] / uv[:, 2:3], Pc[:, 2]


def visible(T_cam_board, margin=40):
    uv, z = project(T_cam_board, board_outline())
    return bool(np.all(z > 0.3) and np.all(uv[:, 0] > margin) and np.all(uv[:, 0] < W - margin)
                and np.all(uv[:, 1] > margin) and np.all(uv[:, 1] < H - margin))


def render(T_cam_board, tex, A, background, rng):
    Hm = K @ np.column_stack([T_cam_board[:3, 0], T_cam_board[:3, 1], T_cam_board[:3, 3]]) @ A
    warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=0)
    mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
    img = np.where(mask > 0, warped, background).astype(np.float32)
    img = cv2.GaussianBlur(img, (3, 3), 0.7) + rng.normal(0, 2.0, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def ground_cloud(T_cam_world, T_world_board, rng, n=4000):
    pts = np.column_stack([rng.uniform(-3, 7, 6 * n), rng.uniform(-5, 5, 6 * n), np.zeros(6 * n)])
    # a few points on the board plane as clutter
    bp = np.column_stack([rng.uniform(-SQ, ROWS * SQ, 300), rng.uniform(-SQ, COLS * SQ, 300), np.zeros(300)])
    bw = (T_world_board[:3, :3] @ bp.T).T + T_world_board[:3, 3]
    pts = np.vstack([pts, bw])
    uv, z = project(T_cam_world, pts)
    keep = (z > 0.2) & (z < 6) & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
    Pc = (T_cam_world[:3, :3] @ pts[keep].T).T + T_cam_world[:3, 3]
    Pc = Pc[:n] + rng.normal(0, 0.002, Pc[:n].shape)
    return Pc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--poses", type=int, default=100)
    ap.add_argument("--noise-lambda", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--board-tilt", type=float, default=10.0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)

    X = camera_extrinsics()
    Twb = board_pose(a.board_tilt)
    tex, A = board_texture()
    ncam = len(X)

    # background: smooth random texture, different per camera
    backgrounds = []
    for _ in range(ncam):
        b = rng.uniform(60, 200, (H // 16, W // 16)).astype(np.float32)
        backgrounds.append(cv2.resize(b, (W, H), interpolation=cv2.INTER_CUBIC))

    # robot poses (world = initial robot frame); every pose must show the board in all cameras
    poses = [np.eye(4)]
    while len(poses) < a.poses:
        x, y, yaw = rng.uniform(-1.2, 0.8), rng.uniform(-0.6, 0.6), np.radians(rng.uniform(-20, 20))
        P = T(rot_z(yaw), [x, y, 0])
        if all(visible(np.linalg.inv(P @ Xi) @ Twb) for Xi in X):
            poses.append(P)

    sig_t, sig_r = a.noise_lambda * 0.002, a.noise_lambda * 0.01
    odom = [poses[0]]
    for P in poses[1:]:
        N = T(rot_z(rng.normal(0, sig_r)) if sig_r > 0 else np.eye(3),
              [rng.normal(0, sig_t) if sig_t > 0 else 0, rng.normal(0, sig_t) if sig_t > 0 else 0, 0])
        odom.append(P @ N)

    os.makedirs(os.path.join(a.out, "GT"), exist_ok=True)
    with open(os.path.join(a.out, "CalibrationInfo.yaml"), "w") as f:
        f.write(f"number_of_cameras: {ncam}\ncamera_folder_prefix: camera\npattern_type: checkerboard\n\n"
                f"number_of_rows: {ROWS}\nnumber_of_columns: {COLS}\nsize: {SQ}\n\nresize_factor: 1\n")
    for c in range(ncam):
        d = os.path.join(a.out, f"camera{c + 1}")
        for sub in ("image", "pose", "clouds"):
            os.makedirs(os.path.join(d, sub), exist_ok=True)
        with open(os.path.join(d, "intrinsic_pars_file.yaml"), "w") as f:
            f.write(f"fx: {FX}\nfy: {FY}\ncx: {CX}\ncy: {CY}\nhas_dist_coeff: 1\n"
                    "dist_k0: 0.0\ndist_k1: 0.0\ndist_px: 0.0\ndist_py: 0.0\ndist_k2: 0.0\n"
                    f"dist_k3: 0\ndist_k4: 0\ndist_k5: 0\nimg_width: {W}\nimg_height: {H}\n")
        np.savetxt(os.path.join(a.out, "GT", f"gt_cam{c + 1}.csv"), X[c], fmt="%.9f", delimiter=" ")
        for k, (P, O) in enumerate(zip(poses, odom)):
            Tcw = np.linalg.inv(P @ X[c])
            cv2.imwrite(os.path.join(d, "image", f"{k:04d}.png"), render(Tcw @ Twb, tex, A, backgrounds[c], rng))
            np.savetxt(os.path.join(d, "pose", f"{k:04d}.csv"), O, fmt="%.9f", delimiter=",")
            np.savetxt(os.path.join(d, "clouds", f"{k:04d}.txt"), ground_cloud(Tcw, Twb, rng), fmt="%.5f")
    print(f"[gen] {a.out}: {ncam} cameras x {len(poses)} poses, odometry noise lambda={a.noise_lambda}")


if __name__ == "__main__":
    main()
