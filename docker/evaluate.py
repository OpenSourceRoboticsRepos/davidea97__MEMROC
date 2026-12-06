#!/usr/bin/env python3
"""Compare MEMROC output with the synthetic ground truth (+ OpenCV hand-eye baselines).

usage: evaluate.py <data_dir> <memroc_stdout_log> [--baseline] [--json out.json]

Errors follow the paper (Tables I/II): absolute per-axis translation error [cm] and
per-axis rotation error [deg] (roll/pitch/yaw of R_gt^T R_est), averaged over cameras
(camera-to-robot) or over camera pairs (camera-to-camera).
"""
import argparse
import glob
import json
import os
import re

import cv2
import numpy as np


def parse_memroc(log):
    txt = open(log, errors="replace").read()
    out = {}
    for name, label in (("MEMROC", r"Best H2e MEMROC: "), ("Joint-MEMROC", r"Best H2e MEMROC joint: ")):
        mats = {}
        for m in re.finditer(label + r"(\d+)\[([^\]]*)\]", txt):
            vals = [float(v) for v in re.split(r"[,;\s]+", m.group(2).strip()) if v]
            mats[int(m.group(1))] = np.array(vals).reshape(4, 4)
        if mats:
            out[name] = [mats[k] for k in sorted(mats)]
    return out


def euler_xyz(R):
    # R = Rx(a) Ry(b) Rz(c) decomposition is ill-suited for small errors; use ZYX roll/pitch/yaw
    sy = np.hypot(R[0, 0], R[1, 0])
    roll = np.arctan2(R[2, 1], R[2, 2])
    pitch = np.arctan2(-R[2, 0], sy)
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return np.degrees([roll, pitch, yaw])


def err(gt, est):
    t = np.abs(est[:3, 3] - gt[:3, 3]) * 100.0
    r = np.abs(euler_xyz(gt[:3, :3].T @ est[:3, :3]))
    return np.concatenate([t, r])


def evaluate(gt, est):
    c2r = np.mean([err(g, e) for g, e in zip(gt, est)], axis=0)
    pairs = [(i, j) for i in range(len(gt)) for j in range(i + 1, len(gt))]
    c2c = np.mean([err(np.linalg.inv(gt[i]) @ gt[j], np.linalg.inv(est[i]) @ est[j]) for i, j in pairs], axis=0)
    return c2r, c2c


def opencv_baselines(data):
    info = {}
    for line in open(os.path.join(data, "CalibrationInfo.yaml")):
        if ":" in line:
            k, v = line.split(":", 1)
            info[k.strip()] = v.strip()
    rows, cols, sq = int(info["number_of_rows"]), int(info["number_of_columns"]), float(info["size"])
    obj = np.array([[j * sq, i * sq, 0] for i in range(cols) for j in range(rows)], np.float32)
    ncam = int(info["number_of_cameras"])
    res = {}
    methods = {"Tsai": cv2.CALIB_HAND_EYE_TSAI, "Park": cv2.CALIB_HAND_EYE_PARK,
               "Daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS}
    per_cam = []
    for c in range(1, ncam + 1):
        d = os.path.join(data, f"camera{c}")
        intr = {}
        for line in open(os.path.join(d, "intrinsic_pars_file.yaml")):
            k, v = line.split(":", 1)
            intr[k.strip()] = float(v)
        K = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]])
        Rg, tg, Rt, tt = [], [], [], []
        for img in sorted(glob.glob(os.path.join(d, "image", "*.png"))):
            k = os.path.splitext(os.path.basename(img))[0]
            g = cv2.imread(img, cv2.IMREAD_GRAYSCALE)
            ok, corners = cv2.findChessboardCorners(g, (rows, cols), flags=cv2.CALIB_CB_ADAPTIVE_THRESH
                                                    + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK)
            if not ok:
                continue
            corners = cv2.cornerSubPix(g, corners, (11, 11), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.1))
            ok, rvec, tvec = cv2.solvePnP(obj, corners, K, None)
            P = np.loadtxt(os.path.join(d, "pose", k + ".csv"), delimiter=",")
            Rg.append(P[:3, :3]); tg.append(P[:3, 3])
            Rt.append(cv2.Rodrigues(rvec)[0]); tt.append(tvec.ravel())
        per_cam.append((Rg, tg, Rt, tt))
    for name, flag in methods.items():
        est = []
        for Rg, tg, Rt, tt in per_cam:
            R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=flag)
            X = np.eye(4); X[:3, :3] = R; X[:3, 3] = t.ravel()
            est.append(X)
        res[f"OpenCV-{name}"] = est
    return res


def fmt(v):
    return " ".join(f"{x:8.2f}" for x in v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data")
    ap.add_argument("log")
    ap.add_argument("--baseline", action="store_true")
    ap.add_argument("--json")
    a = ap.parse_args()
    gt = [np.loadtxt(f) for f in sorted(glob.glob(os.path.join(a.data, "GT", "gt_cam*.csv")))]
    ests = parse_memroc(a.log)
    if a.baseline:
        ests.update(opencv_baselines(a.data))
    hdr = "  tx[cm]   ty[cm]   tz[cm]  rx[deg]  ry[deg]  rz[deg]"
    results = {}
    for kind_i, kind in enumerate(("camera-to-robot", "camera-to-camera")):
        print(f"[eval] {kind} mean abs error over {'cameras' if kind_i == 0 else 'camera pairs'}")
        print(f"[eval] {'method':<18}{hdr}")
        for name, est in ests.items():
            if len(est) != len(gt):
                print(f"[eval] {name:<18} missing estimates ({len(est)}/{len(gt)})")
                continue
            e = evaluate(gt, est)[kind_i]
            results.setdefault(name, {})[kind] = e.tolist()
            print(f"[eval] {name:<18}{fmt(e)}")
    if a.json:
        json.dump(results, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
