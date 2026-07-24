#!/usr/bin/env python3
"""Render a VIO result video from a run's rosbag.

Produces an MP4 with, side by side:
  LEFT  — the drone's DownCamera stream (what VIO sees / "main camera")
  RIGHT — a live top-down + altitude plot of ground-truth vs VIO-estimated
          trajectory ("VIO" + "full simulation" as the drone flies).

Usage:  make_video.py <run_dir>   (expects <run_dir>/bag)
Run with the airsim-venv python (has rosbags, opencv, numpy, matplotlib).
"""
import sys
import os
import numpy as np
import cv2
from rosbags.highlevel import AnyReader
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

CAM = "/ProjectAirsim/Drone1/DownCamera/scene_camera"
GT = "/ProjectAirsim/Drone1/actual_pose"
EST = "/odomimu"


def read_bag(bagdir):
    cams, gt, est = [], [], []
    with AnyReader([Path(bagdir)]) as reader:
        conns = {c.topic: c for c in reader.connections}
        for con, ts, raw in reader.messages():
            m = reader.deserialize(raw, con.msgtype)
            if con.topic == CAM:
                img = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(m.height, m.width, 3)
                cams.append((ts, img.copy()))
            elif con.topic == GT:
                p = m.pose.position; gt.append((ts, p.x, p.y, p.z))
            elif con.topic == EST:
                p = m.pose.pose.position; est.append((ts, p.x, p.y, p.z))
    return cams, np.array(gt), np.array(est)


def plot_traj(gt, est, t_now, size):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(size[0] / 100, size[1] / 100), dpi=100,
                                   gridspec_kw={"height_ratios": [3, 1]})
    # top-down XY
    if len(gt):
        g = gt[gt[:, 0] <= t_now]
        ax1.plot(gt[:, 2], gt[:, 1], color="#3a3a3a", lw=0.8, alpha=0.3)   # full GT faint
        if len(g): ax1.plot(g[:, 2], g[:, 1], color="#2e7d32", lw=2.2, label="ground truth")
        if len(g): ax1.plot(g[-1, 2], g[-1, 1], "o", color="#2e7d32", ms=7)
    if len(est):
        e = est[est[:, 0] <= t_now]
        if len(e): ax1.plot(e[:, 2], e[:, 1], color="#e64a19", lw=2.0, label="VIO estimate")
        if len(e): ax1.plot(e[-1, 2], e[-1, 1], "s", color="#e64a19", ms=7)
    ax1.set_title("VIO trajectory (top-down)", fontsize=11)
    ax1.set_xlabel("East (m)"); ax1.set_ylabel("North (m)"); ax1.legend(loc="upper right", fontsize=9)
    ax1.set_aspect("equal", "datalim"); ax1.grid(alpha=0.3)
    # altitude vs time
    if len(gt):
        ax2.plot(gt[:, 0] - gt[0, 0], -gt[:, 3], color="#2e7d32", lw=0.8, alpha=0.3)
        g = gt[gt[:, 0] <= t_now]
        if len(g): ax2.plot(g[:, 0] - gt[0, 0], -g[:, 3], color="#2e7d32", lw=2)
    if len(est) and len(gt):
        e = est[est[:, 0] <= t_now]
        if len(e): ax2.plot(e[:, 0] - gt[0, 0], -e[:, 3], color="#e64a19", lw=2)
    ax2.set_title("altitude", fontsize=10); ax2.set_xlabel("t (s)"); ax2.set_ylabel("alt (m)"); ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.canvas.draw()
    buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
    plt.close(fig)
    return cv2.cvtColor(buf, cv2.COLOR_RGB2BGR)


def main(run_dir):
    bag = os.path.join(run_dir, "bag")
    cams, gt, est = read_bag(bag)
    print(f"frames={len(cams)} gt={len(gt)} est={len(est)}")
    if not cams:
        print("no camera frames"); return 1
    out_h = 600
    cam0 = cams[0][1]
    cam_w = int(cam0.shape[1] * out_h / cam0.shape[0])
    plot_w = 700
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    vid = os.path.join(run_dir, "vio_result.mp4")
    vw = cv2.VideoWriter(vid, fourcc, 20.0, (cam_w + plot_w, out_h))
    # subsample camera frames to keep it ~20fps and reasonable length
    step = max(1, len(cams) // 400)
    for i in range(0, len(cams), step):
        ts, img = cams[i]
        cam = cv2.resize(img, (cam_w, out_h))
        cv2.putText(cam, "DownCamera (VIO input)", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        pl = plot_traj(gt, est, ts, (plot_w, out_h))
        pl = cv2.resize(pl, (plot_w, out_h))
        vw.write(np.hstack([cam, pl]))
    vw.release()
    print(f"VIDEO: {vid}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
