#!/usr/bin/env python3

import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path


def load_tum(path):
    data = []
    with open(path, "r", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            p = s.split()
            if len(p) >= 8:
                data.append([float(x) for x in p[:8]])
    return np.array(data)


def match(ref, est, max_dt=0.25):
    pairs = []
    for i, tr in enumerate(ref[:, 0]):
        j = np.argmin(np.abs(est[:, 0] - tr))
        if abs(est[j, 0] - tr) <= max_dt:
            pairs.append((i, j))
    return pairs


def umeyama(src, dst, with_scale=True):
    src = np.asarray(src)
    dst = np.asarray(dst)

    mu_src = src.mean(axis=0)
    mu_dst = dst.mean(axis=0)

    src_c = src - mu_src
    dst_c = dst - mu_dst

    cov = dst_c.T @ src_c / src.shape[0]
    U, D, Vt = np.linalg.svd(cov)

    S = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        S[2, 2] = -1

    R = U @ S @ Vt

    if with_scale:
        var_src = np.mean(np.sum(src_c ** 2, axis=1))
        scale = np.trace(np.diag(D) @ S) / var_src
    else:
        scale = 1.0

    t = mu_dst - scale * R @ mu_src
    return scale, R, t


def align_est_to_ref(ref, est, max_dt=0.25):
    pairs = match(ref, est, max_dt=max_dt)

    if len(pairs) < 3:
        print(f"WARNING: only {len(pairs)} matches. Skipping.")
        return None, len(pairs)

    ref_xyz = np.array([ref[i, 1:4] for i, _ in pairs])
    est_xyz = np.array([est[j, 1:4] for _, j in pairs])

    try:
        s, R, t = umeyama(est_xyz, ref_xyz, with_scale=True)
    except Exception as e:
        print("Alignment failed:", e)
        return None, len(pairs)

    aligned = est.copy()
    aligned[:, 1:4] = (s * (R @ est[:, 1:4].T)).T + t

    return aligned, len(pairs)


def main():
    ref_path = "results_ir/tst_crop/references/ref_pose.tum"

    runs = [
        ("modified_2", "results_ir/tst_crop/ir_mi_m035_modified_2/eval/f_ir_mi_m035_modified_2_sec.tum"),
        ("original_3", "results_ir/tst_crop/ir_mi_m035_original_3/eval/f_ir_mi_m035_original_3_sec.tum"),
        ("original_4", "results_ir/tst_crop/ir_mi_m035_original_4/eval/f_ir_mi_m035_original_4_sec.tum"),
    ]

    ref = load_tum(ref_path)

    plt.figure(figsize=(8, 7))

    # Plot only final reference segment, where MI estimates exist.
    t_min = 1704442817.5
    t_max = 1704442822.0
    ref_mask = (ref[:, 0] >= t_min) & (ref[:, 0] <= t_max)

    plt.plot(
        ref[ref_mask, 1],
        ref[ref_mask, 2],
        "--",
        linewidth=2,
        label="ref_pose final segment",
    )

    for label, path in runs:
        if not Path(path).exists():
            print("Missing:", path)
            continue

        est = load_tum(path)
        aligned, n_matches = align_est_to_ref(ref, est, max_dt=0.25)

        if aligned is None:
            continue

        est_mask = (aligned[:, 0] >= t_min) & (aligned[:, 0] <= t_max)

        plt.plot(
            aligned[est_mask, 1],
            aligned[est_mask, 2],
            linewidth=2,
            marker="o",
            markersize=3,
            label=f"{label}, matches={n_matches}",
        )

    plt.xlabel("x (m)")
    plt.ylabel("y (m)")
    plt.title("Zoomed final-segment mono-inertial trajectories, -35 ms offset")
    plt.grid(True)
    plt.axis("equal")
    plt.legend()
    plt.tight_layout()

    out = "results_ir/tst_crop/mi_m035_final_segment_zoom_custom.pdf"
    plt.savefig(out)
    print("Saved:", out)


if __name__ == "__main__":
    main()
