#!/usr/bin/env python3

import argparse
import re
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot


def load_tum(path):
    poses = []
    path = Path(path)
    with open(path, "r", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            p = s.split()
            if len(p) < 8:
                continue

            t = float(p[0])
            xyz = np.array([float(p[1]), float(p[2]), float(p[3])], dtype=float)

            # TUM order: qx qy qz qw
            q = np.array([float(p[4]), float(p[5]), float(p[6]), float(p[7])], dtype=float)
            poses.append((t, xyz, q))

    return poses


def match_by_time(ref, est, max_dt=0.05):
    est_times = np.array([x[0] for x in est], dtype=float)
    pairs = []

    for r in ref:
        idx = int(np.argmin(np.abs(est_times - r[0])))
        dt = abs(est_times[idx] - r[0])
        if dt <= max_dt:
            pairs.append((r, est[idx], dt))

    return pairs


def umeyama(src, dst, with_scale=True):
    """
    Estimate Sim3 mapping src -> dst:
        dst ~= scale * R_align * src + t
    """
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)

    mu_src = src.mean(axis=0)
    mu_dst = dst.mean(axis=0)

    src_c = src - mu_src
    dst_c = dst - mu_dst

    cov = (dst_c.T @ src_c) / src.shape[0]
    U, D, Vt = np.linalg.svd(cov)

    S = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        S[2, 2] = -1

    R_align = U @ S @ Vt

    if with_scale:
        var_src = np.mean(np.sum(src_c ** 2, axis=1))
        scale = np.trace(np.diag(D) @ S) / var_src
    else:
        scale = 1.0

    t = mu_dst - scale * R_align @ mu_src

    return scale, R_align, t


def robust_rotation_mean(rotations, reject_deg=35.0):
    """
    Two-pass robust mean.
    First mean all rotations, then remove rotations far from the mean.
    """
    if len(rotations) == 0:
        raise RuntimeError("No rotations to average.")

    mean1 = Rot.concatenate(rotations).mean()

    kept = []
    errors = []

    for r in rotations:
        err = (mean1.inv() * r).magnitude()
        err_deg = np.degrees(err)
        errors.append(err_deg)
        if err_deg <= reject_deg:
            kept.append(r)

    if len(kept) < 5:
        return mean1, rotations, errors

    mean2 = Rot.concatenate(kept).mean()
    return mean2, kept, errors


def parse_tbc_translation_from_yaml(yaml_path):
    """
    Reads translation column from IMU.T_b_c1 if available.
    If parsing fails, returns the tiny translation we were already using.
    """
    default_t = np.array([
        0.000707120100235,
        0.000559482624246,
        0.000797549096561
    ], dtype=float)

    path = Path(yaml_path)
    if not path.exists():
        return default_t

    text = path.read_text(errors="ignore")

    m = re.search(
        r"IMU\.T_b_c1:\s*!!opencv-matrix.*?data:\s*\[(.*?)\]",
        text,
        flags=re.S
    )

    if not m:
        return default_t

    nums = re.findall(r"[-+]?\d*\.\d+(?:[eE][-+]?\d+)?|[-+]?\d+(?:[eE][-+]?\d+)?", m.group(1))
    vals = [float(x) for x in nums]

    if len(vals) != 16:
        return default_t

    # Row-major 4x4, translation is entries 3, 7, 11.
    return np.array([vals[3], vals[7], vals[11]], dtype=float)


def yaml_block(R_b_c, t_b_c, name="IMU.T_b_c1"):
    return f"""{name}: !!opencv-matrix
   rows: 4
   cols: 4
   dt: f
   data: [{R_b_c[0,0]:.15f}, {R_b_c[0,1]:.15f}, {R_b_c[0,2]:.15f}, {t_b_c[0]:.15f},
          {R_b_c[1,0]:.15f}, {R_b_c[1,1]:.15f}, {R_b_c[1,2]:.15f}, {t_b_c[1]:.15f},
          {R_b_c[2,0]:.15f}, {R_b_c[2,1]:.15f}, {R_b_c[2,2]:.15f}, {t_b_c[2]:.15f},
          0.0, 0.0, 0.0, 1.0]"""


def replace_tbc_in_yaml(base_yaml, out_yaml, R_b_c, t_b_c):
    base_yaml = Path(base_yaml)
    out_yaml = Path(out_yaml)

    text = base_yaml.read_text(errors="ignore")
    block = yaml_block(R_b_c, t_b_c)

    pattern = r"IMU\.T_b_c1:\s*!!opencv-matrix\s*\n\s*rows:\s*4\s*\n\s*cols:\s*4\s*\n\s*dt:\s*f\s*\n\s*data:\s*\[.*?\]"

    new_text, count = re.subn(pattern, block, text, flags=re.S)

    if count == 0:
        raise RuntimeError("Could not find IMU.T_b_c1 block in base YAML.")

    out_yaml.write_text(new_text)
    print(f"Saved YAML: {out_yaml}")


def estimate_from_one_run(ref, slam_path, max_dt):
    slam = load_tum(slam_path)
    pairs = match_by_time(ref, slam, max_dt=max_dt)

    if len(pairs) < 20:
        print(f"WARNING: too few matches for {slam_path}: {len(pairs)}")
        return None

    ref_xyz = np.array([p[0][1] for p in pairs])
    slam_xyz = np.array([p[1][1] for p in pairs])

    scale, R_align, trans = umeyama(slam_xyz, ref_xyz, with_scale=True)

    rotations = []

    for ref_pose, slam_pose, _ in pairs:
        q_ref = ref_pose[2]
        q_slam = slam_pose[2]

        # Assumption:
        # reference quaternion is world-to-body pose orientation, represented as R_w_b.
        # ORB-SLAM3 TUM quaternion is world-to-camera pose orientation, represented as R_w_c.
        R_w_b = Rot.from_quat(q_ref).as_matrix()
        R_w_c_raw = Rot.from_quat(q_slam).as_matrix()

        # Bring SLAM world orientation into reference-aligned world using Sim3 rotation.
        R_w_c = R_align @ R_w_c_raw

        # If R_w_c = R_w_b * R_b_c, then:
        R_b_c = R_w_b.T @ R_w_c

        rotations.append(Rot.from_matrix(R_b_c))

    mean_rot, kept, errors = robust_rotation_mean(rotations)

    result = {
        "slam_path": str(slam_path),
        "pairs": len(pairs),
        "scale": scale,
        "R_align": R_align,
        "t_align": trans,
        "mean_rot": mean_rot,
        "kept": len(kept),
        "rot_errors_deg": errors,
    }

    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ref", required=True)
    parser.add_argument("--base-yaml", required=True)
    parser.add_argument("--out-yaml", required=True)
    parser.add_argument("--max-dt", type=float, default=0.05)
    parser.add_argument("--reject-deg", type=float, default=35.0)
    parser.add_argument("slam_tum", nargs="+")

    args = parser.parse_args()

    ref = load_tum(args.ref)
    t_b_c = parse_tbc_translation_from_yaml(args.base_yaml)

    all_rots = []

    print("\n============================================================")
    print("Estimating camera-to-body rotation from actual mono runs")
    print("============================================================")
    print("Reference:", args.ref)
    print("Base YAML:", args.base_yaml)
    print("Output YAML:", args.out_yaml)
    print("Using translation from base YAML:", t_b_c)
    print("Number of SLAM runs:", len(args.slam_tum))

    for slam_path in args.slam_tum:
        print("\n------------------------------------------------------------")
        print("Run:", slam_path)

        result = estimate_from_one_run(ref, slam_path, args.max_dt)
        if result is None:
            continue

        mean_rot = result["mean_rot"]
        R_b_c = mean_rot.as_matrix()
        euler = mean_rot.as_euler("xyz", degrees=True)

        print("matched poses:", result["pairs"])
        print("Sim3 scale:", result["scale"])
        print("kept rotations after robust filtering:", result["kept"])
        print("R_b_c estimate:")
        print(R_b_c)
        print("Euler xyz deg:", euler)

        all_rots.append(mean_rot)

    if len(all_rots) == 0:
        raise RuntimeError("No valid run produced a transform estimate.")

    mean_all, kept_all, errors_all = robust_rotation_mean(all_rots, reject_deg=args.reject_deg)
    R_b_c_mean = mean_all.as_matrix()

    print("\n================================================------------")
    print("Final combined R_b_c estimate")
    print("================================================------------")
    print("Number of run estimates:", len(all_rots))
    print("Kept after filtering:", len(kept_all))
    print("det(R):", np.linalg.det(R_b_c_mean))
    print("R_b_c:")
    print(R_b_c_mean)
    print("Euler xyz deg:", mean_all.as_euler("xyz", degrees=True))

    print("\nYAML block:")
    print(yaml_block(R_b_c_mean, t_b_c))

    replace_tbc_in_yaml(args.base_yaml, args.out_yaml, R_b_c_mean, t_b_c)

    # Also save inverse as a diagnostic candidate only.
    R_c_b = R_b_c_mean.T
    t_c_b = -R_c_b @ t_b_c

    inverse_out = Path(str(args.out_yaml).replace(".yaml", "_inverse_TEST_ONLY.yaml"))
    replace_tbc_in_yaml(args.base_yaml, inverse_out, R_c_b, t_c_b)

    print("\nAlso saved inverse TEST ONLY YAML:")
    print(inverse_out)
    print("Use direct T_b_c first. Only test inverse if direct candidate still fails immediately.")


if __name__ == "__main__":
    main()
