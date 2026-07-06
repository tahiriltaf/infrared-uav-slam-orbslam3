#!/usr/bin/env python3

import argparse
import csv
import shutil
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt


def read_imu_csv(path):
    comments = []
    rows = []
    delimiter = ","

    with open(path, "r", errors="ignore") as f:
        for line in f:
            raw = line.rstrip("\n")

            if not raw.strip() or raw.lstrip().startswith("#"):
                comments.append(raw)
                continue

            if "," in raw:
                delimiter = ","
                parts = raw.split(",")
            else:
                delimiter = " "
                parts = raw.split()

            if len(parts) < 7:
                comments.append(raw)
                continue

            try:
                t_str = parts[0].strip()
                vals = [float(x) for x in parts[1:7]]
            except Exception:
                comments.append(raw)
                continue

            rows.append((t_str, vals))

    if not rows:
        raise RuntimeError(f"No IMU rows found in {path}")

    return comments, rows, delimiter


def timestamps_to_seconds(t_strings):
    out = []
    is_ns = True

    for s in t_strings:
        if "." in s:
            is_ns = False
            break

    for s in t_strings:
        if is_ns:
            out.append(float(s) * 1e-9)
        else:
            out.append(float(s))

    return np.array(out), is_ns


def write_imu_csv(path, comments, t_strings_original, t_sec_new, is_ns, data, delimiter):
    path.parent.mkdir(parents=True, exist_ok=True)

    with open(path, "w") as f:
        for c in comments:
            f.write(c + "\n")

        for i in range(len(t_strings_original)):
            if is_ns:
                t_out = str(int(round(t_sec_new[i] * 1e9)))
            else:
                t_out = f"{t_sec_new[i]:.9f}"

            vals = [f"{x:.9f}" for x in data[i]]
            f.write(delimiter.join([t_out] + vals) + "\n")


def make_dataset(base_dataset, out_dataset, cutoff_hz, offset_sec, order):
    base = Path(base_dataset).expanduser()
    out = Path(out_dataset).expanduser()

    if out.exists():
        shutil.rmtree(out)

    # Create EuRoC-like structure.
    (out / "mav0" / "cam0").mkdir(parents=True)
    (out / "mav0" / "imu0").mkdir(parents=True)

    # Camera side unchanged.
    shutil.copy(base / "timestamps.txt", out / "timestamps.txt")
    shutil.copy(base / "mav0" / "cam0" / "data.csv", out / "mav0" / "cam0" / "data.csv")

    # Symlink images to avoid copying.
    image_src = base / "mav0" / "cam0" / "data"
    image_dst = out / "mav0" / "cam0" / "data"
    image_dst.symlink_to(image_src)

    # IMU filtering.
    in_imu = base / "mav0" / "imu0" / "data.csv"
    out_imu = out / "mav0" / "imu0" / "data.csv"

    comments, rows, delimiter = read_imu_csv(in_imu)

    t_strings = [r[0] for r in rows]
    imu_data = np.array([r[1] for r in rows], dtype=float)

    t_sec, is_ns = timestamps_to_seconds(t_strings)

    dt = np.diff(t_sec)
    dt = dt[dt > 0]

    fs = 1.0 / np.median(dt)
    nyq = fs / 2.0

    if cutoff_hz >= nyq:
        raise RuntimeError(f"cutoff_hz={cutoff_hz} must be below Nyquist={nyq:.3f} Hz")

    sos = butter(order, cutoff_hz / nyq, btype="lowpass", output="sos")

    # Zero-phase filtering, no added time delay.
    filtered = sosfiltfilt(sos, imu_data, axis=0)

    # Apply known/tested time offset after filtering.
    t_sec_shifted = t_sec + offset_sec

    write_imu_csv(
        out_imu,
        comments,
        t_strings,
        t_sec_shifted,
        is_ns,
        filtered,
        delimiter,
    )

    print("Created filtered dataset")
    print("base_dataset:", base)
    print("out_dataset :", out)
    print("fs estimated:", fs)
    print("cutoff_hz   :", cutoff_hz)
    print("offset_sec  :", offset_sec)
    print("order       :", order)
    print("imu_out     :", out_imu)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--base", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--cutoff", type=float, required=True)
    parser.add_argument("--offset", type=float, default=-0.040)
    parser.add_argument("--order", type=int, default=2)
    args = parser.parse_args()

    make_dataset(args.base, args.out, args.cutoff, args.offset, args.order)


if __name__ == "__main__":
    main()
