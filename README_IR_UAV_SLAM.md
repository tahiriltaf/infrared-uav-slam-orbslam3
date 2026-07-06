# Infrared UAV SLAM with ORB-SLAM3

This repository is based on ORB-SLAM3 and adds scripts, configuration files, and evaluation utilities for infrared UAV monocular and monocular-inertial SLAM experiments.

The original ORB-SLAM3 README is kept as `README.md`. This file documents only the infrared UAV SLAM extensions.

## Overview

This project evaluates ORB-SLAM3 on infrared UAV imagery using monocular and monocular-inertial configurations. The work focuses on:

- Infrared monocular SLAM
- Infrared monocular-inertial SLAM
- Infrared Camera  calibration
- Frontend preprocessing: CLAHE, denoising, unsharp masking
- IMU timestamp analysis and 50 Hz resampling
- Camera-IMU transform diagnostics
- IMU low-pass filtering tests
- Trajectory evaluation using `evo`

Main finding: monocular infrared ORB-SLAM3 can recover the dominant trajectory structure, while mono-inertial ORB-SLAM3 remains unstable without proper camera-IMU calibration and corrected IMU acquisition.

## Repository Structure

```text
ORB_SLAM3/
├── Examples/
│   ├── Monocular/
│   └── Monocular-Inertial/
├── Vocabulary/
│   └── ORBvoc.txt
├── results_ir/
│   └── tst_crop/
├── run_all_ir_mono_experiments.sh
├── run_n_experiment_ir_mono.sh
├── run_mi_time_offset_sweep.sh
├── run_mi_lpf_sweep_m035.sh
├── run_mi_acc_lpf_sweep_m035.sh
├── run_mi_m035_compare_yaml.sh
├── plot_mi_final_segment_zoom.py
├── make_imu_lpf_dataset.py
├── make_imu_acc_lpf_dataset.py
├── estimate_Tbc_from_actual_mono_runs.py
├── README.md
└── README_IR_UAV_SLAM.md
```

## Dataset Layout

Place the dataset inside the ORB-SLAM3 folder:

```text
ORB_SLAM3/
└── Datasets/
    └── ir_data/
        ├── euroc_tst_crop_50hz_decimated/
        │   ├── mav0/
        │   │   ├── cam0/
        │   │   │   ├── data/
        │   │   │   └── data.csv
        │   │   └── imu0/
        │   │       └── data.csv
        │   └── timestamps.txt
        └── time_offset_sweep/
```

Example:

```bash
cd ~/ORB_SLAM3
mkdir -p Datasets/ir_data
cp -r /path/to/data Datasets/ir_data/
```


## Dataset Used

Main tested sequence:

```text
euroc_tst_crop_50hz_decimated
```

It was selected because it had:

- About 25 Hz infrared camera frames
- Effective 50 Hz IMU after timestamp analysis
- Longer spatial coverage than other recordings
- More viewpoint variation than short or 5 Hz sequences
- A low-rate reference trajectory for coarse evaluation

## Dependencies

Required tools:

- Ubuntu or WSL Ubuntu
- ORB-SLAM3 dependencies
- OpenCV
- Pangolin
- Eigen
- Python 3
- NumPy
- Matplotlib
- evo

Install `evo`:

```bash
pip3 install evo
```

Check installation:

```bash
evo_ape --help
evo_traj --help
evo_res --help
```

## Build ORB-SLAM3

```bash
cd ~/ORB_SLAM3
chmod +x build.sh
./build.sh
```

## Important Files

Monocular YAML files:

```text
Examples/Monocular/IR_tst_crop_mono_improved.yaml
```

Monocular-inertial YAML file:

```text
Examples/Monocular-Inertial/IR_tst_crop.yaml
```

Vocabulary:

```text
Vocabulary/ORBvoc.txt
```

Reference trajectory:

```text
results_ir/tst_crop/references/ref_pose.tum
```

## Environment Variables

Set these before running experiments:

```bash
cd ~/ORB_SLAM3

export DATASET=$HOME/ORB_SLAM3/Datasets/ir_data/euroc_tst_crop_50hz_decimated
export TIMES=$DATASET/timestamps.txt
```

## Run Single Monocular IR SLAM

```bash
cd ~/ORB_SLAM3

mkdir -p results_ir/tst_crop/ir_mono_manual_01

FRONTEND_MODE=none ./Examples/Monocular/mono_euroc \
    ./Vocabulary/ORBvoc.txt \
    ./Examples/Monocular/IR_tst_crop_mono_improved.yaml \
    $DATASET \
    $TIMES \
    ir_mono_manual_01 \
    2>&1 | tee results_ir/tst_crop/ir_mono_manual_01/run_log.txt

mv f_ir_mono_manual_01.txt results_ir/tst_crop/ir_mono_manual_01/ 2>/dev/null
mv kf_ir_mono_manual_01.txt results_ir/tst_crop/ir_mono_manual_01/ 2>/dev/null
```

## Frontend Modes

Supported `FRONTEND_MODE` values:

```text
none
clahe
denoise
unsharp
clahe_denoise
clahe_unsharp
denoise_unsharp
clahe_denoise_unsharp
```

Example:

```bash
FRONTEND_MODE=clahe ./Examples/Monocular/mono_euroc \
    ./Vocabulary/ORBvoc.txt \
    ./Examples/Monocular/IR_tst_crop_mono_improved.yaml \
    $DATASET \
    $TIMES \
    ir_mono_improved_clahe_manual_01
```

## Run Repeated Monocular Case

Command format:

```bash
./run_n_experiment_ir_mono.sh PREFIX YAML_FILE NUMBER_OF_RUNS FRONTEND_MODE REF_FILE
```

Example:

```bash
cd ~/ORB_SLAM3

./run_n_experiment_ir_mono.sh \
    ir_mono_improved_none \
    ./Examples/Monocular/IR_tst_crop_mono_improved.yaml \
    5 \
    none \
    ref_pose.tum
```

## Run All Monocular Cases

```bash
cd ~/ORB_SLAM3
chmod +x run_all_ir_mono_experiments.sh
./run_all_ir_mono_experiments.sh 5 ref_pose.tum
```

This runs:

```text
ir_mono_old_none
ir_mono_improved_none
ir_mono_improved_clahe
ir_mono_improved_denoise
ir_mono_improved_unsharp
ir_mono_improved_clahe_denoise
ir_mono_improved_clahe_unsharp
ir_mono_improved_denoise_unsharp
ir_mono_improved_clahe_denoise_unsharp
```

Outputs are saved under:

```text
results_ir/tst_crop/
```

## Run Single Monocular-Inertial SLAM

```bash
cd ~/ORB_SLAM3

mkdir -p results_ir/tst_crop/ir_mi_manual_01

FRONTEND_MODE=none ./Examples/Monocular-Inertial/mono_inertial_euroc \
    ./Vocabulary/ORBvoc.txt \
    ./Examples/Monocular-Inertial/IR_tst_crop.yaml \
    $DATASET \
    $TIMES \
    ir_mi_manual_01 \
    2>&1 | tee results_ir/tst_crop/ir_mi_manual_01/run_log.txt

mv f_ir_mi_manual_01.txt results_ir/tst_crop/ir_mi_manual_01/ 2>/dev/null
mv kf_ir_mi_manual_01.txt results_ir/tst_crop/ir_mi_manual_01/ 2>/dev/null
```

## Run Mono-Inertial Time Offset Sweep

```bash
cd ~/ORB_SLAM3
chmod +x run_mi_time_offset_sweep.sh
./run_mi_time_offset_sweep.sh
```

Main outputs:

```text
results_ir/tst_crop/ir_mi_Tbc_actual_offset_time_offset_summary.csv
results_ir/tst_crop/ir_mi_Tbc_actual_offset_ape_summary.txt
results_ir/tst_crop/ir_mi_Tbc_actual_offset_ape_comparison.pdf
```

View summary:

```bash
column -s, -t results_ir/tst_crop/ir_mi_Tbc_actual_offset_time_offset_summary.csv | less -S
```

Press `q` to exit `less`.

## Run IMU Filtering Sweeps at -35 ms

Full IMU filtering:

```bash
cd ~/ORB_SLAM3
chmod +x run_mi_lpf_sweep_m035.sh
./run_mi_lpf_sweep_m035.sh
```

Accelerometer-only filtering:

```bash
cd ~/ORB_SLAM3
chmod +x run_mi_acc_lpf_sweep_m035.sh
./run_mi_acc_lpf_sweep_m035.sh
```

Main outputs:

```text
results_ir/tst_crop/ir_mi_Tbc_actual_lpf_m035_summary.csv
results_ir/tst_crop/ir_mi_Tbc_actual_lpf_m035_ape_summary.txt
results_ir/tst_crop/ir_mi_Tbc_actual_acc_lpf_m035_summary.csv
```


## Plot Monocular Trajectory Comparison

Use `MPLBACKEND=Agg` so the plot is saved without blocking the terminal.

```bash
cd ~/ORB_SLAM3

MPLBACKEND=Agg evo_traj tum \
    results_ir/tst_crop/ir_mono_old_none_1/eval/f_ir_mono_old_none_1_sec.tum \
    results_ir/tst_crop/ir_mono_improved_none_1/eval/f_ir_mono_improved_none_1_sec.tum \
    results_ir/tst_crop/ir_mono_improved_clahe_1/eval/f_ir_mono_improved_clahe_1_sec.tum \
    results_ir/tst_crop/ir_mono_improved_denoise_1/eval/f_ir_mono_improved_denoise_1_sec.tum \
    --ref results_ir/tst_crop/references/ref_pose.tum \
    -as \
    --t_max_diff 0.25 \
    --plot_mode xy \
    --save_plot results_ir/tst_crop/mono_selected_traj_xy_sim3.pdf
```

Open:

```bash
explorer.exe results_ir/tst_crop/mono_selected_traj_xy_sim3.pdf
```

## Compare Multiple APE Results

Use `--use_filenames` to avoid duplicate internal trajectory names.

```bash
cd ~/ORB_SLAM3

APE_FILES=$(find results_ir/tst_crop -path "*/eval/ape_sim3.zip" | grep "ir_mono_" | sort)

evo_res $APE_FILES \
    --use_filenames \
    -p \
    --save_plot results_ir/tst_crop/all_ir_mono_ape_comparison.pdf
```

For RPE:

```bash
RPE_FILES=$(find results_ir/tst_crop -path "*/eval/rpe_trans_sim3.zip" | grep "ir_mono_" | sort)

evo_res $RPE_FILES \
    --use_filenames \
    -p \
    --save_plot results_ir/tst_crop/all_ir_mono_rpe_comparison.pdf
```

## Common Outputs

Run folders:

```text
results_ir/tst_crop/ir_mono_old_none_1/
results_ir/tst_crop/ir_mono_improved_none_1/
results_ir/tst_crop/ir_mono_improved_clahe_1/
results_ir/tst_crop/ir_mi_Tbc_actual_offset_m035ms/
results_ir/tst_crop/ir_mi_m035_modified_1/
results_ir/tst_crop/ir_mi_m035_original_1/
```

## Evaluation Notes

The reference trajectory is approximately 1 Hz. Therefore, APE and RPE are coarse trajectory comparison metrics, not dense frame-by-frame ground truth.

For mono-inertial experiments, ORB-SLAM3 may reset multiple times and save only the final active map. Low APE from a short fragment does not mean full-sequence VIO succeeded.

Check these before interpreting results:

```text
estimated poses
matched reference poses
trajectory duration
path length
scale correction
reset count in run_log.txt
```

Useful log checks:

```bash
LOG=results_ir/tst_crop/ir_mi_m035_original_1/run_log.txt

echo "Fail track:"; grep -c "Fail to track local map" "$LOG"
echo "IMU reset:"; grep -c "IMU is not or recently initialized" "$LOG"
echo "Not enough motion:"; grep -c "Not enough motion" "$LOG"
echo "Bad IMU:"; grep -c "bad imu flag" "$LOG"
echo "SO3 NaN:"; grep -c "SO3::exp failed" "$LOG"
echo "Saving trajectory:"; grep -c "Saving trajectory" "$LOG"
```

## License

This project is based on ORB-SLAM3. Please follow the original ORB-SLAM3 license and citation requirements. Additional scripts in this repository are provided for testing purpose.