#!/bin/bash

export MPLBACKEND=Agg

# ============================================================
# Repeat mono-inertial -35 ms offset experiment
# comparing modified YAML vs original YAML.
#
# Usage:
#   ./run_mi_m035_compare_yaml.sh [N]
#
# Example:
#   ./run_mi_m035_compare_yaml.sh 5
# ============================================================

N=${1:-5}
REF=ref_pose.tum

RESULT_ROOT=results_ir/tst_crop
BASE_DATASET=./Datasets/ir_data/euroc_tst_crop_50hz_decimated
SHIFT_DATASET=./Datasets/ir_data/time_offset_sweep/euroc_tst_crop_50hz_imu_m035ms

VOCAB=./Vocabulary/ORBvoc.txt
EXE=./Examples/Monocular-Inertial/mono_inertial_euroc
EVAL_SCRIPT=./eval_ir_mono.sh

MOD_YAML=./Examples/Monocular-Inertial/IR_tst_crop_50hz_Tbc_from_mono_actual.yaml
ORG_YAML=./Examples/Monocular-Inertial/IR_tst_crop.yaml

SUMMARY=$RESULT_ROOT/mi_m035_yaml_comparison_summary.csv

mkdir -p "$RESULT_ROOT"

echo "============================================================"
echo "Mono-inertial -35 ms YAML comparison"
echo "============================================================"
echo "Runs per case: $N"
echo "Base dataset:  $BASE_DATASET"
echo "Shift dataset: $SHIFT_DATASET"
echo "Modified YAML: $MOD_YAML"
echo "Original YAML: $ORG_YAML"
echo "Reference:     $REF"
echo "============================================================"

# ------------------------------------------------------------
# Checks
# ------------------------------------------------------------

if [ ! -f "$MOD_YAML" ]; then
    echo "ERROR: modified YAML not found: $MOD_YAML"
    exit 1
fi

if [ ! -f "$ORG_YAML" ]; then
    echo "ERROR: original YAML not found: $ORG_YAML"
    exit 1
fi

if [ ! -f "$EXE" ]; then
    echo "ERROR: executable not found: $EXE"
    exit 1
fi

if [ ! -f "$VOCAB" ]; then
    echo "ERROR: vocabulary not found: $VOCAB"
    exit 1
fi

if [ ! -f "$EVAL_SCRIPT" ]; then
    echo "ERROR: eval script not found: $EVAL_SCRIPT"
    exit 1
fi

# ------------------------------------------------------------
# Create -35 ms shifted dataset if missing
# ------------------------------------------------------------

if [ ! -f "$SHIFT_DATASET/mav0/imu0/data.csv" ]; then
    echo "Shifted dataset not found. Creating -35 ms IMU-shifted dataset..."

    mkdir -p "$SHIFT_DATASET/mav0/cam0"
    mkdir -p "$SHIFT_DATASET/mav0/imu0"

    cp "$BASE_DATASET/timestamps.txt" "$SHIFT_DATASET/timestamps.txt"
    cp "$BASE_DATASET/mav0/cam0/data.csv" "$SHIFT_DATASET/mav0/cam0/data.csv"

    rm -f "$SHIFT_DATASET/mav0/cam0/data"
    ln -s "$BASE_DATASET/mav0/cam0/data" "$SHIFT_DATASET/mav0/cam0/data"

    python3 - "$BASE_DATASET/mav0/imu0/data.csv" "$SHIFT_DATASET/mav0/imu0/data.csv" <<'PY'
import sys
from pathlib import Path

in_csv = Path(sys.argv[1])
out_csv = Path(sys.argv[2])
offset_sec = -0.035

out_csv.parent.mkdir(parents=True, exist_ok=True)

with open(in_csv, "r", errors="ignore") as fin, open(out_csv, "w") as fout:
    for line in fin:
        raw = line.rstrip("\n")

        if not raw.strip() or raw.lstrip().startswith("#"):
            fout.write(line)
            continue

        if "," in raw:
            parts = raw.split(",")
            delim = ","
        else:
            parts = raw.split()
            delim = " "

        try:
            t_str = parts[0].strip()
            t = float(t_str)
        except Exception:
            fout.write(line)
            continue

        if "." in t_str:
            parts[0] = f"{t + offset_sec:.9f}"
        else:
            parts[0] = str(int(round(t + offset_sec * 1e9)))

        fout.write(delim.join(parts) + "\n")
PY
else
    echo "Using existing shifted dataset:"
    echo "$SHIFT_DATASET"
fi

# ------------------------------------------------------------
# Cases
# ------------------------------------------------------------

CASES=(
    "ir_mi_m035_modified|$MOD_YAML"
    "ir_mi_m035_original|$ORG_YAML"
)

echo "case,run,fail_track,imu_reset,not_enough_motion,bad_imu,scale_too_small,so3_nan,saving_trajectory,trajectory_exists" > "$SUMMARY"

# ------------------------------------------------------------
# Run repeated experiments
# ------------------------------------------------------------

for CASE in "${CASES[@]}"
do
    IFS="|" read -r PREFIX YAML <<< "$CASE"

    echo ""
    echo "============================================================"
    echo "CASE: $PREFIX"
    echo "YAML: $YAML"
    echo "============================================================"

    for i in $(seq -w 1 "$N")
    do
        RUN=${PREFIX}_${i}
        RUN_DIR=$RESULT_ROOT/$RUN

        echo ""
        echo "------------------------------------------------------------"
        echo "Running $RUN"
        echo "------------------------------------------------------------"

        mkdir -p "$RUN_DIR"
        cp "$YAML" "$RUN_DIR/used_config.yaml"

        rm -f f_${RUN}.txt
        rm -f kf_${RUN}.txt

        FRONTEND_MODE=none "$EXE" \
            "$VOCAB" \
            "$YAML" \
            "$SHIFT_DATASET" \
            "$SHIFT_DATASET/timestamps.txt" \
            "$RUN" \
            2>&1 | tee "$RUN_DIR/run_log.txt"

        mv f_${RUN}.txt "$RUN_DIR/" 2>/dev/null
        mv kf_${RUN}.txt "$RUN_DIR/" 2>/dev/null

        TRAJ_EXISTS=0

        if [ -f "$RUN_DIR/f_${RUN}.txt" ]; then
            TRAJ_EXISTS=1
            "$EVAL_SCRIPT" "$RUN" "$REF" 2>&1 | tee "$RUN_DIR/eval_log.txt"
        else
            echo "No trajectory file created for $RUN"
        fi

        LOG=$RUN_DIR/run_log.txt

        FAIL_TRACK=$(grep -c "Fail to track local map" "$LOG")
        IMU_RESET=$(grep -c "IMU is not or recently initialized" "$LOG")
        NOT_ENOUGH=$(grep -c "Not enough motion" "$LOG")
        BAD_IMU=$(grep -c "bad imu flag" "$LOG")
        SCALE_SMALL=$(grep -c "scale too small" "$LOG")
        SO3_NAN=$(grep -c "SO3::exp failed" "$LOG")
        SAVING_TRAJ=$(grep -c "Saving trajectory" "$LOG")

        echo "$PREFIX,$RUN,$FAIL_TRACK,$IMU_RESET,$NOT_ENOUGH,$BAD_IMU,$SCALE_SMALL,$SO3_NAN,$SAVING_TRAJ,$TRAJ_EXISTS" >> "$SUMMARY"

        echo "Failure summary for $RUN:"
        echo "  fail_track:        $FAIL_TRACK"
        echo "  imu_reset:         $IMU_RESET"
        echo "  not_enough_motion: $NOT_ENOUGH"
        echo "  bad_imu:           $BAD_IMU"
        echo "  scale_too_small:   $SCALE_SMALL"
        echo "  so3_nan:           $SO3_NAN"
        echo "  saving_trajectory: $SAVING_TRAJ"
        echo "  trajectory_exists: $TRAJ_EXISTS"
    done
done

# ------------------------------------------------------------
# Print summary table
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo "Failure summary table"
echo "============================================================"
column -s, -t "$SUMMARY"

# ------------------------------------------------------------
# APE comparison
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo "APE comparison"
echo "============================================================"

APE_FILES=$(find "$RESULT_ROOT" \( \
    -path "$RESULT_ROOT/ir_mi_m035_modified_*/eval/ape_sim3.zip" -o \
    -path "$RESULT_ROOT/ir_mi_m035_original_*/eval/ape_sim3.zip" \
    \) | sort)

if [ -n "$APE_FILES" ]; then
    evo_res $APE_FILES \
        2>&1 | tee "$RESULT_ROOT/mi_m035_yaml_comparison_ape_summary.txt"

    evo_res $APE_FILES \
        --save_plot "$RESULT_ROOT/mi_m035_yaml_comparison_ape.pdf"
else
    echo "No APE files found."
fi

# ------------------------------------------------------------
# Trajectory XY comparison plot
# Plot first successful run from each case
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo "Trajectory XY comparison"
echo "============================================================"

TRAJ_FILES=()

MOD_TRAJ=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/ir_mi_m035_modified_*/eval/f_ir_mi_m035_modified_*_sec.tum" | sort | head -n 1)
ORG_TRAJ=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/ir_mi_m035_original_*/eval/f_ir_mi_m035_original_*_sec.tum" | sort | head -n 1)

if [ -n "$MOD_TRAJ" ]; then
    TRAJ_FILES+=("$MOD_TRAJ")
fi

if [ -n "$ORG_TRAJ" ]; then
    TRAJ_FILES+=("$ORG_TRAJ")
fi

if [ ${#TRAJ_FILES[@]} -gt 0 ]; then
    echo "Trajectories selected:"
    printf '%s\n' "${TRAJ_FILES[@]}"

    MPLBACKEND=Agg evo_traj tum \
        "${TRAJ_FILES[@]}" \
        --ref "$RESULT_ROOT/references/$REF" \
        -as \
        --t_max_diff 0.25 \
        --plot_mode xy \
        --save_plot "$RESULT_ROOT/mi_m035_yaml_comparison_traj_xy_sim3.pdf" || true

    echo "Saved trajectory plot:"
    echo "$RESULT_ROOT/mi_m035_yaml_comparison_traj_xy_sim3.pdf"
else
    echo "No evaluated trajectories found for trajectory plot."
fi

echo ""
echo "============================================================"
echo "Done"
echo "============================================================"
echo "Summary:"
echo "$SUMMARY"
echo ""
echo "APE summary:"
echo "$RESULT_ROOT/mi_m035_yaml_comparison_ape_summary.txt"
echo ""
echo "Trajectory plot:"
echo "$RESULT_ROOT/mi_m035_yaml_comparison_traj_xy_sim3.pdf"
