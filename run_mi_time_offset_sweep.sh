#!/bin/bash

# ============================================================
# run_mi_time_offset_sweep.sh
#
# Tests mono-inertial ORB-SLAM3 with multiple IMU time offsets.
#
# It creates shifted EuRoC-style datasets by changing only:
#   mav0/imu0/data.csv
#
# Camera image timestamps and images remain unchanged.
#
# Usage:
#   ./run_mi_time_offset_sweep.sh [YAML] [PREFIX] [REF] [offset_seconds...]
#
# Example:
#   ./run_mi_time_offset_sweep.sh \
#   ./Examples/Monocular-Inertial/IR_tst_crop_50hz_Tbc_from_mono_actual.yaml \
#   ir_mi_Tbc_actual_offset \
#   ref_pose.tum \
#   -0.080 -0.060 -0.040 -0.020 -0.010 0.000 0.010 0.020 0.040 0.060 0.080
# ============================================================

export MPLBACKEND=Agg

YAML=${1:-./Examples/Monocular-Inertial/IR_tst_crop_50hz_Tbc_from_mono_actual.yaml}
PREFIX_BASE=${2:-ir_mi_Tbc_actual_offset}
REF=${3:-ref_pose.tum}

if [ $# -ge 3 ]; then
    shift 3
else
    shift $# 2>/dev/null
fi

if [ $# -gt 0 ]; then
    OFFSETS=("$@")
else
    OFFSETS=(-0.080 -0.060 -0.040 -0.020 -0.010 0.000 0.010 0.020 0.040 0.060 0.080)
fi

BASE_DATASET=./Datasets/ir_data/euroc_tst_crop_50hz_decimated
SHIFT_ROOT=./Datasets/ir_data/time_offset_sweep
RESULT_ROOT=results_ir/tst_crop

VOCAB=./Vocabulary/ORBvoc.txt
EXE=./Examples/Monocular-Inertial/mono_inertial_euroc
EVAL_SCRIPT=./eval_ir_mono.sh

REF_FILE=$RESULT_ROOT/references/$REF
SUMMARY_CSV=$RESULT_ROOT/${PREFIX_BASE}_time_offset_summary.csv

mkdir -p "$SHIFT_ROOT"
mkdir -p "$RESULT_ROOT"

echo "============================================================"
echo "Mono-inertial time offset sweep"
echo "============================================================"
echo "YAML:          $YAML"
echo "Prefix:        $PREFIX_BASE"
echo "Reference:     $REF"
echo "Base dataset:  $BASE_DATASET"
echo "Shift root:    $SHIFT_ROOT"
echo "Result root:   $RESULT_ROOT"
echo "Offsets:       ${OFFSETS[*]}"
echo "============================================================"

# ------------------------------------------------------------
# Checks
# ------------------------------------------------------------

if [ ! -f "$YAML" ]; then
    echo "ERROR: YAML not found: $YAML"
    exit 1
fi

if [ ! -f "$VOCAB" ]; then
    echo "ERROR: vocabulary not found: $VOCAB"
    exit 1
fi

if [ ! -f "$EXE" ]; then
    echo "ERROR: executable not found: $EXE"
    exit 1
fi

if [ ! -d "$BASE_DATASET" ]; then
    echo "ERROR: base dataset not found: $BASE_DATASET"
    exit 1
fi

if [ ! -f "$BASE_DATASET/timestamps.txt" ]; then
    echo "ERROR: timestamps.txt not found in base dataset"
    exit 1
fi

if [ ! -f "$BASE_DATASET/mav0/cam0/data.csv" ]; then
    echo "ERROR: camera data.csv not found"
    exit 1
fi

if [ ! -d "$BASE_DATASET/mav0/cam0/data" ]; then
    echo "ERROR: camera image folder not found"
    exit 1
fi

if [ ! -f "$BASE_DATASET/mav0/imu0/data.csv" ]; then
    echo "ERROR: IMU data.csv not found"
    exit 1
fi

if [ ! -f "$REF_FILE" ]; then
    echo "WARNING: reference file not found: $REF_FILE"
    echo "Evaluation may fail, but runs will continue."
fi

if [ ! -f "$EVAL_SCRIPT" ]; then
    echo "WARNING: eval script not found: $EVAL_SCRIPT"
    echo "Runs will continue without evaluation."
fi

# ------------------------------------------------------------
# Summary CSV
# ------------------------------------------------------------

echo "offset_sec,offset_ms,tag,run,dataset,first_kf,new_map,fail_track,imu_reset,not_enough_motion,bad_imu,scale_too_small,so3_nan,saved_trajectory,trajectory_file" > "$SUMMARY_CSV"

make_tag() {
    python3 - "$1" <<'PY'
import sys
x = float(sys.argv[1]) * 1000.0
sign = "p" if x >= 0 else "m"
print(f"{sign}{abs(int(round(x))):03d}ms")
PY
}

shift_imu_csv() {
    local in_csv="$1"
    local out_csv="$2"
    local offset_sec="$3"

    python3 - "$in_csv" "$out_csv" "$offset_sec" <<'PY'
import sys
from pathlib import Path

in_csv = Path(sys.argv[1])
out_csv = Path(sys.argv[2])
offset_sec = float(sys.argv[3])

out_csv.parent.mkdir(parents=True, exist_ok=True)

with open(in_csv, "r", errors="ignore") as fin, open(out_csv, "w") as fout:
    for line in fin:
        raw = line.rstrip("\n")

        if not raw.strip() or raw.lstrip().startswith("#"):
            fout.write(line)
            continue

        # Preserve delimiter style.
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

        # If the timestamp has a decimal point, assume seconds.
        # If it is a large integer, assume nanoseconds.
        if "." in t_str:
            new_t = t + offset_sec
            parts[0] = f"{new_t:.9f}"
        else:
            # EuRoC standard timestamps are usually integer nanoseconds.
            new_t = int(round(t + offset_sec * 1e9))
            parts[0] = str(new_t)

        fout.write(delim.join(parts) + "\n")
PY
}

create_shifted_dataset() {
    local offset_sec="$1"
    local tag="$2"
    local ds="$SHIFT_ROOT/euroc_tst_crop_50hz_imu_${tag}"

    rm -rf "$ds"

    mkdir -p "$ds/mav0/cam0"
    mkdir -p "$ds/mav0/imu0"

    cp "$BASE_DATASET/timestamps.txt" "$ds/timestamps.txt"
    cp "$BASE_DATASET/mav0/cam0/data.csv" "$ds/mav0/cam0/data.csv"

    # Use symlink to avoid copying all images for every offset.
    ln -s "$BASE_DATASET/mav0/cam0/data" "$ds/mav0/cam0/data"

    shift_imu_csv \
        "$BASE_DATASET/mav0/imu0/data.csv" \
        "$ds/mav0/imu0/data.csv" \
        "$offset_sec"

    echo "$ds"
}

count_log() {
    local pattern="$1"
    local log="$2"
    if [ -f "$log" ]; then
        grep -c "$pattern" "$log" 2>/dev/null
    else
        echo 0
    fi
}

# ------------------------------------------------------------
# Run sweep
# ------------------------------------------------------------

for OFFSET in "${OFFSETS[@]}"
do
    TAG=$(make_tag "$OFFSET")
    RUN=${PREFIX_BASE}_${TAG}
    RUN_DIR=$RESULT_ROOT/$RUN

    echo ""
    echo "============================================================"
    echo "Offset: $OFFSET sec"
    echo "Tag:    $TAG"
    echo "Run:    $RUN"
    echo "============================================================"

    DATASET=$(create_shifted_dataset "$OFFSET" "$TAG")
    TIMES=$DATASET/timestamps.txt

    mkdir -p "$RUN_DIR"
    cp "$YAML" "$RUN_DIR/used_config.yaml"

    rm -f "f_${RUN}.txt"
    rm -f "kf_${RUN}.txt"

    FRONTEND_MODE=none "$EXE" \
        "$VOCAB" \
        "$YAML" \
        "$DATASET" \
        "$TIMES" \
        "$RUN" \
        2>&1 | tee "$RUN_DIR/run_log.txt"

    # Move saved trajectory files if they were written in ORB_SLAM3 root.
    if [ -f "f_${RUN}.txt" ]; then
        mv "f_${RUN}.txt" "$RUN_DIR/f_${RUN}.txt"
    fi

    if [ -f "kf_${RUN}.txt" ]; then
        mv "kf_${RUN}.txt" "$RUN_DIR/kf_${RUN}.txt"
    fi

    TRAJ_FILE="$RUN_DIR/f_${RUN}.txt"

    if [ -f "$TRAJ_FILE" ]; then
        SAVED=1
        echo "Trajectory found: $TRAJ_FILE"

        if [ -f "$EVAL_SCRIPT" ]; then
            "$EVAL_SCRIPT" "$RUN" "$REF" 2>&1 | tee "$RUN_DIR/eval_log.txt"
        fi
    else
        SAVED=0
        echo "No trajectory created for $RUN"
    fi

    LOG="$RUN_DIR/run_log.txt"

    FIRST_KF=$(count_log "First KF" "$LOG")
    NEW_MAP=$(count_log "New Map created" "$LOG")
    FAIL_TRACK=$(count_log "Fail to track local map" "$LOG")
    IMU_RESET=$(count_log "IMU is not or recently initialized" "$LOG")
    NOT_ENOUGH=$(count_log "Not enough motion" "$LOG")
    BAD_IMU=$(count_log "bad imu flag" "$LOG")
    SCALE_SMALL=$(count_log "scale too small" "$LOG")
    SO3_NAN=$(count_log "SO3::exp failed" "$LOG")
    SAVING_TRAJ=$(count_log "Saving trajectory" "$LOG")

    OFFSET_MS=$(python3 - "$OFFSET" <<'PY'
import sys
print(int(round(float(sys.argv[1]) * 1000.0)))
PY
)

    echo "$OFFSET,$OFFSET_MS,$TAG,$RUN,$DATASET,$FIRST_KF,$NEW_MAP,$FAIL_TRACK,$IMU_RESET,$NOT_ENOUGH,$BAD_IMU,$SCALE_SMALL,$SO3_NAN,$SAVING_TRAJ,$TRAJ_FILE" >> "$SUMMARY_CSV"

    echo "Failure summary for $RUN:"
    echo "  First KF:          $FIRST_KF"
    echo "  New maps:          $NEW_MAP"
    echo "  Fail track:        $FAIL_TRACK"
    echo "  IMU reset:         $IMU_RESET"
    echo "  Not enough motion: $NOT_ENOUGH"
    echo "  Bad IMU flag:      $BAD_IMU"
    echo "  scale too small:   $SCALE_SMALL"
    echo "  SO3 NaN:           $SO3_NAN"
    echo "  Saving trajectory: $SAVING_TRAJ"
done

# ------------------------------------------------------------
# Final APE comparison
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo "Final APE comparison"
echo "============================================================"

APE_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX_BASE}_*/eval/ape_sim3.zip" | sort)

if [ -n "$APE_FILES" ]; then
    evo_res $APE_FILES 2>&1 | tee "$RESULT_ROOT/${PREFIX_BASE}_ape_summary.txt"

    evo_res $APE_FILES \
        --save_plot "$RESULT_ROOT/${PREFIX_BASE}_ape_comparison.pdf"
else
    echo "No APE files found."
fi

# ------------------------------------------------------------
# Final trajectory plot
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo "Final trajectory plot"
echo "============================================================"

TRAJ_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX_BASE}_*/eval/f_${PREFIX_BASE}_*_sec.tum" | sort)

if [ -f "$REF_FILE" ] && [ -n "$TRAJ_FILES" ]; then
    MPLBACKEND=Agg evo_traj tum \
        $TRAJ_FILES \
        --ref "$REF_FILE" \
        -as \
        --plot_mode xy \
        --save_plot "$RESULT_ROOT/${PREFIX_BASE}_traj_xy_sim3.pdf"

    echo "Saved trajectory plot:"
    echo "$RESULT_ROOT/${PREFIX_BASE}_traj_xy_sim3.pdf"
else
    echo "Could not create final trajectory plot."
fi

echo ""
echo "============================================================"
echo "Time offset sweep finished"
echo "============================================================"
echo "Summary CSV:"
echo "$SUMMARY_CSV"
echo ""
echo "Useful outputs:"
echo "$RESULT_ROOT/${PREFIX_BASE}_ape_summary.txt"
echo "$RESULT_ROOT/${PREFIX_BASE}_ape_comparison.pdf"
echo "$RESULT_ROOT/${PREFIX_BASE}_traj_xy_sim3.pdf"
echo "============================================================"
