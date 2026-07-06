#!/bin/bash

export MPLBACKEND=Agg

YAML=./Examples/Monocular-Inertial/IR_tst_crop_50hz_Tbc_from_mono_actual.yaml
BASE_DATASET=./Datasets/ir_data/euroc_tst_crop_50hz_decimated
RESULT_ROOT=results_ir/tst_crop
VOCAB=./Vocabulary/ORBvoc.txt
EXE=./Examples/Monocular-Inertial/mono_inertial_euroc
OFFSET=-0.035
REF=ref_pose.tum

CUTOFFS=(5 8 10 12 15)

SUMMARY=$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf_m035_summary.csv

mkdir -p "$RESULT_ROOT"

echo "cutoff_hz,run,fail_track,imu_reset,not_enough_motion,bad_imu,scale_too_small,so3_nan,saving_trajectory,trajectory_exists" > "$SUMMARY"

echo "============================================================"
echo "Mono-inertial ACC-only LPF sweep at -35 ms"
echo "============================================================"
echo "YAML: $YAML"
echo "Base dataset: $BASE_DATASET"
echo "Offset: $OFFSET sec"
echo "Cutoffs: ${CUTOFFS[*]}"
echo "Gyro: unchanged"
echo "Acc: low-pass filtered"
echo "============================================================"

for CUTOFF in "${CUTOFFS[@]}"
do
    DATASET=$HOME/Datasets/ir_data/euroc_tst_crop_50hz_acc_lpf${CUTOFF}_offset_m035ms
    RUN=ir_mi_Tbc_actual_acc_lpf${CUTOFF}_m035ms_01
    RUN_DIR=$RESULT_ROOT/$RUN

    echo ""
    echo "============================================================"
    echo "ACC cutoff: $CUTOFF Hz"
    echo "Dataset: $DATASET"
    echo "Run: $RUN"
    echo "============================================================"

    python3 make_imu_acc_lpf_dataset.py \
        --base "$BASE_DATASET" \
        --out "$DATASET" \
        --cutoff "$CUTOFF" \
        --offset "$OFFSET" \
        --order 2

    mkdir -p "$RUN_DIR"
    cp "$YAML" "$RUN_DIR/used_config.yaml"

    rm -f f_${RUN}.txt
    rm -f kf_${RUN}.txt

    FRONTEND_MODE=none "$EXE" \
        "$VOCAB" \
        "$YAML" \
        "$DATASET" \
        "$DATASET/timestamps.txt" \
        "$RUN" \
        2>&1 | tee "$RUN_DIR/run_log.txt"

    mv f_${RUN}.txt "$RUN_DIR/" 2>/dev/null
    mv kf_${RUN}.txt "$RUN_DIR/" 2>/dev/null

    TRAJ_EXISTS=0
    if [ -f "$RUN_DIR/f_${RUN}.txt" ]; then
        TRAJ_EXISTS=1
        ./eval_ir_mono.sh "$RUN" "$REF" 2>&1 | tee "$RUN_DIR/eval_log.txt"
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

    echo "$CUTOFF,$RUN,$FAIL_TRACK,$IMU_RESET,$NOT_ENOUGH,$BAD_IMU,$SCALE_SMALL,$SO3_NAN,$SAVING_TRAJ,$TRAJ_EXISTS" >> "$SUMMARY"

    echo "Failure summary:"
    echo "  fail_track:        $FAIL_TRACK"
    echo "  imu_reset:         $IMU_RESET"
    echo "  not_enough_motion: $NOT_ENOUGH"
    echo "  bad_imu:           $BAD_IMU"
    echo "  scale_too_small:   $SCALE_SMALL"
    echo "  so3_nan:           $SO3_NAN"
    echo "  saving_trajectory: $SAVING_TRAJ"
    echo "  trajectory_exists: $TRAJ_EXISTS"
done

echo ""
echo "============================================================"
echo "ACC-only LPF sweep summary"
echo "============================================================"
column -s, -t "$SUMMARY"

echo ""
echo "============================================================"
echo "APE comparison"
echo "============================================================"

APE_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf*_m035ms_01/eval/ape_sim3.zip" | sort)

if [ -n "$APE_FILES" ]; then
    evo_res $APE_FILES 2>&1 | tee "$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf_m035_ape_summary.txt"

    evo_res $APE_FILES \
        --save_plot "$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf_m035_ape_comparison.pdf"
else
    echo "No APE files found."
fi

echo ""
echo "============================================================"
echo "Trajectory comparison"
echo "============================================================"

TRAJ_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf*_m035ms_01/eval/f_ir_mi_Tbc_actual_acc_lpf*_m035ms_01_sec.tum" | sort)

if [ -n "$TRAJ_FILES" ]; then
    evo_traj tum \
        $TRAJ_FILES \
        --ref "$RESULT_ROOT/references/$REF" \
        -as \
        --t_max_diff 0.25 \
        --plot_mode xy \
        --save_plot "$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf_m035_traj_xy_sim3.pdf" || true
else
    echo "No trajectory files found for plot."
fi

echo ""
echo "Done."
echo "Summary CSV:"
echo "$SUMMARY"
echo ""
echo "APE summary:"
echo "$RESULT_ROOT/ir_mi_Tbc_actual_acc_lpf_m035_ape_summary.txt"
