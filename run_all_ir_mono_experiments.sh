#!/bin/bash

# ============================================================
# run_all_ir_mono_experiments.sh
#
# Runs IR monocular ORB-SLAM3 experiments for:
#   1. Old/cold calibration baseline
#   2. Improved calibration baseline
#   3. Improved calibration with frontend preprocessing variants
#
# Usage:
#   ./run_all_ir_mono_experiments.sh [N] [REF]
#
# Examples:
#   ./run_all_ir_mono_experiments.sh 1 ref_pose.tum
#   ./run_all_ir_mono_experiments.sh 5 ref_pose.tum
#
# Requirements:
#   ./run_n_experiment_ir_mono.sh
#   ./eval_ir_mono.sh
#   evo installed
# ============================================================

N=${1:-5}
REF=${2:-ref_pose.tum}

RESULT_ROOT=results_ir/tst_crop
DATASET=./Datasets/ir_data/euroc_tst_crop_50hz_decimated
TIMES=$DATASET/timestamps.txt

BATCH_SCRIPT=./run_n_experiment_ir_mono.sh
SUMMARY_SCRIPT=./summarize_ir_mono_results.py

OLD_YAML=./Examples/Monocular/IR_tst_crop_mono_old.yaml
IMPROVED_YAML=./Examples/Monocular/IR_tst_crop_mono_improved.yaml

REF_FILE=$RESULT_ROOT/references/$REF

mkdir -p "$RESULT_ROOT"

echo "============================================================"
echo "IR monocular ORB-SLAM3 full experiment suite"
echo "============================================================"
echo "Runs per case:      $N"
echo "Reference:          $REF"
echo "Reference file:     $REF_FILE"
echo "Dataset:            $DATASET"
echo "Timestamps:         $TIMES"
echo "Old YAML:           $OLD_YAML"
echo "Improved YAML:      $IMPROVED_YAML"
echo "Batch script:       $BATCH_SCRIPT"
echo "Results root:       $RESULT_ROOT"
echo "============================================================"

# ============================================================
# Sanity checks
# ============================================================

if [ ! -f "$BATCH_SCRIPT" ]; then
    echo "ERROR: missing batch script: $BATCH_SCRIPT"
    echo "Create run_n_experiment_ir_mono.sh first."
    exit 1
fi

if [ ! -x "$BATCH_SCRIPT" ]; then
    echo "Making batch script executable: $BATCH_SCRIPT"
    chmod +x "$BATCH_SCRIPT"
fi

if [ ! -d "$DATASET" ]; then
    echo "ERROR: dataset folder not found: $DATASET"
    exit 1
fi

if [ ! -f "$TIMES" ]; then
    echo "ERROR: timestamp file not found: $TIMES"
    exit 1
fi

if [ ! -f "$REF_FILE" ]; then
    echo "ERROR: reference trajectory not found: $REF_FILE"
    echo "Expected one of:"
    echo "  results_ir/tst_crop/references/ref_pose.tum"
    echo "  results_ir/tst_crop/references/ref_odom.tum"
    exit 1
fi

if [ ! -f "$OLD_YAML" ]; then
    echo "ERROR: old/cold baseline YAML not found:"
    echo "  $OLD_YAML"
    echo ""
    echo "Create it first, for example:"
    echo "  cp ./Examples/Monocular/IR_tst_crop_mono.yaml ./Examples/Monocular/IR_tst_crop_mono_old.yaml"
    echo ""
    echo "Only do this if the current YAML is really the old/cold configuration."
    exit 1
fi

if [ ! -f "$IMPROVED_YAML" ]; then
    echo "ERROR: improved calibration YAML not found:"
    echo "  $IMPROVED_YAML"
    echo ""
    echo "Create it first, for example:"
    echo "  cp ./Examples/Monocular/IR_tst_crop_mono.yaml ./Examples/Monocular/IR_tst_crop_mono_improved.yaml"
    echo ""
    echo "Only do this if the current YAML is really the improved configuration."
    exit 1
fi

# ============================================================
# Define experiment cases
#
# Format:
#   PREFIX | FRONTEND_MODE | YAML
#
# Keep names short because they appear in plots/tables.
# ============================================================

CASES=(
    "ir_mono_old_none|none|$OLD_YAML"

    "ir_mono_improved_none|none|$IMPROVED_YAML"
    "ir_mono_improved_clahe|clahe|$IMPROVED_YAML"
    "ir_mono_improved_denoise|denoise|$IMPROVED_YAML"
    "ir_mono_improved_unsharp|unsharp|$IMPROVED_YAML"

    "ir_mono_improved_clahe_denoise|clahe_denoise|$IMPROVED_YAML"
    "ir_mono_improved_clahe_unsharp|clahe_unsharp|$IMPROVED_YAML"
    "ir_mono_improved_denoise_unsharp|denoise_unsharp|$IMPROVED_YAML"
    "ir_mono_improved_clahe_denoise_unsharp|clahe_denoise_unsharp|$IMPROVED_YAML"
)

# Save case list for reproducibility.
CASE_LIST_FILE=$RESULT_ROOT/all_ir_mono_cases.txt
rm -f "$CASE_LIST_FILE"

echo "Experiment cases:" | tee "$CASE_LIST_FILE"
for CASE in "${CASES[@]}"
do
    IFS="|" read -r PREFIX MODE YAML <<< "$CASE"
    echo "  $PREFIX | mode=$MODE | yaml=$YAML" | tee -a "$CASE_LIST_FILE"
done

# ============================================================
# Run all cases
# ============================================================

for CASE in "${CASES[@]}"
do
    IFS="|" read -r PREFIX MODE YAML <<< "$CASE"

    echo ""
    echo "============================================================"
    echo "Running case"
    echo "PREFIX:        $PREFIX"
    echo "FRONTEND_MODE: $MODE"
    echo "YAML:          $YAML"
    echo "N:             $N"
    echo "============================================================"

    if [ ! -f "$YAML" ]; then
        echo "ERROR: YAML missing for case $PREFIX:"
        echo "  $YAML"
        echo "Skipping this case."
        continue
    fi

    "$BATCH_SCRIPT" "$PREFIX" "$YAML" "$N" "$MODE" "$REF" \
        2>&1 | tee "$RESULT_ROOT/${PREFIX}_batch_log.txt"
done

# ============================================================
# Final APE comparison across all cases and all repeated runs
# ============================================================

echo ""
echo "============================================================"
echo "Final APE comparison across all cases"
echo "============================================================"

APE_FILES=()

for CASE in "${CASES[@]}"
do
    IFS="|" read -r PREFIX MODE YAML <<< "$CASE"

    while IFS= read -r FILE; do
        APE_FILES+=("$FILE")
    done < <(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX}_*/eval/ape_sim3.zip" | sort)
done

if [ ${#APE_FILES[@]} -gt 0 ]; then
    evo_res "${APE_FILES[@]}" \
        2>&1 | tee "$RESULT_ROOT/all_ir_mono_ape_summary.txt"

    evo_res "${APE_FILES[@]}" \
        --save_plot "$RESULT_ROOT/all_ir_mono_ape_sim3_comparison.pdf"

    echo "Saved APE summary:"
    echo "  $RESULT_ROOT/all_ir_mono_ape_summary.txt"
    echo "Saved APE plot:"
    echo "  $RESULT_ROOT/all_ir_mono_ape_sim3_comparison.pdf"
else
    echo "No APE result files found."
fi

# ============================================================
# Final RPE comparison across all cases and all repeated runs
# ============================================================

echo ""
echo "============================================================"
echo "Final RPE comparison across all cases"
echo "============================================================"

RPE_FILES=()

for CASE in "${CASES[@]}"
do
    IFS="|" read -r PREFIX MODE YAML <<< "$CASE"

    while IFS= read -r FILE; do
        RPE_FILES+=("$FILE")
    done < <(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX}_*/eval/rpe_trans_sim3.zip" | sort)
done

if [ ${#RPE_FILES[@]} -gt 0 ]; then
    evo_res "${RPE_FILES[@]}" \
        2>&1 | tee "$RESULT_ROOT/all_ir_mono_rpe_summary.txt"

    echo "Saved RPE summary:"
    echo "  $RESULT_ROOT/all_ir_mono_rpe_summary.txt"
else
    echo "No RPE result files found."
fi

# ============================================================
# Final trajectory XY comparison
#
# To avoid clutter, plot first successful run from each case.
# ============================================================

echo ""
echo "============================================================"
echo "Final trajectory XY comparison"
echo "============================================================"

TRAJ_FILES=()

for CASE in "${CASES[@]}"
do
    IFS="|" read -r PREFIX MODE YAML <<< "$CASE"

    FIRST_TRAJ=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX}_*/eval/f_${PREFIX}_*_sec.tum" | sort | head -n 1)

    if [ -n "$FIRST_TRAJ" ] && [ -f "$FIRST_TRAJ" ]; then
        TRAJ_FILES+=("$FIRST_TRAJ")
    else
        echo "WARNING: no evaluated trajectory found for $PREFIX"
    fi
done

if [ -f "$REF_FILE" ] && [ ${#TRAJ_FILES[@]} -gt 0 ]; then
    echo "Reference:"
    echo "  $REF_FILE"
    echo "Trajectories:"
    printf '  %s\n' "${TRAJ_FILES[@]}"

    evo_traj tum \
        "${TRAJ_FILES[@]}" \
        --ref "$REF_FILE" \
        -as  \
        --plot_mode xy \
        --save_plot "$RESULT_ROOT/all_ir_mono_frontend_variants_traj_xy_sim3.pdf"

    echo "Saved trajectory plot:"
    echo "  $RESULT_ROOT/all_ir_mono_frontend_variants_traj_xy_sim3.pdf"
else
    echo "Could not create trajectory plot."
fi

# ============================================================
# Generate CSV and LaTeX tables
# ============================================================

echo ""
echo "============================================================"
echo "Generating CSV and LaTeX comparison tables"
echo "============================================================"

if [ -f "$SUMMARY_SCRIPT" ]; then
    python3 "$SUMMARY_SCRIPT" \
        2>&1 | tee "$RESULT_ROOT/all_ir_mono_table_generation_log.txt"
else
    echo "Summary script not found:"
    echo "  $SUMMARY_SCRIPT"
    echo "Skipping table generation."
fi

echo ""
echo "============================================================"
echo "All IR monocular experiments finished"
echo "============================================================"
echo "Results root:"
echo "  $RESULT_ROOT"
echo ""
echo "Important outputs:"
echo "  $RESULT_ROOT/all_ir_mono_cases.txt"
echo "  $RESULT_ROOT/all_ir_mono_ape_summary.txt"
echo "  $RESULT_ROOT/all_ir_mono_rpe_summary.txt"
echo "  $RESULT_ROOT/all_ir_mono_ape_sim3_comparison.pdf"
echo "  $RESULT_ROOT/all_ir_mono_frontend_variants_traj_xy_sim3.pdf"
echo "  $RESULT_ROOT/all_ir_mono_run_summary.csv"
echo "  $RESULT_ROOT/all_ir_mono_case_summary.csv"
echo "  $RESULT_ROOT/all_ir_mono_case_summary.tex"
echo "============================================================"
