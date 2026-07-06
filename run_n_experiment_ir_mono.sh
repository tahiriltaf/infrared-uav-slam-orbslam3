#!/bin/bash

# ============================================================
# run_n_experiment_ir_mono.sh
#
# Run one IR monocular ORB-SLAM3 case N times.
#
# Usage:
#   ./run_n_experiment_ir_mono.sh PREFIX YAML_FILE N MODE REF
#
# Example:
#   ./run_n_experiment_ir_mono.sh ir_mono_improved_clahe \
#   ./Examples/Monocular/IR_tst_crop_mono_improved.yaml \
#   5 clahe ref_pose.tum
# ============================================================

PREFIX=$1
YAML=$2
N=${3:-5}
MODE=${4:-none}
REF=${5:-ref_pose.tum}

DATASET=./Datasets/ir_data/euroc_tst_crop_50hz_decimated
VOCAB=./Vocabulary/ORBvoc.txt
TIMES=$DATASET/timestamps.txt
EXE=./Examples/Monocular/mono_euroc
RESULT_ROOT=results_ir/tst_crop

if [ -z "$PREFIX" ] || [ -z "$YAML" ]; then
    echo "Usage:"
    echo "./run_n_experiment_ir_mono.sh PREFIX YAML_FILE N MODE REF"
    echo ""
    echo "Example:"
    echo "./run_n_experiment_ir_mono.sh ir_mono_improved_clahe ./Examples/Monocular/IR_tst_crop_mono_improved.yaml 5 clahe ref_pose.tum"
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

if [ ! -f "$YAML" ]; then
    echo "ERROR: YAML not found: $YAML"
    exit 1
fi

if [ ! -d "$DATASET" ]; then
    echo "ERROR: dataset folder not found: $DATASET"
    exit 1
fi

if [ ! -f "$TIMES" ]; then
    echo "ERROR: timestamps file not found: $TIMES"
    exit 1
fi

if [ ! -f "./eval_ir_mono.sh" ]; then
    echo "ERROR: eval script not found: ./eval_ir_mono.sh"
    exit 1
fi

ulimit -c 0
mkdir -p "$RESULT_ROOT"

echo "============================================================"
echo "IR monocular repeated experiment"
echo "PREFIX:        $PREFIX"
echo "YAML:          $YAML"
echo "N:             $N"
echo "FRONTEND_MODE: $MODE"
echo "DATASET:       $DATASET"
echo "TIMES:         $TIMES"
echo "REFERENCE:     $REF"
echo "============================================================"

for i in $(seq -w 1 "$N")
do
    RUN=${PREFIX}_${i}
    RUN_DIR=$RESULT_ROOT/$RUN

    echo ""
    echo "============================================================"
    echo "Running:       $RUN"
    echo "Mode:          $MODE"
    echo "YAML:          $YAML"
    echo "Result folder: $RUN_DIR"
    echo "============================================================"

    mkdir -p "$RUN_DIR"

    rm -f "f_${RUN}.txt"
    rm -f "kf_${RUN}.txt"
    rm -f "$RUN_DIR/f_${RUN}.txt"
    rm -f "$RUN_DIR/kf_${RUN}.txt"

    cp "$YAML" "$RUN_DIR/used_config.yaml"

    FRONTEND_MODE=$MODE "$EXE" \
        "$VOCAB" \
        "$YAML" \
        "$DATASET" \
        "$TIMES" \
        "$RUN" \
        2>&1 | tee "$RUN_DIR/run_log.txt"

    # Some builds save trajectories in current folder.
    if [ -f "f_${RUN}.txt" ]; then
        mv "f_${RUN}.txt" "$RUN_DIR/f_${RUN}.txt"
    fi

    if [ -f "kf_${RUN}.txt" ]; then
        mv "kf_${RUN}.txt" "$RUN_DIR/kf_${RUN}.txt"
    fi

    # Some modified builds may already save into the result folder.
    if [ -f "$RUN_DIR/f_${RUN}.txt" ]; then
        echo "Trajectory found: $RUN_DIR/f_${RUN}.txt"
        ./eval_ir_mono.sh "$RUN" "$REF" 2>&1 | tee "$RUN_DIR/eval_log.txt"
    else
        echo "ERROR: f_${RUN}.txt was not created. Skipping evaluation."
    fi
done

echo ""
echo "============================================================"
echo "APE summary for prefix: $PREFIX"
echo "============================================================"

APE_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX}_*/eval/ape_sim3.zip" | sort)

if [ -n "$APE_FILES" ]; then
    evo_res $APE_FILES
    evo_res $APE_FILES --save_plot "$RESULT_ROOT/${PREFIX}_ape_sim3_comparison.pdf"
else
    echo "No APE files found for prefix: $PREFIX"
fi

echo ""
echo "============================================================"
echo "RPE summary for prefix: $PREFIX"
echo "============================================================"

RPE_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX}_*/eval/rpe_trans_sim3.zip" | sort)

if [ -n "$RPE_FILES" ]; then
    evo_res $RPE_FILES
else
    echo "No RPE files found for prefix: $PREFIX"
fi

echo ""
echo "============================================================"
echo "Trajectory XY plot for prefix: $PREFIX"
echo "============================================================"

REF_FILE="$RESULT_ROOT/references/$REF"
TRAJ_FILES=$(find "$RESULT_ROOT" -path "$RESULT_ROOT/${PREFIX}_*/eval/f_${PREFIX}_*_sec.tum" | sort)

if [ -f "$REF_FILE" ] && [ -n "$TRAJ_FILES" ]; then
    evo_traj tum \
        $TRAJ_FILES \
        --ref "$REF_FILE" \
        -as \
        --plot_mode xy \
        --save_plot "$RESULT_ROOT/${PREFIX}_traj_xy_sim3.pdf"

    echo "Saved trajectory plot:"
    echo "$RESULT_ROOT/${PREFIX}_traj_xy_sim3.pdf"
else
    echo "Could not create trajectory plot for prefix: $PREFIX"
fi

echo ""
echo "Done with prefix: $PREFIX"
