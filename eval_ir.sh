#!/bin/bash

RUN=$1
REF=${2:-ref_pose.tum}

BASE=results_ir/tst_crop
OUT=$BASE/$RUN
GT=$BASE/references/$REF

if [ -z "$RUN" ]; then
    echo "Usage: ./eval_ir.sh RUN_NAME [ref_pose.tum|ref_odom.tum]"
    echo "Example: ./eval_ir.sh baseline_01 ref_pose.tum"
    exit 1
fi

if [ ! -f "$OUT/CameraTrajectory.txt" ]; then
    echo "Error: $OUT/CameraTrajectory.txt not found."
    exit 1
fi

if [ ! -f "$GT" ]; then
    echo "Error: reference file $GT not found."
    exit 1
fi

mkdir -p "$OUT/eval"

FIRST_TS=$(awk 'NR==1 {print $1}' "$OUT/CameraTrajectory.txt")

awk -v first="$FIRST_TS" '
{
    if (first > 1000000000000)
        printf "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", $1/1000000000.0, $2, $3, $4, $5, $6, $7, $8;
    else
        printf "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", $1, $2, $3, $4, $5, $6, $7, $8;
}
' "$OUT/CameraTrajectory.txt" > "$OUT/eval/CameraTrajectory_sec.tum"

echo "Evaluating APE for $RUN using $REF"

evo_ape tum "$GT" "$OUT/eval/CameraTrajectory_sec.tum" \
-a -v \
--t_max_diff 0.15 \
--save_results "$OUT/eval/ape.zip"

echo "Evaluating RPE for $RUN using $REF"

evo_rpe tum "$GT" "$OUT/eval/CameraTrajectory_sec.tum" \
-a -v \
--pose_relation trans_part \
--delta 1 \
--delta_unit f \
--t_max_diff 0.15 \
--save_results "$OUT/eval/rpe_trans.zip"

echo "Done. Results saved in $OUT/eval"
