#!/bin/bash

RUN=$1
REF=${2:-ref_pose.tum}

BASE=results_ir/tst_crop
OUT=$BASE/$RUN
GT=$BASE/references/$REF

if [ -z "$RUN" ]; then
    echo "Usage: ./eval_ir_mono.sh RUN_NAME [ref_pose.tum|ref_odom.tum]"
    exit 1
fi

if [ ! -f "$OUT/f_${RUN}.txt" ]; then
    echo "Error: $OUT/f_${RUN}.txt not found."
    exit 1
fi

if [ ! -f "$GT" ]; then
    echo "Error: reference file not found: $GT"
    exit 1
fi

mkdir -p "$OUT/eval"

awk '{
    if ($1 > 1000000000000)
        printf "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", $1/1000000000.0, $2, $3, $4, $5, $6, $7, $8;
    else
        printf "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", $1, $2, $3, $4, $5, $6, $7, $8;
}' "$OUT/f_${RUN}.txt" > "$OUT/eval/f_${RUN}_sec.tum"

echo "APE with Sim(3) alignment, correct for monocular scale"
evo_ape tum "$GT" "$OUT/eval/f_${RUN}_sec.tum" \
-as -v \
--t_max_diff 0.25 \
--save_results "$OUT/eval/ape_sim3.zip"

echo "APE with SE(3) alignment, only for debugging scale error"
evo_ape tum "$GT" "$OUT/eval/f_${RUN}_sec.tum" \
-a -v \
--t_max_diff 0.25 \
--save_results "$OUT/eval/ape_se3.zip"

echo "RPE with Sim(3) alignment"
evo_rpe tum "$GT" "$OUT/eval/f_${RUN}_sec.tum" \
-as -v \
--pose_relation trans_part \
--delta 1 \
--delta_unit f \
--t_max_diff 0.25 \
--save_results "$OUT/eval/rpe_trans_sim3.zip"

echo "Done. Results saved in $OUT/eval"
