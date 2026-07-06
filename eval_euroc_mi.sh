# #!/bin/bash

# RUN=$1
# GT=results/gt/V2_01_easy_gt.tum
# OUT=results/$RUN

# if [ -z "$RUN" ]; then
#     echo "Usage: ./eval_euroc_mi.sh RUN_NAME"
#     echo "Example: ./eval_euroc_mi.sh V2_01_easy_run"
#     exit 1
# fi

# if [ ! -f "f_${RUN}.txt" ]; then
#     echo "Error: f_${RUN}.txt not found."
#     echo "Make sure ORB-SLAM3 finished and saved f_${RUN}.txt"
#     exit 1
# fi

# mkdir -p "$OUT"

# cp "f_${RUN}.txt" "$OUT/"
# cp "kf_${RUN}.txt" "$OUT/" 2>/dev/null

# awk '{printf "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", $1/1000000000.0, $2, $3, $4, $5, $6, $7, $8}' \
# "f_${RUN}.txt" > "$OUT/f_${RUN}_sec.tum"

# echo "Evaluating APE / ATE for $RUN ..."
# evo_ape tum "$GT" "$OUT/f_${RUN}_sec.tum" \
# -a -v \
# --t_max_diff 0.02 \
# --save_results "$OUT/ape.zip" \
# --save_plot "$OUT/ape_plot.pdf"

# echo "Evaluating RPE for $RUN ..."
# evo_rpe tum "$GT" "$OUT/f_${RUN}_sec.tum" \
# -a -v \
# --pose_relation trans_part \
# --delta 1 \
# --delta_unit m \
# --t_max_diff 0.02 \
# --save_results "$OUT/rpe_trans.zip" \
# --save_plot "$OUT/rpe_trans_plot.pdf"

# echo "Done. Results saved in $OUT"

#!/bin/bash

RUN=$1
GT=results/gt/V2_01_easy_gt.tum
OUT=results/$RUN

if [ -z "$RUN" ]; then
    echo "Usage: ./eval_euroc_mi.sh RUN_NAME"
    exit 1
fi

if [ ! -f "f_${RUN}.txt" ]; then
    echo "Error: f_${RUN}.txt not found."
    exit 1
fi

mkdir -p "$OUT"

cp "f_${RUN}.txt" "$OUT/"
cp "kf_${RUN}.txt" "$OUT/" 2>/dev/null

awk '{printf "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", $1/1000000000.0, $2, $3, $4, $5, $6, $7, $8}' \
"f_${RUN}.txt" > "$OUT/f_${RUN}_sec.tum"

echo "Evaluating APE / ATE for $RUN ..."
evo_ape tum "$GT" "$OUT/f_${RUN}_sec.tum" \
-a -v \
--t_max_diff 0.02 \
--save_results "$OUT/ape.zip"

echo "Evaluating RPE for $RUN ..."
evo_rpe tum "$GT" "$OUT/f_${RUN}_sec.tum" \
-a -v \
--pose_relation trans_part \
--delta 1 \
--delta_unit m \
--t_max_diff 0.02 \
--save_results "$OUT/rpe_trans.zip"

echo "Done. Results saved in $OUT"
