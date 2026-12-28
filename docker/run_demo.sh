#!/bin/bash
# HF-Net features, then REPS runs of each system on each sequence, then the ATE table. See Dockerfile.
set -u
data=${DATA:-/data}
root=/opt/dxslam
step=${1:-all}
reps=${REPS:-5}
read -r -a seqs <<< "${SEQS:-walking_static sitting_static walking_xyz walking_halfsphere sitting_halfsphere}"
read -r -a systems <<< "${SYSTEMS:-dxslam orbslam2}"
settings=/opt/ORB_SLAM2/Examples/RGB-D/TUM3.yaml
runs=$data/runs
mkdir -p "$runs" "$data/features"

features() {
    # getFeature.py opens ./model/hfnet, so it runs from the folder that holds the unpacked model
    model=$(dirname "$(dirname "$(find "$data/assets/model" -name saved_model.pb | head -1)")")
    for s in "${seqs[@]}"; do
        out=$data/features/$s
        [ -e "$out/.complete" ] && continue
        echo "[demo] HF-Net $s: $(find "$data/tum/$s/rgb" -name '*.png' | wc -l) images, start $(date +%T)"
        (cd "$(dirname "$model")" && python3 $root/hf-net/getFeature.py "$data/tum/$s/rgb" "$out") \
            > "$data/features/$s.log" 2>&1 || { tail -5 "$data/features/$s.log"; exit 1; }
        touch "$out/.complete"
        echo "[demo] HF-Net $s: end $(date +%T), load $(cut -d' ' -f1 /proc/loadavg)"
    done
}

slam() {
    for s in "${seqs[@]}"; do
        python3 $root/docker/evaluate.py associate "$data/tum/$s" "$runs/$s.assoc" || exit 1
    done
    for r in $(seq 1 "$reps"); do for s in "${seqs[@]}"; do for y in "${systems[@]}"; do
        out=$runs/$y/$s/$r
        [ -e "$out/exit" ] && continue
        mkdir -p "$out"
        cd "$out" || exit 1
        case $y in
            orbslam2) cmd=(/opt/ORB_SLAM2/Examples/RGB-D/rgbd_tum /opt/ORB_SLAM2/Vocabulary/ORBvoc.txt
                "$settings" "$data/tum/$s" "$runs/$s.assoc") ;;
            *) cmd=("${DXSLAM_BIN:-$root/Examples/RGB-D/rgbd_tum}" "$data/assets/DXSLAM/DXSLAM.fbow"
                "$settings" "$data/tum/$s" "$runs/$s.assoc" "$data/features/$s") ;;
        esac
        t0=$SECONDS
        timeout 900 "${cmd[@]}" > run.log 2>&1
        code=$?
        echo "$code" > exit
        echo "[demo] $y $s run $r: exit $code, $((SECONDS - t0)) s, load $(cut -d' ' -f1 /proc/loadavg)"
    done; done; done
}

case $step in
    features) features ;;
    slam) slam ;;
    eval) ;;
    all) features; slam ;;
    *) echo "unknown step $step"; exit 2 ;;
esac
[ "$step" = features ] || python3 $root/docker/evaluate.py table "$data"
