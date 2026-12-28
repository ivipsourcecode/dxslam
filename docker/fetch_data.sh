#!/bin/bash
# Usage: fetch_data.sh <data>   Anonymous downloads: DXSLAM release 1.0.0 and five TUM RGB-D sequences (3 GB).
# SEQS="sitting_static" fetch_data.sh <data> gets only the named sequences.
set -eu
data=$(realpath -m "$1")
release=https://github.com/ivipsourcecode/dxslam/releases/download/1.0.0
tum=https://cvg.cit.tum.de/rgbd/dataset/freiburg3
get() { # url, target folder, tar options
    [ -e "$2/.complete" ] && return
    mkdir -p "$2"
    curl -fL -C - --retry 5 -o "$2.part" "$1"
    tar -xf "$2.part" -C "$2" "${@:3}"
    rm "$2.part"
    touch "$2/.complete"
}
mkdir -p "$data/assets" "$data/tum"
get "$release/DXSLAM.tar.xz" "$data/assets/DXSLAM"
get "$release/model.tar.xz" "$data/assets/model"
for s in ${SEQS:-walking_xyz walking_static walking_halfsphere sitting_static sitting_halfsphere}; do
    get "$tum/rgbd_dataset_freiburg3_$s.tgz" "$data/tum/$s" --strip-components=1
done
