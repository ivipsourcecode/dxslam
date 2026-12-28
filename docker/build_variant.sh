#!/bin/bash
# Diagnostic builds, not part of the criterion. Run inside the image, with the data folder mounted:
#   build_variant.sh native <folder>   upstream's own -march=native flags, code unchanged
#   build_variant.sh r27 <folder>      search radius of GitHub issue 27 (1.2*r in place of a fixed 1 pixel)
#   build_variant.sh slow <folder>     200 ms of sleep after each frame in place of 20 ms
#   build_variant.sh r27slow <folder>  both changes
#   build_variant.sh aug2020 <folder>  upstream at d2ff744 (14 August 2020, near the date of the paper); needs the network
# Then: run_demo.sh slam with SYSTEMS=dxslam_<name> and DXSLAM_BIN=<folder>/Examples/RGB-D/rgbd_tum
set -eu
name=$1
dir=$2
flags="-march=x86-64 -msse4.2 -mpopcnt"
if [ "$name" = aug2020 ]; then
    git clone -q https://github.com/ivipsourcecode/dxslam "$dir"
    git -C "$dir" checkout -q d2ff744
else
    cp -r /opt/dxslam "$dir"
fi
cd "$dir"
rm -rf build lib Thirdparty/*/build Thirdparty/*/lib
case $name in
    native) sed -i "s/$flags/-march=native/g" CMakeLists.txt Thirdparty/DBoW2/CMakeLists.txt Thirdparty/g2o/CMakeLists.txt
        grep -c "march=native" CMakeLists.txt ;;
    r27 | slow | r27slow)
        if [ "$name" != slow ]; then
            sed -i 's/mTrackProjY,1,nPredictedLevel-1/mTrackProjY,1.2*r,nPredictedLevel-1/' src/Matcher.cc
            grep -n "1\.2\*r" src/Matcher.cc
        fi
        if [ "$name" != r27 ]; then
            sed -i 's/usleep(1000 \* 20)/usleep(1000 * 200)/' Examples/RGB-D/rgbd_tum.cc
            grep -n "1000 \* 200" Examples/RGB-D/rgbd_tum.cc
        fi ;;
    aug2020) sed -i "s/-march=native/$flags/g" CMakeLists.txt Thirdparty/DBoW2/CMakeLists.txt Thirdparty/g2o/CMakeLists.txt
        sed -i 's/DXSLAM::System::RGBD, *true)/DXSLAM::System::RGBD, false)/' Examples/RGB-D/rgbd_tum.cc
        grep -n "System::RGBD, false)" Examples/RGB-D/rgbd_tum.cc ;;
    *) echo "unknown variant $name"; exit 2 ;;
esac
for d in Thirdparty/cnpy Thirdparty/fbow Thirdparty/DBoW2 Thirdparty/g2o .; do
    mkdir -p "$d/build"
    (cd "$d/build" && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2)
done
