# DXSLAM (IROS 2020) and its baseline ORB-SLAM2 on TUM RGB-D fr3 sequences, headless, CPU only.
#
#   docker build -t dxslam-demo .
#   bash docker/fetch_data.sh <data>          # model, vocabulary and five TUM sequences (about 3 GB, SEQS=sitting_static: 0.7 GB)
#   docker run --rm --init --cpus=2 --memory=6g --user "$(id -u)" -e NVIDIA_VISIBLE_DEVICES=void \
#       -v <data>:/data dxslam-demo [all | features | slam | eval]
#
# Features go to <data>/features, trajectories to <data>/runs. SEQS, SYSTEMS and REPS select the work.
FROM ubuntu:18.04

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates pkg-config \
        libopencv-dev libeigen3-dev libglew-dev libgl1-mesa-dev libboost-system-dev libssl-dev \
        python3 python3-pip python3-setuptools python3-wheel \
    && rm -rf /var/lib/apt/lists/*

# TensorFlow 1.12 as the README asks; the other pins are the last ones that suit it on Python 3.6
RUN python3 -m pip install --no-cache-dir "pip==20.3.4" \
    && python3 -m pip install --no-cache-dir "numpy==1.16.4" "protobuf==3.17.3" "h5py==2.10.0" \
        "grpcio==1.30.0" "tensorflow==1.12.0" "opencv-python-headless==4.1.2.30"

RUN git clone -q --branch v0.5 --depth 1 https://github.com/stevenlovegrove/Pangolin.git /opt/Pangolin \
    && cmake -S /opt/Pangolin -B /opt/Pangolin/build -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF 2>/dev/null \
    || (mkdir -p /opt/Pangolin/build && cd /opt/Pangolin/build \
        && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF)
RUN make -C /opt/Pangolin/build -j2 install && ldconfig

# -march=native would tie the image to one CPU and mixes Eigen alignments; the same flags serve both systems
ARG ARCH_FLAGS="-march=x86-64 -msse4.2 -mpopcnt"

# Baseline: ORB-SLAM2, viewer off, missing <unistd.h> added
ARG ORB_COMMIT=f2e6f51cdc8d067655d90a78c06261378e07e8f3
RUN git clone -q https://github.com/raulmur/ORB_SLAM2.git /opt/ORB_SLAM2 \
    && cd /opt/ORB_SLAM2 && git checkout -q "$ORB_COMMIT" \
    && sed -i "s/-march=native/$ARCH_FLAGS/g" CMakeLists.txt Thirdparty/DBoW2/CMakeLists.txt Thirdparty/g2o/CMakeLists.txt \
    && sed -i 's/ORB_SLAM2::System::RGBD,true)/ORB_SLAM2::System::RGBD,false)/' Examples/RGB-D/rgbd_tum.cc \
    && grep -q 'System::RGBD,false)' Examples/RGB-D/rgbd_tum.cc \
    && for d in Thirdparty/DBoW2 Thirdparty/g2o; do \
         mkdir -p $d/build && (cd $d/build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2) || exit 1; done \
    && mkdir -p build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-include unistd.h" && make -j2 rgbd_tum \
    && cd ../Vocabulary && tar -xf ORBvoc.txt.tar.gz && rm ORBvoc.txt.tar.gz

# DXSLAM: the steps of build.sh without its downloads and without unbounded "make -j"
COPY . /opt/dxslam
RUN cd /opt/dxslam \
    && sed -i "s/-march=native/$ARCH_FLAGS/g" CMakeLists.txt Thirdparty/DBoW2/CMakeLists.txt Thirdparty/g2o/CMakeLists.txt \
    && sed -i 's/DXSLAM::System::RGBD, true)/DXSLAM::System::RGBD, false)/' Examples/RGB-D/rgbd_tum.cc \
    && grep -q 'System::RGBD, false)' Examples/RGB-D/rgbd_tum.cc \
    && for d in cnpy fbow DBoW2 g2o; do \
         mkdir -p Thirdparty/$d/build && (cd Thirdparty/$d/build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2) || exit 1; done \
    && mkdir -p build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2

RUN useradd -m demo
USER demo
ENTRYPOINT ["bash", "/opt/dxslam/docker/run_demo.sh"]
CMD ["all"]
