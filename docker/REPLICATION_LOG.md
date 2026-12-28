---
venue: IROS
year: 2020
repo: ivipsourcecode__dxslam
url: https://github.com/ivipsourcecode/dxslam
commit: da22f51
paper: "DXSLAM: A Robust and Efficient Visual SLAM System with Deep Features"
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/criterion.txt, docker/fetch_data.sh, docker/run_demo.sh, docker/evaluate.py, docker/build_variant.sh
base_image: ubuntu:18.04
gpu_required: "no"
data: "downloaded: five TUM RGB-D fr3 sequences (2.7 GB), HF-Net model and vocabulary of release 1.0.0 (223 MB)"
demo: HF-Net features on CPU, then 5 runs of DXSLAM and of ORB-SLAM2 on five TUM fr3 sequences, ATE against Table II
run_command: docker build -t osrr/ivipsourcecode__dxslam:demo . && bash docker/fetch_data.sh <data> && docker run --rm --init --cpus=2 --memory=6g --user "$(id -u)" -v <data>:/data osrr/ivipsourcecode__dxslam:demo
result: partial
result_detail: "1/5 DXSLAM cells of Table II reproduced (sitting_static 0.0059 m, paper 0.0068); walking_static 0.171 m (paper 0.0167) but below ORB-SLAM2 (0.403); tracking lost on walking_xyz (22-33 % of frames), walking_half (20-84 %), sitting_half (87-92 %); ORB-SLAM2 near the paper on 4/5"
fixes: "viewer off in both rgbd_tum programs; TUM3.yaml taken from ORB-SLAM2 (missing upstream); -march=native replaced by x86-64 + SSE4.2; make -j2; -include unistd.h for ORB-SLAM2; TensorFlow 1.12 pins"
image_size: 1.94 GB
build_minutes: 9
work_minutes: 260
date: "2026-12-28"
---

## Summary

DXSLAM replaces the ORB features of ORB-SLAM2 by HF-Net features. The code, the trained network, the vocabulary and
the TUM data are all public, and everything builds and runs headless on CPU. The accuracy of Table II is mostly not
reproduced: the released code matches the paper on `sitting_static`, has ten times the paper's error on
`walking_static`, and loses tracking on the other three sequences. ORB-SLAM2, run in the same image with the same
settings, image lists and evaluator, gives numbers close to the paper's ORB-SLAM2 column on the four sequences where
it mostly keeps tracking (3 of 5 runs on walking_xyz), so the evaluation itself is sound. The claim "DXSLAM below ORB-SLAM2 in dynamic scenes" is
confirmed on `walking_static` only.

## Repository

- `hf-net/getFeature.py`: HF-Net inference, one `.npy`/`.txt` set per image. No training code.
- `src/`: ORB-SLAM2 with float descriptors, fbow, and relocalization by global descriptor.
- `Examples/RGB-D/rgbd_tum.cc`: the only program. `CameraTrajectory.txt` holds every tracked frame (frames in the lost
  state are left out); `KeyFrameTrajectory.txt` holds the keyframes.
- Open issues 4, 23 and 32 report lost tracking and large errors on TUM. Three users lose tracking (issue 4; one of
  them on a freiburg2 sequence) and three others do not get the errors of the paper (issues 23 and 32). Issue 27 proposes
  a wider search window. The authors have not answered in these issues.

## Steps

1. Criterion written before the first run (`docker/criterion.txt`): 5 runs per sequence and system; a run with less
   than 90 % of the frames tracked is a failure and counts as infinite error in the median; limits of
   max(1.5 x paper, paper + 0.01 m), or 2 x paper for walking_xyz and walking_half. Success needs 4/5 cells and the
   ordering in 3/3 walking sequences.
2. Image: Ubuntu 18.04, OpenCV 3.2, Pangolin 0.5, TensorFlow 1.12.0 on Python 3.6. The steps of `build.sh` are in the
   Dockerfile with `make -j2`. It built at the first attempt.
3. HF-Net on 2 CPUs: about 0.8 s per image, 4486 images in 61 minutes (load 2 to 7). Two passes over 10 images gave
   identical files.
4. 25 runs of each system. The program is offline: each frame is processed, none is dropped. All 50 runs ended with
   exit code 0 (load 2 to 5).
5. Because the result was bad, two diagnostic builds (not counted, `docker/build_variant.sh`):
   - `native`: upstream's own `-march=native`, to exclude the changed compiler flags as the cause. 3 runs on three
     sequences: same behaviour (walking_static 0.128-0.174 m; walking_xyz 24-34 % tracked; sitting_half 85-90 %).
   - `r27`: the search window proposed in GitHub issue 27 (`1.2*r` in place of a fixed 1 pixel in `Matcher.cc`).

## Result

ATE RMSE in m, SE(3) alignment without scale, all tracked frames; median (min-max) of 5 runs.
The values of runs that lost tracking cover only the tracked part and are not comparable with the paper.

| fr3 sequence | ORB-SLAM2 paper | ORB-SLAM2 here | DXSLAM paper | DXSLAM here | DXSLAM frames tracked | Cell |
| --- | --- | --- | --- | --- | --- | --- |
| walking_xyz | 0.7521 | 0.772, 3/5 valid (0.634-0.772 valid) | 0.3088 | lost, 0/5 valid (0.241-0.283) | 22-33 % | no |
| walking_static | 0.3900 | 0.403 (0.374-0.411) | 0.0167 | 0.171 (0.109-0.222) | 100 % | no |
| walking_half | 0.4863 | lost, 0/5 valid (0.259-0.833) | 0.0759 | lost, 0/5 valid (0.038-0.350) | 20-84 % | no |
| sitting_static | 0.0087 | 0.0087 (0.0076-0.0092) | 0.0068 | 0.0059 (0.0057-0.0064) | 100 % | yes |
| sitting_half | 0.0208 | 0.0237 (0.0234-0.0250) | 0.0153 | 2/5 valid (0.083-0.110) | 87-92 % | no |

```
[demo] cells reproduced 1/5, DXSLAM below ORB-SLAM2 in 1/3 walking sequences
[demo] RESULT: FAIL
```

By the criterion this is `partial`: one cell and one ordering hold. On `walking_static` the ranges of the two systems
do not overlap. On `sitting_half` DXSLAM is worse than ORB-SLAM2, against the paper. The keyframe ATE does not change
any of this (walking_static 0.093-0.184 m).

Diagnostic with issue 27's one-line change (behaviour changed, not the released code): the error falls but tracking
is still lost. walking_static 0.046 m (0.022-0.055, 5 runs, 100 % tracked); sitting_static 0.0068 m; sitting_half
0.013-0.019 m with 76-86 % tracked; walking_half 0.073-0.124 m with 22-82 %; walking_xyz 12-20 % tracked. The
one-hour limit cut this batch: 4 complete runs on walking_xyz, walking_half and sitting_half. So the 1 pixel window
explains a part of the error, not the loss of tracking, whose cause was not found.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ivipsourcecode__dxslam.git
cd ivipsourcecode__dxslam
docker build -t osrr/ivipsourcecode__dxslam:demo .
bash docker/fetch_data.sh <data>
docker run --rm --init --cpus=2 --memory=6g --user "$(id -u)" -e NVIDIA_VISIBLE_DEVICES=void \
    -v <data>:/data osrr/ivipsourcecode__dxslam:demo
```

About one hour for the features and 90 minutes for the 50 runs. For a short check add
`-e SEQS=sitting_static -e REPS=1` (about 12 minutes; the final line then says FAIL because the other cells are empty).

## Limitations / notes

- Not tested: Figs. 2 to 5 and Table I (OpenLORIS-Scene needs a request form; City Center and New College were not
  tried), Table III (runtime, OpenVINO on an Intel NUC), and the DS-SLAM column.
- The paper gives no number of runs, ATE variant, handling of lost frames, or HF-Net settings for Table II. The
  released `getFeature.py` was used as it is (NMS radius 4, up to 1000 keypoints, of which `rgbd_tum` reads 550); the
  paper mentions radius 1 for its timing test. Other settings: see "Second computer".
- The code changed after the paper (April 2021: matcher, frame handling). The August 2020 version: see "Second computer".
- The 90 % rule also fails ORB-SLAM2 on walking_half (57-85 % tracked), so the ordering there is undecided.
- `docker/fetch_data.sh` was checked with a stub in place of the network; the real downloads used the same URLs from a
  scratch script.
- `docker/build_variant.sh` was written after the image was built and was run from a mounted folder.

## Reviewer note (2026-12-28)

Errors of all 50 counted runs and of the diagnostic builds were recomputed from the trajectories with separate code and
agree. A mix-up between images and features was excluded: `rgbd_tum` reads the features by the timestamp of each image,
not by position in the list. Even without the 90 % rule only `sitting_static` would meet its limit among the sequences
tracked by the released code to 87 % or more. `docker/build_variant.sh` is newer than the image that was tested; the
counted results do not use it.

## Second computer (2026-12-28)

The systems of the demo and seven variants were run on a second, shared computer (2 CPU cores, load 3 to
20, 36 at the end of the last run). The variants, the number of runs and the decision rules were written before the first
run. All 128 runs of the table (107 planned, 21 later) ended with exit code 0, none was repeated or left out. The ATE of all trajectories was computed with two separate programs, with the same values.

Settings of the authors. `cedrusx/dxslam-1`, the fork of a co-author of the paper, has scripts for TUM of April 2021:
`TUM3.yaml` has the same values as ORB-SLAM2's file, `getFeature.py` and the C++ code are unchanged, and `run_tum.sh` uses
`evo_ape tum ... -a` on `CameraTrajectory.txt`. So settings, features and error are the ones used here, but that way of
evaluating does not look at the number of tracked frames.

E1 = criterion.txt (a run below 90 % of the frames is a failure), E2 = as the co-author's script (tracked frames only).
Median ATE in m, tracked frames of all runs in brackets. `inf` = most runs lost tracking.

| Variant | Runs | walking_xyz (paper 0.3088) | walking_static (paper 0.0167) | walking_half (paper 0.0759) | sitting_static (paper 0.0068) | sitting_half (paper 0.0153) | Cells E1 / E2 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| head | 5 | inf / 0.263 [24-27 %] | 0.155 / 0.155 [100 %] | inf / 0.271 [22-88 %] | 0.0063 / 0.0063 [100 %] | inf / 0.103 [84-90 %] | 1/5, 2/5 |
| aug2020 | 5 | inf / 0.256 [23-28 %] | 0.148 / 0.148 [100 %] | inf / 0.366 [23-87 %] | 0.0061 / 0.0061 [100 %] | inf / 0.096 [84-91 %] | 1/5, 2/5 |
| head, NMS 1 | 3 | inf / 0.253 [24-31 %] | 0.134 / 0.134 [95-100 %] | inf / 0.341 [21-84 %] | 0.0061 / 0.0061 [100 %] | inf / 0.098 [45-91 %] | 1/5, 2/5 |
| aug2020, NMS 1 | 3 | inf / 0.270 [26-31 %] | 0.125 / 0.125 [100 %] | inf / 0.364 [69-75 %] | 0.0061 / 0.0061 [100 %] | inf / 0.102 [47-95 %] | 1/5, 2/5 |
| ORB-SLAM2 | 3 | 0.814 / 0.801 [80-100 %] | 0.381 / 0.352 [86-100 %] | 0.548 / 0.318 [88-100 %] | 0.0085 / 0.0085 [100 %] | 0.025 / 0.025 [100 %] | - |
| 1000 keypoints | 3 | inf / 0.239 [39-100 %] | 0.442 / 0.442 [100 %] | - | - | - | 0/2, 1/2 |
| issue 27 | 3 | inf / 0.088 [16-22 %] | 0.052 / 0.052 [100 %] | inf / 0.061 [34-80 %] | 0.0070 / 0.0070 [100 %] | inf / 0.017 [75-84 %] | 1/5, 4/5 |
| slow | 3 | inf / 0.447 [52-56 %] | 0.092 / 0.092 [100 %] | - | - | - | 0/2, 1/2 |
| issue 27 + slow | 3 | inf / 0.059 [19-28 %] | 0.0085 / 0.0085 [100 %] | - | - | - | 1/2, 2/2 |

- head = da22f51 as released; aug2020 = d2ff744 (14 August 2020); NMS 1 = features with `nms_radius` 1 (the 3 iterations
  fixed in the released network graph were kept; the paper used 1 for its timing test).
- Not released code: 1000 keypoints = 1000 instead of 550 read by `rgbd_tum`; issue 27 = `1.2*r` instead of 1 pixel in
  `Matcher.cc`; slow = 200 ms instead of 20 ms of sleep after each frame, which gives the mapping thread more time.
- Planned: the first five rows, and walking_xyz and walking_static of "1000 keypoints" and "issue 27". Exploratory,
  decided after seeing these results: the other three sequences of "issue 27", and "issue 27 + slow". "slow" was planned
  before the first run, but was started after the time limit of the plan. All later runs had the same rules.

What this shows:
- The released code behaves as on the first computer, 1/5 cells. The August 2020 code and NMS radius 1 do not change it.
- Neither keyframes instead of all frames nor the best run instead of the median gives the paper's values with the
  released code (at most 3/5 cells, and then from runs with a quarter to a half of the frames).
- With the window of issue 27 **and** more time for the mapping thread, walking_static has 0.0085 m (0.0084-0.0087, 3 of 3
  runs, all frames tracked; paper 0.0167 m). Each change alone gives 0.052 and 0.092 m. So the value of the paper can be
  reached with this code after a one-line change, and the limit of 2 cores is a part of the difference seen here.
  walking_xyz is still lost with both changes (19-28 %). The other three sequences were not run with both.
- With the window of issue 27 and tracked frames only, 4/5 cells are within the limits, and three of them are close to the
  paper. Three of the four come from runs that lost tracking, so this is not a reproduction.
- In all 16 runs of head and aug2020, tracking on walking_xyz is lost for the first time at frame 165-167 or 205-207 of
  827, and later only short pieces are recovered. ORB-SLAM2 with the same images keeps tracking there in 2 of 3 runs.
- More time for the mapping thread helps (walking_xyz: 52-56 % of the frames instead of 24-27 %), so the limit of 2 cores
  has an effect, but it does not prevent the loss.
- The mean and median tracking times that the user of issue 4 posted for walking_xyz in August 2020 (0.285 s and 0.369 s)
  are those of the runs here that lose tracking (0.287 s and 0.359 s), so that user probably had the same loss.

Features were computed for the associated images only, both NMS radii from one network pass; on 20 images of two sequences
they were identical to the files of `getFeature.py`. The walking sequences were already on the computer; their ground
truth files are identical to those on the TUM site.

## Test of this branch (2026-12-28)

From a fresh clone of the branch on the second computer: the image was built, `fetch_data.sh` downloaded the release and
sitting_static, and the demo ran with `SEQS="sitting_static walking_static" REPS=1`:

| Sequence | ORB-SLAM2 | DXSLAM | Limit | |
| --- | --- | --- | --- | --- |
| sitting_static | 0.0087 | 0.0059 | 0.0168 | ok |
| walking_static | 0.391 | 0.170 | 0.0267 | not reproduced |

It ends with `RESULT: FAIL` (1/5 cells, three sequences not run). Then two variants were built with
`build_variant.sh` and run once on walking_static: aug2020 0.201 m, r27slow 0.0081 m (all frames tracked in both; the
host was more loaded than before, about 24).
After the test only this log was changed.

Changes to the files since the first computer: `evaluate.py` also prints the median without the 90 % rule and one line per
criterion (limits unchanged), `fetch_data.sh` accepts `SEQS`, and `build_variant.sh` has the variants `aug2020`, `slow`
and `r27slow`.
