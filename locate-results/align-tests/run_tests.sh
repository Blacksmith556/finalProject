#!/bin/bash
# Tests of tools/align_traj.py + locate_cups.py --poses on synthetic SLAM-style trajectories.
# Run from the repo root inside the kinova_scan_paths:jazzy image, e.g.:
#   docker run --rm -u $(id -u):$(id -g) -v "$PWD":/repo -w /repo kinova_scan_paths:jazzy \
#       bash locate-results/align-tests/run_tests.sh
set -u
T=locate-results/align-tests
TOOLS=kinova_scan_paths/tools
mkdir -p $T/traj

run() {  # name scan extra-args...: locate cups and keep the console output
  local name=$1 scan=$2; shift 2
  python3 $TOOLS/locate_cups.py scan_data/$scan "$@" --out $T/$name/$scan > $T/$name/$scan.log 2>&1
}

for d in scan_data/*/; do
  s=$(basename $d)
  gt=$d/tum/groundtruth.txt
  mkdir -p $T/roundtrip $T/drift_anchor $T/drift_fit

  # 2. round trip: map frame + camera_link axes, no error. Aligning must give the ground truth back.
  python3 $T/make_synthetic.py $gt $T/traj/${s}_slam.txt
  python3 $TOOLS/align_traj.py $T/traj/${s}_slam.txt --ref $gt --frame ros-body \
      --out $T/traj/${s}_aligned.txt > $T/roundtrip/$s.align.log 2>&1
  run roundtrip $s --poses $T/traj/${s}_aligned.txt

  # 3. known drift (2 cm / -1 cm / 0.5 cm and 1 deg yaw by the end), anchored vs. fitted.
  python3 $T/make_synthetic.py $gt $T/traj/${s}_drift.txt --drift "0.02 -0.01 0.005 1.0"
  python3 $TOOLS/align_traj.py $T/traj/${s}_drift.txt --ref $gt --frame ros-body \
      --out $T/traj/${s}_drift_anchor.txt > $T/drift_anchor/$s.align.log 2>&1
  run drift_anchor $s --poses $T/traj/${s}_drift_anchor.txt
  python3 $TOOLS/align_traj.py $T/traj/${s}_drift.txt --ref $gt --frame ros-body --method fit \
      --out $T/traj/${s}_drift_fit.txt > $T/drift_fit/$s.align.log 2>&1
  run drift_fit $s --poses $T/traj/${s}_drift_fit.txt
done

s=P1_raster; gt=scan_data/$s/tum/groundtruth.txt
mkdir -p $T/keyframes_1hz $T/wrong_frame
# 4. keyframe-only poses (1 Hz, RTAB-Map's default detection rate): the coverage warning must fire.
python3 $T/make_synthetic.py $gt $T/traj/${s}_1hz.txt --rate 1
python3 $TOOLS/align_traj.py $T/traj/${s}_1hz.txt --ref $gt --frame ros-body \
    --out $T/traj/${s}_1hz_aligned.txt > $T/keyframes_1hz/$s.align.log 2>&1
run keyframes_1hz $s --poses $T/traj/${s}_1hz_aligned.txt
# 4b. the same 1 Hz poses with interpolation allowed across 1.1 s gaps.
mkdir -p $T/keyframes_1hz_gap1.1
run keyframes_1hz_gap1.1 $s --poses $T/traj/${s}_1hz_aligned.txt --max-pose-gap 1.1

# 4c. tracking lost for the middle 30% of the scan: the coverage warning must fire.
mkdir -p $T/tracking_lost
python3 $T/make_synthetic.py $gt $T/traj/${s}_lost.txt --drop "0.35 0.65"
python3 $TOOLS/align_traj.py $T/traj/${s}_lost.txt --ref $gt --frame ros-body \
    --out $T/traj/${s}_lost_aligned.txt > $T/tracking_lost/$s.align.log 2>&1
run tracking_lost $s --poses $T/traj/${s}_lost_aligned.txt

# 5. forgetting the camera_link -> optical correction (--frame left at optical).
python3 $TOOLS/align_traj.py $T/traj/${s}_slam.txt --ref $gt \
    --out $T/traj/${s}_wrong_frame.txt > $T/wrong_frame/$s.align.log 2>&1
run wrong_frame $s --poses $T/traj/${s}_wrong_frame.txt
echo done
