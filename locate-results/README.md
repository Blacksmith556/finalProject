# locate-results: cup localisation on the simulated scans

Results of `kinova_scan_paths/tools/locate_cups.py` on the five trajectories in `scan_data/`,
and tests of `kinova_scan_paths/tools/align_traj.py`, which prepares a SLAM trajectory
(e.g. RTAB-Map) for `locate_cups.py --poses`.

All runs were done in the project's Docker image (`kinova_scan_paths:jazzy`, see `docker/`),
with the repo mounted at `/repo`, run from the repo root:

```bash
docker run --rm -u $(id -u):$(id -g) -v "$PWD":/repo -w /repo kinova_scan_paths:jazzy bash -c \
  'for d in scan_data/*/; do python3 kinova_scan_paths/tools/locate_cups.py $d --out locate-results/$(basename $d); done'

# alignment tests (writes locate-results/align-tests/*)
docker run --rm -u $(id -u):$(id -g) -v "$PWD":/repo -w /repo kinova_scan_paths:jazzy \
  bash locate-results/align-tests/run_tests.sh
```

## Contents

| Path | What |
|---|---|
| `P1_raster/` … `P5_pan/` | baseline: default settings, ground-truth poses (`tum/groundtruth.txt`) |
| `<scan>/cups.json` | fused cup positions, table plane, error vs. the sim start positions |
| `<scan>/detections.csv` | every per-frame estimate (method side/top, points, fit RMS, inlier) |
| `<scan>/topdown.png` | per-frame estimates, fused position (solid) and truth (dashed), from above |
| `<scan>/debug/` | detections drawn on 8 frames |
| `align-tests/` | alignment tests: scripts, synthetic trajectories (`traj/`), one folder per case with `<scan>.align.log` (align_traj output), `<scan>.log` (locate_cups output) and the usual outputs |

## Method: how the cup locations are found

`locate_cups.py` doesn't detect cups in the 2D image and then guess where they are.
It turns every depth pixel into a 3D point in the robot's frame (`base_link`), finds
the table, keeps what sticks up from the table, labels it by colour, and then fits the
cup's known shape (a cylinder of radius 35 mm) to each blob. Each frame gives one estimate per
cup, and the estimates from all frames are combined at the end. The answer for each cup is
**the point where the cup's vertical axis meets the table**: the centre of its base.

The steps below follow the code in order. Values in `code font` are command-line options;
the number after each one is its default.

### Step 0: Inputs

| Input | Source | Used for |
|---|---|---|
| Camera intrinsics `fx, fy, cx, cy` | `tum/camera.yaml` | turning pixels into 3D rays |
| Depth scale (5000) | `tum/camera.yaml` (`depth_factor`) | 16-bit PNG value ÷ 5000 = metres |
| RGB/depth image pairs + time | `tum/associations.txt` | one entry per frame; the RGB timestamp is the frame time (`--stride` keeps every N-th) |
| Camera poses | `tum/groundtruth.txt` or `--poses` | pose of the camera **optical frame** (z forward, x right, y down) in `base_link`, TUM format `t x y z qx qy qz qw` |

**Pose at each frame.** Poses and images aren't recorded at the same instants, so the pose is
interpolated to the frame time: position linearly per axis, rotation with spherical linear
interpolation (slerp) of the quaternions. A frame gets no pose, and is skipped, if its time is
outside the trajectory, or if the two poses either side of it are more than `--max-pose-gap`
(0.1 s) apart. That second rule is for SLAM losing tracking: interpolating over a long gap
would invent a pose.

**From pixel to 3D point.** For pixel (u, v) with depth d metres (the distance along the optical
axis), the point in the camera frame is

    p_cam = d · ( (u − cx)/fx , (v − cy)/fy , 1 )

and in `base_link`, with camera rotation R and position c from the pose,

    p = R · p_cam + c

The per-pixel ray `((u − cx)/fx, (v − cy)/fy, 1)` is computed once and reused for every frame.
Only depths between `--min-depth` (0.10 m) and `--max-depth` (1.50 m) are used. Zero (no
return) and far-away background are ignored.

### Step 1: Find the table plane (once per scan)

Cups are defined as "things standing on the table", so the table has to be found first.

1. **Sample points.** Take about 40 frames spread evenly through the scan (every N/40-th frame).
   From each, pick 800 random valid depth pixels and convert them to `base_link`. That gives
   about 32 000 points from many viewpoints. The random generator has a fixed seed, so runs are
   repeatable.
2. **RANSAC.** 400 times: pick 3 random points, make the plane through them (normal
   n = (b − a) × (c − a), normalised), and count the points closer than `--plane-thresh`
   (5 mm) to it. Keep the plane with the most points. The table is the largest flat surface in
   view, so it wins. RANSAC is used because a plain least-squares fit would be pulled off by
   the cups, the backdrop and the floor.
3. **Refine.** Fit a plane exactly to the winning inliers. Its normal is the direction of least
   spread (smallest singular vector of the centred points), and it passes through their centroid.
   The plane is n · p + d = 0, with |n| = 1.
4. **Orientation.** Flip n if needed so it points up towards the cameras. Then
   **h(p) = n · p + d is the height of any point p above the table**, positive above it.

The script prints the normal, offset d and inlier fraction. With poses in `base_link` and the
table at z = 0, expect normal ≈ `[0 0 1]` and offset ≈ 0. All five scans gave that
(e.g. P1_raster: normal `[0 0 1]`, offset −0.2 mm, 74% of sampled points on the table). It's
a quick check of the poses: a wrong camera frame or a misaligned SLAM trajectory shows up here
first (see `align-tests/wrong_frame`).

The plane also gets two in-plane unit axes e1, e2 (both ⟂ n) and an origin o on the plane,
so any point can be written in 2D table coordinates q = ((p − o) · e1, (p − o) · e2): the
view from directly above.

### Step 2: Find cup-coloured blobs in each frame

For every frame that has a pose:

1. **Back-project** all valid depth pixels to `base_link` and compute each one's height h above
   the table.
2. **Height band.** Keep pixels with `--min-height` (12 mm) < h < `--cup-height` (100 mm) +
   `--height-margin` (30 mm). Below 12 mm is the table itself (with margin for depth noise), or
   the floor seen past the table edge (negative h). Above 130 mm is too high for a cup: backdrop,
   walls. What's left is mostly cups.
3. **Cut at depth jumps.** Any pixel whose depth differs from a horizontal or vertical neighbour
   by more than `--edge-jump` (2 cm) is removed, along with that neighbour. In the image, a cup
   can touch something behind it, like another cup or the backdrop. In depth there's a jump
   between them, and removing it splits them into separate pieces. A morphological opening
   (erode then dilate, one step) then removes thin strands and single-pixel specks.
4. **Connected regions.** Group the remaining pixels into connected regions (4-connected). Each
   region of at least `--min-pixels` (150) pixels is a candidate.
5. **Colour label.** For the region's RGB pixels:
   - A pixel is **clearly coloured** if its strongest channel beats its second-strongest by more
     than `--color-margin` (40 of 255). Grey, white and near-black pixels don't count.
   - There must be at least 75 clearly coloured pixels (half of `--min-pixels`).
   - Each clearly coloured pixel votes for its strongest channel: R → red cup, G → green,
     B → blue. The region gets that colour only if one channel has **≥ 70% of the votes**.
     Otherwise it's discarded (mixed colours: probably not a single cup).

   Voting is more robust than averaging colours: highlights and shading on a curved cup change
   brightness a lot, but rarely change which channel is strongest.
6. **One region per colour.** There's one cup of each colour. If two regions get the same colour
   (a cup split in two by something in front of it, or by the edge cut), they're merged.

The result per frame is, for each colour found, the cup's 3D points and their heights.

### Step 3: Estimate the cup's centre from one frame

The camera never sees the whole cup. From the side it sees about half of the outer wall (the
side facing it), and from above it sees the flat top. (In the sim the cups are solid
cylinders, `sim/worlds/scan_table.sdf.in`: no opening, no handle.) **The average of the visible
points is therefore not the centre**: it's shifted towards the camera by up to about 2/π × 35 mm
≈ 22 mm. Instead, the known shape is fitted.

1. **Flatten.** Express every point in 2D table coordinates q (the view from above). An upright
   cylinder's wall then becomes a circle.
2. **Size check.** If the points span more than 2 × `--cup-radius` + `--extent-margin`
   (2 × 35 + 40 = 110 mm) in either direction, it isn't one cup (two merged cups, or a strip of
   something else), so it's rejected.
3. **Split side wall / top.** Points within `--top-band` (12 mm) of the cup top (h ≥ 88 mm) are
   the top face. The rest are side wall.
4. **Side-wall circle fit (preferred).** If there are at least `--min-points` (80) side-wall
   points, find the centre x that minimises the sum over points of ρ(|qᵢ − x| − r), with the
   radius r **fixed** at 35 mm:
   - *Fixed radius:* only a half-circle arc is visible. A fit with a free radius on a short arc is
     poorly determined, while a known radius pins the centre down.
   - *Starting point:* the mean of the visible points, pushed half a radius **away from the
     camera** (the camera's position is also projected onto the table plane). The visible wall
     faces the camera, so the centre is behind it. Starting on the correct side keeps the solver
     from converging to the mirror-image solution (a circle curving the wrong way through the
     same arc).
   - *Robust loss* (soft-L1, scale 4 mm): points far off the circle, such as stray edge pixels
     or a bit of the table, count less than with plain least squares.
   - At most 3000 points are used (a fixed random subset) to keep it fast.
   - The fit is rejected if the RMS distance of the points from the fitted circle is above
     `--max-fit-rms` (6 mm). That means the points don't look like a cylinder of that radius.
5. **Top-face fallback.** If there's too little side wall (camera looking almost straight down),
   use the centroid of the top points, but only if there are at least 80 and they span more than
   1.7 r (≈ 60 mm) in both directions. A cut-off disk (cup at the image edge) has a biased
   centroid, so it isn't used.
6. **Otherwise** no estimate is made from this frame.
7. **Back to 3D.** The 2D centre is mapped back onto the table plane: o + x₁ e1 + x₂ e2. So the
   estimate is the axis-meets-table point. Its z is the table height (≈ 0 in `base_link`), not
   the cup's middle.
8. **Region of interest.** The estimate is kept only if it lies inside `--roi`
   (x 0.10–0.75 m, y −0.40–0.40 m in `base_link`), the part of the table where cups can be.

Each estimate keeps its method (side/top), number of points, fit RMS, and the visible cup height
(98th percentile of h). These are all in `detections.csv`.

### Step 4: Combine the estimates from all frames

Each cup now has one estimate from every frame it was found in: 34 to 588 frames in these
scans. They're combined in three steps:

1. **Median** of all estimates (per axis). This is robust to a minority of bad frames.
2. **Gate.** Drop estimates more than `--gate` (3 cm) from the median (3D distance). They're
   marked `inlier=False` in `detections.csv` and shown as × in `topdown.png`.
3. **Weighted mean** of the rest, weighted by √(number of points). Frames where the cup is close
   or well seen have more points and less noise, so they count more. The square root stops a
   few close-up frames from dominating.

The output also gives the spread (standard deviation of the kept estimates), the number of
frames used and rejected, the median visible height, and the error against the known start
positions of the cups in the sim world (xy and 3D).

With `--require-all`, only frames in which all three cups were found are used.

### What it looked like on these scans

| Trajectory | Estimates (r/g/b) | Side-wall fits | Top-face | Median fit RMS | Median points per estimate |
|---|---|---|---|---|---|
| P1_raster | 402 / 410 / 284 | 1025 | 71 | 0.06 mm | 8 300–9 600 |
| P2_arc    | 478 / 451 / 175 | 1102 | 2 | 0.06 mm | 10 100–12 000 |
| P3_dome   | 588 / 559 / 252 | 1356 | 43 | 0.07 mm | 11 300–18 800 |
| P4_sweep  | 273 / 311 / 179 | 760 | 3 | 0.07 mm | 6 400–13 100 |
| P5_pan    | 250 / 255 / 34 | 539 | 0 | 0.06 mm | 2 100–8 500 |

- The side-wall fit does almost all the work. Top-face estimates are mostly from the scans with
  views from above (P1_raster 71, P3_dome 43; 2–3 in P2_arc and P4_sweep, none in P5_pan).
- The fit RMS of about 0.06 mm is because simulated depth has no noise. A real D435i has
  millimetre-level noise at these ranges. The 6 mm rejection threshold leaves room for that,
  but it hasn't been tested on real data.
- The median visible cup height is 100 mm for every cup, except **blue in P5_pan: 64 mm and only
  about 2 100 points**. In the few frames that see it, only the lower part of that cup is visible.
  That fits with it being found in only 34 frames, and with it having the largest error (0.8 mm).
- No estimate in any scan was dropped by the 3 cm gate.

### Assumptions and limits

- **Upright, cylindrical cups of known size** (radius 35 mm, height 100 mm, matching
  `objects` in `config/scan_setup.yaml`; the script's defaults are `--cup-radius 0.035`,
  `--cup-height 0.10`). Real cups are open and often tapered or have handles: tapered cups
  need the radius set to the visible wall's average, or a cone fit. Tipped-over cups fail the height band and the circle fit.
- **One cup per colour, strongly coloured.** The colour thresholds depend on lighting. Real
  images may need `--color-margin` lowered. A same-coloured object near the table would be merged
  into the cup and likely fail the size check.
- **The table is the largest plane in view**, and is flat to within about 5 mm.
- **The poses are correct.** Every 3D point goes through the camera pose, so pose error moves
  the points directly: a 1° orientation error at 0.5 m range moves points by about 9 mm. With
  ground-truth poses this error is zero, which is why the baseline errors are below 1 mm. With
  SLAM poses it's the main error source (see the drift tests below).
- **Positions are in the frame of the poses.** `--roi` and the truth comparison only make sense
  in `base_link`.

## Baseline results (ground-truth poses)

| Trajectory | Frames | All 3 cups | Red err | Green err | Blue err | Blue frames |
|---|---|---|---|---|---|---|
| P1_raster | 615 | 218 | 0.3 mm | 0.4 mm | 0.4 mm | 284 |
| P2_arc    | 622 | 136 | 0.4 mm | 0.4 mm | 0.4 mm | 175 |
| P3_dome   | 731 | 214 | 0.3 mm | 0.2 mm | 0.4 mm | 252 |
| P4_sweep  | 492 |  62 | 0.1 mm | 0.1 mm | 0.4 mm | 179 |
| P5_pan    | 392 |  33 | 0.6 mm | 0.5 mm | 0.8 mm |  34 |

Errors are in xy. No estimates were rejected by the 3 cm gate in any run. These are a best case:
the poses are exact (simulation, forward kinematics of the measured joint angles), so what is
left is segmentation and circle-fit error. P5_pan sees the blue cup least.

**Ground truth here is not a SLAM prediction.** `scan_executor.py` logs the camera pose from the
arm's reported joint angles (forward kinematics + camera mount) into `*_camera_gt.tum`;
`bag_to_tum.py` copies it to `tum/groundtruth.txt` and interpolates it to the frame times in
`tum/groundtruth_frames.txt`. Running `--poses` with any of these repeats the baseline.

## Changes for SLAM (RTAB-Map) integration

### New: `tools/align_traj.py`

A SLAM trajectory is in the SLAM map frame (origin at the first camera pose) and often for a
frame other than the optical frame (z forward, x right, y down). `align_traj.py` fixes both and
writes a TUM file for `locate_cups.py --poses`:

- frame: `--frame optical` (default), `--frame ros-body` (camera_link: x forward, y left, z up,
  same origin), or `--extrinsic "x y z qx qy qz qw"` (pose of the optical frame in the reported frame).
- alignment to `base_link`:
  - `--method anchor` (default): `T_base_map = T_ref(t0) · T_slam(t0)⁻¹` at the first SLAM pose
    (or `--anchor-time`). Uses only the start pose, which the arm gives on the real robot, so
    later drift shows up in the cup positions. **Use this for cup results.**
  - `--method fit`: rigid Umeyama fit to the whole reference. Uses all of the ground truth, so
    it hides part of the SLAM error: **evaluation only.**
- `--time-offset` if SLAM re-stamped the frames.
- prints `T_base_map`, pose spacing, error vs. the reference, and a warning if > 5% of the time
  is in pose gaps > 0.1 s.

```bash
python3 kinova_scan_paths/tools/align_traj.py rtabmap_poses.txt \
    --ref scan_data/P1_raster/tum/groundtruth.txt --frame ros-body \
    --out scan_data/P1_raster/slam_base_link.txt
python3 kinova_scan_paths/tools/locate_cups.py scan_data/P1_raster \
    --poses scan_data/P1_raster/slam_base_link.txt --out locate-results/P1_raster_slam
```

### Changed: `tools/locate_cups.py` (messages only)

- Warning on stderr if more than 5% of frames have no pose (with frame/pose time ranges and
  pose spacing). Before, this showed only as a lower frame count.
- The "no frames with both depth and a pose" error now also gives the time ranges and pose spacing.
- Docstring and `--poses` help point to `align_traj.py` (the old docstring referred to a README
  section on cups that did not exist).

### Compatibility

No arguments, defaults, algorithm or output files changed; the new messages are only printed
when poses are missing. Verified: rerunning all five scans with the modified script gives
byte-identical `cups.json`, `detections.csv`, `topdown.png` and `debug/*.png`, and identical
console output (no warning fires on ground truth).

## Alignment tests (`align-tests/`)

Synthetic "RTAB-Map-like" trajectories are made from the ground truth by `make_synthetic.py`:
poses moved into a map frame at the first camera pose and reported as camera_link
(x forward, z up) instead of the optical frame. Options add a known drift, thin to keyframes,
or remove a stretch (tracking lost). They test the plumbing, not RTAB-Map's accuracy.

**1. Round trip** (`roundtrip/`, all 5 scans): synthetic, no error → `align_traj --frame ros-body`.
Trajectory error after alignment 0.0 mm / 0.00°; table plane, frame counts and cup errors equal to
the baseline; per-frame positions within 0.01 mm (6-decimal rounding in the TUM files).

**2. Known drift** (`drift_anchor/`, `drift_fit/`, all 5 scans): drift growing linearly to
(2, −1, 0.5) cm and 1° yaw by the end of the scan.

| Trajectory | Anchor: traj RMSE | Anchor: cup err (r/g/b) | Fit: traj RMSE | Fit: cup err (r/g/b) |
|---|---|---|---|---|
| P1_raster | 12.0 mm | 5.4 / 6.3 / 6.8 mm | 6.1 mm | 3.3 / 2.1 / 2.2 mm |
| P2_arc    | 11.5 mm | 5.0 / 5.0 / 4.9 mm | 4.9 mm | 4.5 / 1.7 / 2.6 mm |
| P3_dome   | 11.7 mm | 5.3 / 5.3 / 5.2 mm | 5.9 mm | 2.5 / 0.8 / 2.0 mm |
| P4_sweep  | 12.7 mm | 6.0 / 4.4 / 3.5 mm | 5.4 mm | 12.9 / 11.0 / 15.0 mm |
| P5_pan    | 12.8 mm | 6.4 / 5.9 / 7.5 mm | 6.5 mm | 3.0 / 4.0 / 3.6 mm |

- With the anchor, about 23 mm of drift at the end of the scan becomes 4–8 mm of cup error,
  because the cups are averaged over frames from the whole scan. The table offset moves by
  5–12 mm and the normal tilts by up to about 1°: the plane check shows the drift.
- `fit` usually looks better, but it used the ground truth to get there. On P4_sweep it is
  worse (11–15 mm): a position-only fit can still leave the orientation off (2.5° mean rotation
  error), and a tilted camera puts the cups in the wrong place. So low trajectory error after a
  fit does not guarantee good cup positions.

**3. Pose coverage** (P1_raster):
- `keyframes_1hz/`: 1 Hz poses (RTAB-Map's default `Rtabmap/DetectionRate`). `align_traj`
  warns (100% of the time in gaps); `locate_cups` stops: no frame is within 0.1 s of a pose.
  The error message now shows the 1.0 s pose spacing.
- `keyframes_1hz_gap1.1/`: the same with `--max-pose-gap 1.1`. Works, 606/615 frames, cup error
  1.0–1.3 mm and the per-frame spread 5–15× the baseline (std up to 4 mm), from interpolating
  across 1 s while the arm moves.
  Exact poses only at keyframes are not enough: get a pose for every frame.
- `tracking_lost/`: no poses for the middle 30% of the scan. Both tools warn
  (`185 of 615 frames have no pose and were skipped`); remaining frames still give 0.4–0.5 mm.

**4. Wrong camera frame** (`wrong_frame/`, P1_raster): camera_link poses passed as if optical.
Table normal `[0 1 0]` instead of `[0 0 1]`, offset 0.55 m, only 7% inliers, no cup found.
Check the printed normal first when a SLAM run gives nothing.

## Checklist for the RTAB-Map output

1. **Frame:** which frame do the exported poses describe (optical, camera_link, base)? Choose
   `--frame` / `--extrinsic` to match; after alignment the table normal must be ≈ `[0 0 1]`.
2. **Every frame:** `Rtabmap/DetectionRate 0`, `RGBD/LinearUpdate 0`, `RGBD/AngularUpdate 0`, or
   export odometry for every frame corrected by the optimised graph.
3. **Timestamps:** the original image stamps (sim time, as in `associations.txt`); otherwise `--time-offset`.
4. **Optimised graph:** export after loop closure, not live odometry.
5. **Depth scale:** the `tum/` depth PNGs are ×5000 (TUM). Read as millimetres (×1000) they make
   the map 5× too big. Real robot bags are already in mm.
6. **Real robot:** run `locate_cups.py` with `--truth none` (or a JSON of measured positions);
   the default `sim` truth is the simulated table.
