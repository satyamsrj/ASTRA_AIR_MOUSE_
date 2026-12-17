# Fix A: target_height_m 0.65 -> 0.46 (sim-only)

## What
`target_height_m` 0.65 -> 0.46 in `catkin_ws/src/nidar_perception/launch/detector.launch` (L80) and
`catkin_ws/src/nidar_config/config/mission_config.yaml` (`nidar.detection.target_height_m`, ~L1273).
Both comments now say: sim-only compensation for the world->map z-origin offset, not the dummy's
centre height, must be re-measured on hardware. New test
`catkin_ws/src/nidar_perception/test/test_target_height_consistency.py` (3 tests: launch value, yaml==launch,
comment present).

## Why (evidence)
batch10_refit (`/home/developer/nidar_analysis/batch10_refit/fit2_out.txt`, n=867 associated detections,
5 runs): the height that makes the bbox-centre ray hit the true survivor plane in the *gt* world frame
is 0.679 (range-match) / 0.680 (closest-approach), IQR width 0.036; the map-frame camera z sits ~0.21 m
low in the sim (z-origin offset), so the plane the detector must aim at in the map frame is
0.65 - 0.21 ~= 0.46. The user brief fixes the value at 0.46. NOTE: fit2_out.txt alone does not
contain a direct "0.46" optimum (it tabulates gt-pose geotag error vs H: 0.679 -> median 0.153 m,
0.45 -> 0.572 m in the *gt* frame); the 0.46 rests on the 0.21 m z-offset measurement, so verify the
offset in the first batch after applying (compare logged geotag error vs gt).

## Risk
Wrong on hardware: the offset is a sim artefact (Gazebo world z vs FAST-LIO map z origin). If copied to
the real drone it biases geotags by roughly (0.21 m) / tan(depression) of ground range. It must be
re-measured on hardware (dummy centre height + real map origin). Detector param `~target_height_m`
default in survivor_detector.py (0.35) is untouched.

## Rollback
`patch -R -p1 < patch.diff` from the repo root, or copy `orig/` files back over the repo.
