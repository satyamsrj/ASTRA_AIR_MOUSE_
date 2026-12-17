# Fix E: persist the BT notes in the run bundle

## What
* `tools/flightlog/pack.py`: new `--mission-log` (default `schema.MISSION_LOG` = `/tmp/mission.log`). It is
  copied to `<run>/raw/mission.log.gz` when it was written since the run started (same staleness rule as the
  detector log, `det_log_belongs`), with a printed summary (`summarise_mission_log`: lines, [BT] notes, [EDM] phase
  transitions, WARN / ERROR counts, counts of key notes DWELL / CAMERA SWEEP / STUCK / ESCAPE / revive / return).
  `--no-raw` still skips it. Docstring + `tools/flightlog/README.md` updated.
* `tools/flightlog/schema.py`: `MISSION_LOG` constant with the provenance comment.
* `tools/flightlog/test_pack_missionlog.py` (6 tests: schema default, summary incl. ANSI + non-UTF8 bytes, .gz,
  staleness, `main()` copies into raw/, stale log not copied), modelled on `test_pack_detlog.py`.

## Path verification
`mission_bt_node.py` has NO log file: it emits every note with `rospy.loginfo("[BT] %s", text)` (L518-520) and
`[EDM] State Transition` lines (L522+), which go to the stdout of the launch that starts it.
`catkin_ws/src/nidar_bringup/scripts/test_takeoff.sh` L322 runs
`roslaunch nidar_bringup mission_only.launch ... > /tmp/mission.log 2>&1 &` (and tails it at L355). The current
`/tmp/mission.log` (Nov 28 23:56) holds 53 "[BT]" lines. The file is overwritten at every launch, so without this
copy the notes of earlier runs are lost (fuel.log / fast_lio.log needed the same fix).

## Why (evidence)
The RCA of batch10 run 5 had to be reconstructed from fuel.log and the .ulg: "BT DWELL 2 at 876.56 ended
exploration" (NOTES.md) is a BT note that is in none of the bundles (`coverage_return_rca/b10/*/raw/` holds only
fuel.log.gz, fast_lio.log.gz, survivor_detector.jsonl.gz, *.ulg). Fixes B, C, F add more BT notes whose only record is this file.

## Risk
Low: pure Python, additive, no ROS. The file can be several MB on a long run (gzip ~10x); copy is skipped if the
file is missing or older than the run. The launch stdout also holds other nodes' lines and ANSI codes (kept raw).

## Rollback
`patch -R -p1 < patch.diff` (delete `test_pack_missionlog.py`), or copy `orig/` back. Already-packed bundles are unaffected.
