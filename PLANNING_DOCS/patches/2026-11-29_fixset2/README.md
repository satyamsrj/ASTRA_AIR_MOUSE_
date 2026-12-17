# fixset2_20261129: three RETURN-leg fixes (staged, NOT applied; repo untouched)
1_held_corner, 2_stuck_displacement, 3_timeout_policy: `patch -p1 < X/patch.diff` from the repo root, in that order (each also applies alone to the f1783e06 tree; 3 applies with fuzz 1 after 2). Rollback: `patch -R -p1` in reverse order.
`./run_tests.sh 1` rebuilds a scratch mirror (symlinks + real copies of nidar_mission_bt and nidar_config), applies the three patches and runs both suites; `./run_tests.sh 0` is the unpatched baseline (332 / 90).
Hard constraints kept: no clearance/inflation/inset/guard distance lowered (min_clear_m stays 0.45, generator rejects less), no FC/PX4 params, clock_limit_s unchanged.
