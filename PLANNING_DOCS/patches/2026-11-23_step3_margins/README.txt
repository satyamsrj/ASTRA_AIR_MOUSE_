Step 3 (hand-off doc "stop wall strikes and jerky motion", user approved 23 Nov): narrower guard zones.
mission_config.yaml nidar.guard.clearance: hard_m 0.40->0.31, slow_m 0.85->0.38, rear_cap_mps 0.25->0.08
  (0.08 needed: the rear cap's virtual sector sits at hard_m + cap/gain and must be inside slow_m,
   i.e. cap < gain*(slow-hard) = 0.084; at 0.25 a blind backward approach was not capped at all).
algorithm.xml: astar/escape_min_clearance 0.32->0.33, escape_max_clearance 0.35->0.37.
Generated: flight_envelope_guard.yaml, flight_envelope_guard_f450_mid360.yaml (apply_mission_config.py).
Unit tests: 24 guard tests fail by design (they assert the old 0.40/0.85 geometry); closed-loop minimum
distances 0.31-0.37 m, unseen 0.10 m/s drift case 0.27 m.
Rollback: git apply -R -p1 PLANNING_DOCS/patches/2026-11-23_step3_margins/step3.patch
          then python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py
