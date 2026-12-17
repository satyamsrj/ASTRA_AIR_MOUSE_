#ifndef _EXPL_DATA_H_
#define _EXPL_DATA_H_

#include <active_perception/retire_policy.h>
#include <Eigen/Eigen>
#include <vector>
#include <deque>
#include <bspline/Bspline.h>

using std::vector;
using Eigen::Vector3d;

namespace fast_planner {
struct FSMData {
  // FSM data
  bool trigger_, have_odom_, static_state_;
  vector<string> state_str_;

  Eigen::Vector3d odom_pos_, odom_vel_;  // odometry state
  Eigen::Quaterniond odom_orient_;
  double odom_yaw_;

  Eigen::Vector3d start_pt_, start_vel_, start_acc_, start_yaw_;  // start state
  vector<Eigen::Vector3d> start_poss;
  bspline::Bspline newest_traj_;
};

struct FSMParam {
  double replan_thresh1_;
  double replan_thresh2_;
  double replan_thresh3_;
  double replan_time_;  // second
  // 2026-11-17 smooth A: skip redundant "cluster covered" / "periodic" replans (see
  // FastExplorationFSM::canSkipReplan). 134 of 209 replans on 2026-11-16 kept the same target.
  bool skip_redundant_replan_;
  double skip_min_time_left_;  // [s] current trajectory must have at least this much left
  double skip_max_age_;        // [s] never skip once the trajectory is this old
  double skip_target_tol_;     // [m] a covered frontier with a viewpoint this close to the
                               // committed target counts as the target's frontier
};

struct ExplorationData {
  vector<vector<Vector3d>> frontiers_;
  vector<vector<Vector3d>> dead_frontiers_;
  vector<pair<Vector3d, Vector3d>> frontier_boxes_;
  vector<Vector3d> points_;
  vector<Vector3d> averages_;
  vector<Vector3d> views_;
  vector<double> yaws_;
  vector<Vector3d> global_tour_;

  vector<int> refined_ids_;
  vector<vector<Vector3d>> n_points_;
  vector<Vector3d> unrefined_points_;
  vector<Vector3d> refined_points_;
  vector<Vector3d> refined_views_;  // points + dir(yaw)
  vector<Vector3d> refined_views1_, refined_views2_;
  vector<Vector3d> refined_tour_;

  Vector3d next_goal_;
  vector<Vector3d> path_next_goal_;

  // Target hysteresis state. planExploreMotion() is re-entered on every replan
  // (~0.2-1.5 s) and upstream recomputes the next viewpoint from scratch with no
  // memory of what it picked last time, so near-tied frontiers make the commanded
  // target flip continuously. These carry the previous choice across replans so it
  // can be defended against a merely-marginal challenger. See
  // PLANNING_DOCS/fuel_repeat_scan_root_cause_2026-09-04.md Sec 6.3.
  Vector3d last_next_pos_;
  double last_next_yaw_ = 0.0;
  bool has_last_target_ = false;
  // Consecutive "No path to next viewpoint" failures against the CURRENTLY held target. A
  // single failure is not evidence the target is bad -- the map is still filling in and A*
  // can miss on one cycle and succeed on the next -- so the hold is only dropped after a run
  // of them. See the no-path branch in planExploreMotion().
  int target_fail_streak_ = 0;
  // When the CURRENT run of consecutive A* failures began. Retirement needs a run of failures
  // that is long in TIME as well as in count: replanning spins at tens of hertz, so a count
  // alone is satisfied in milliseconds by a vehicle that cannot fly at all, which is not
  // evidence about any frontier. See target_fail_min_seconds_.
  ros::Time target_fail_streak_start_;
  // 2026-11-29: consecutive kinodynamic-search failures against ONE target. target_fail_streak_
  // cannot count them: A* succeeds every cycle (resetting that streak) and only then does the
  // kino search fail, so the streak never passed 1 (batch10: "streak 1" in all 80 logged kino
  // failures, 197-241 "Shot in first search loop" per run). Reset by a kino success, a retirement
  // or a different target.
  KinoFailCounter kino_fail_;

  // Progress watchdog for a held target. target_fail_streak_ counts only PLANNING failures, so
  // it is structurally blind to the deadlock where A* keeps returning paths but the vehicle
  // never actually closes on the viewpoint -- so the frontier is never observed, never cleared,
  // and never retired. Measured 20260907_213348: 861 successful plans and 3 failure-streaks
  // across a 755 s stall in which coverage moved 0.1 m2, the vehicle flew 485 m for 14.6 m of
  // net displacement, and "cluster covered" fired 57 times before the stall and exactly 0 after.
  // Reproduced 20260908_090811. These track the closest approach achieved to the held target
  // and when that best distance last improved.
  ros::Time target_progress_time_;
  // Global exploration-progress clock, reset only when a frontier cluster is actually covered.
  // The per-target timer above is defeated by target thrashing: measured 20260908_091850, the
  // planner alternated between viewpoints 3.8-5.5 m apart, so every switch exceeded
  // target_match_dist_ and reset the per-target clock while coverage sat at 114.7 m2 for 90 s.
  // Progress, not target identity, is the thing worth timing.
  ros::Time last_progress_time_;
  // Motion gate on that clock (2026-12-03): last time the vehicle was seen making progress, and
  // the reference (position, distance, target) progress is measured against.
  ros::Time stall_motion_time_;
  Vector3d stall_ref_pos_ = Vector3d::Zero();
  Vector3d stall_ref_target_ = Vector3d::Zero();
  double stall_ref_dist_ = 1e9;
  bool stall_ref_valid_ = false;
  // Net-displacement anchor (review 3 Dec): 'moved' means a new maximum distance from the anchor,
  // so flying back and forth between nearby viewpoints does not count as progress.
  Vector3d stall_anchor_pos_ = Vector3d::Zero();
  double stall_max_disp_ = 0.0;
  ros::Time stall_anchor_stamp_;
  // Previous target and its best distance: switching back to it gives no fresh 'closing' credit.
  Vector3d stall_prev_target_ = Vector3d::Zero();
  double stall_prev_dist_ = 1e9;
  bool stall_prev_valid_ = false;
  double target_best_dist_ = 1e9;

  // Vehicle-stuck state (2026-10-22, run 20261022_093342). The retirement rules above read a run
  // of A* failures as "this frontier is unreachable". That is false when the failures come
  // from the vehicle's own position -- standing in the inflated band, or boxed in so that it
  // cannot plan anywhere: run 20261022_093342 retired 20 frontiers that way and FUEL reported
  // the mission finished at 63%. While stuck_ is set nothing is retired; clusters retired since
  // shortly before it was set are revived once a plan succeeds again; and /exploration/stuck
  // tells the mission tree to back the vehicle out along its breadcrumbs.
  bool stuck_ = false;
  ros::Time stuck_since_;
  // Mobility probe cache: can A* reach a point on the vehicle's own recent trail?
  bool mobile_ = true;
  ros::Time mobility_checked_;
  // Times of recent FRESH probe failures. One failure is not evidence: recording runs on
  // 2026-10-22 logged single failed probes that the very next plan contradicted within
  // milliseconds (the trail point had become boxed in by a newly mapped wall). Two within
  // stuck_probe_window_ are. Counted over a window, not in a row: in trial run 20261022_174732
  // the vehicle was trapped for 85 s, but every second probe succeeded, so a run of two in a row
  // never formed and frontiers were retired throughout.
  std::deque<ros::Time> probe_fails_;
  // Recent positions, one per trail_step of travel; the probe target is taken from here.
  std::deque<Vector3d> trail_;

  // viewpoint planning
  // vector<Vector4d> views_;
  vector<Vector3d> views_vis1_, views_vis2_;
  vector<Vector3d> centers_, scales_;
};

struct ExplorationParam {
  // params
  bool refine_local_;
  int refined_num_;
  double refined_radius_;
  int top_view_num_;
  double max_decay_;
  string tsp_dir_;  // resource dir of tsp solver
  double relax_time_;

  // Target hysteresis (see ExplorationData above). A freshly computed viewpoint must
  // beat the previously committed one by more than target_switch_margin_ seconds of
  // ViewNode::computeCost before the vehicle is allowed to abandon its current target.
  // Setting the margin to 0.0 restores upstream's stateless behaviour exactly.
  double target_switch_margin_;
  // Consecutive no-path failures tolerated against a held target before it is released.
  int target_fail_limit_;
  // Minimum WALL/SIM seconds the failure run must span before a frontier may be retired.
  // Counting cycles alone cannot distinguish "this viewpoint is genuinely unreachable" from
  // "the vehicle is currently incapable of flying anywhere". Measured 2026-09-07 run
  // 20260907_162205: the vehicle lost attitude control at t=266 s and struck the floor at
  // t=269.8 s; every remaining target then failed A* at once and 19 frontiers were retired
  // inside 0.9 s (against ONE retirement in the whole preceding 205 s of healthy flight).
  // That emptied frontiers_, tripped NO_FRONTIER, and published /exploration_completed at
  // t=270.9 s with coverage at 75.7% -- a crash reported as a finished mission.
  double target_fail_min_seconds_;
  double target_reached_dist_;
  double target_match_dist_;
  // Retire a held target that has gone this long without closing any further. A legitimate
  // traverse keeps shrinking the distance every cycle, so its timer resets continuously; only a
  // target the vehicle cannot actually reach lets the clock run out.
  double target_stale_seconds_;
  // How much the distance must shrink to count as progress, so estimator jitter alone cannot
  // keep resetting the timer.
  double target_progress_eps_;
  // Retire the currently held target if no cluster has been covered for this long, regardless of
  // how often the target identity changed in the meantime.
  double global_stale_seconds_;
  // Motion gate for the clock above: it only runs while the vehicle is not progressing, i.e. it
  // neither moved more than global_stall_move_m from the reference nor closed more than
  // global_stall_closing_m on the same target; global_stall_max_seconds is the hard cap without a
  // covered cluster that retires regardless.
  bool global_stall_gate_;
  double global_stall_move_m_;
  double global_stall_closing_m_;
  double global_stall_max_seconds_;
  // Retire a target whose kinodynamic search failed this many cycles in a row (the second limit
  // for a target within kino_edge_margin_ m of the map box edge, where the start/goal clamping
  // makes "Shot in first search loop" a certainty). 2026-11-29.
  int kino_fail_limit_;
  int kino_fail_edge_limit_;
  double kino_edge_margin_;
  // Stuck detection (see ExplorationData::stuck_).
  double trail_step_;             // m of travel between trail points
  double stuck_probe_back_;       // probe the trail point at least this far back (m)
  double stuck_probe_interval_;   // s between mobility probes
  double stuck_revive_lookback_;  // revive clusters retired up to this long before stuck_ was set
  double stuck_min_hold_;         // once set, stuck_ is held at least this long (s)
  double stuck_probe_window_;     // s over which probe failures are counted
};

}  // namespace fast_planner

#endif