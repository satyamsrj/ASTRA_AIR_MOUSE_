#ifndef _FAST_EXPLORATION_FSM_H_
#define _FAST_EXPLORATION_FSM_H_

#include <Eigen/Eigen>

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int32.h>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <visualization_msgs/Marker.h>

#include <algorithm>
#include <iostream>
#include <vector>
#include <memory>
#include <string>
#include <thread>

using Eigen::Vector3d;
using std::vector;
using std::shared_ptr;
using std::unique_ptr;
using std::string;

namespace fast_planner {
class FastPlannerManager;
class FastExplorationManager;
class PlanningVisualization;
class PlanHomeService;
class NonUniformBspline;
struct FSMParam;
struct FSMData;

enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, PUB_TRAJ, EXEC_TRAJ, FINISH };

class FastExplorationFSM {
private:
  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FastExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;
  // /planning/plan_home: the RETURN leg's route on the live map (plan_home_service.h).
  shared_ptr<PlanHomeService> plan_home_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  bool classic_;

  // FINISH-state recovery. Upstream FUEL treats FINISH as terminal: a single NO_FRONTIER
  // result ends the mission forever. That assumes the planner is first triggered inside an
  // already-partially-mapped space. This mission triggers it the instant the vehicle crosses
  // the arena threshold, when the interior is still unmapped, so the very first plan reliably
  // returns NO_FRONTIER and exploration never starts (observed 2026-09-05 08:42: PLAN_TRAJ ->
  // FINISH at t+34, then 82 consecutive FINISH iterations while the frontier finder was
  // simultaneously reporting 3 frontiers to visit).
  // These re-attempt planning a bounded number of times before accepting that exploration is
  // genuinely complete.
  double finish_recheck_interval_;
  int finish_recheck_max_;
  int finish_recheck_count_;
  // Latched once the FINISH re-checks are exhausted, i.e. exploration is genuinely over rather
  // than momentarily frontier-less. The mission layer (EDM) waits on /exploration_completed to
  // start the return leg; upstream FUEL never published anything, so RETURN was unreachable.
  bool exploration_completed_sent_;
  // Set by /mission/stop_exploration. The mission layer may decide exploration is
  // over before FUEL's own frontier logic does (coverage plateau); this is the
  // handshake that lets it stop us WITHOUT both of us driving /planning/pos_cmd.
  bool stop_requested_;
  ros::Time finish_last_recheck_;
  // 2026-12-03: a re-arm trigger in FINISH is honoured at most once per rearm_min_interval_ (the
  // mission's trigger burst is 15 one-pose paths 50 ms apart; with no frontier left each one
  // re-armed, replanned and fell back to FINISH: 8 re-arms in 0.5 s in batch 14).
  double rearm_min_interval_;
  ros::Time last_rearm_time_;
  // WS-1 2026-11-20 map-freeze guard. While SDFMap::isMapFrozen() (no scan integrated for
  // map_ros/freeze_timeout, default 3 s) the FSM does not take NO_FRONTIER as the end of
  // exploration, does not spend FINISH re-checks or announce completion, keeps the frontier
  // stall clocks from running (so no retirement fires on the freeze), and replans at most every
  // freeze_replan_interval_. Off with fsm/freeze_guard false; never applies after a stop request.
  bool freeze_guard_;
  double freeze_replan_interval_;
  bool freeze_holding_;
  ros::Time freeze_hold_start_, freeze_last_plan_;

  /* ROS utils */
  ros::NodeHandle node_;
  ros::Timer exec_timer_, safety_timer_, vis_timer_, frontier_timer_;
  ros::Subscriber trigger_sub_, odom_sub_, stop_sub_;
  // 2026-11-29: the mission tree's dwell decision. /mission/revive_retired (Float64 lookback
  // seconds, <= 0 = every retired cluster) brings retired clusters back; /exploration/retired_count
  // (Int32, 2 Hz) says whether there are any.
  ros::Subscriber revive_sub_;
  // 2026-12-04 (batch 23 runs 1 and 10): /mission/trap_region (PointStamped, camera_init) = a
  // confirmed dead-end trap; no viewpoint may stand within frontier/trap_radius of it any more.
  ros::Subscriber trap_sub_;
  ros::Publisher retired_count_pub_;
  ros::Publisher replan_pub_, new_pub_, bspline_pub_, completed_pub_;
  // The viewpoint this replan actually committed to. Published purely so a run can be analysed
  // afterwards: "Next view:" already went to std::cout, but with no timestamp, which makes it
  // impossible to line targets up against coverage or against where the vehicle actually was -
  // the exact correlation needed to tell a productive transit through mapped space from FUEL
  // re-targeting somewhere it has already finished.
  ros::Publisher next_view_pub_;
  // 2026-11-17 smooth A: tells traj_server that NO_FRONTIER ended the flight (no bridge).
  ros::Publisher finish_hold_pub_;

  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call);
  // 2026-11-17 smooth A: may a "cluster covered" / "periodic" replan be skipped? True only when
  // the committed target is unaffected and the current trajectory has time left. Never used for
  // the collision or "traj fully executed" replans.
  bool canSkipReplan(double t_cur, double time_to_end, bool target_covered);
  // WS-1 2026-11-20: map frozen and the guard applies (see freeze_guard_).
  bool mapFrozenGuard();
  // Clamp a measured (noisy) velocity to what the kinodynamic search will accept as a start
  // state; see the definition for the measurements behind it.
  Eigen::Vector3d clampStartVel(const Eigen::Vector3d& v) const;
  // Vertical half of the same guard. Needs the position, because the limit depends on how much
  // room is left above/below inside the planning box. See the definition.
  Eigen::Vector3d clampStartVelZ(const Eigen::Vector3d& p, const Eigen::Vector3d& v) const;

  /* ROS functions */
  void FSMCallback(const ros::TimerEvent& e);
  void safetyCallback(const ros::TimerEvent& e);
  void frontierCallback(const ros::TimerEvent& e);
  void triggerCallback(const nav_msgs::PathConstPtr& msg);
  void stopExplorationCallback(const std_msgs::BoolConstPtr& msg);
  void reviveRetiredCallback(const std_msgs::Float64ConstPtr& msg);
  void trapRegionCallback(const geometry_msgs::PointStampedConstPtr& msg);  // 2026-12-04
  void odometryCallback(const nav_msgs::OdometryConstPtr& msg);
  // Runs on a detached thread, so it only ever touches the copies handed to it: reading the
  // live local_data_/frontiers_ raced the next replan and aborted the node (2026-10-16).
  void visualize(const vector<vector<Vector3d>>& frontiers, NonUniformBspline& traj);
  void clearVisMarker();

public:
  FastExplorationFSM(/* args */) {
  }
  ~FastExplorationFSM() {
  }

  void init(ros::NodeHandle& nh);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace fast_planner

#endif