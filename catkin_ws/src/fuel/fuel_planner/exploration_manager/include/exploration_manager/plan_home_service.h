#ifndef _PLAN_HOME_SERVICE_H_
#define _PLAN_HOME_SERVICE_H_

// /planning/plan_home (nav_msgs/GetPlan): the shortest known-free route on FUEL's live map, for
// the mission tree's RETURN leg (2026-11-27). The tree used to retrace the exploration trail
// (maze run: 123 crumbs, 51.9 m in 300 s, timed out) where the known-free route was ~22 m.
//
// Pipeline:
//  1. A dedicated A* instance (its own parameters under ~plan_home/astar/, optimal heuristic,
//     planar, no escape zone), so the exploration planner's greedy 1 ms A* is untouched.
//  2. Line-of-sight shortcut: only KNOWN-FREE samples outside the inflation with raw clearance
//     >= min_clear, every 0.05 m. Never through unknown space.
//  3. Centring (center_max_shift > 0): the path is resampled at <= 0.3 m and each interior point
//     climbs the raw-clearance field by up to center_max_shift, so the route does not hug the
//     inflation edge (where the guard's clearance clamp cuts the setpoint lead). Then a shortcut
//     that keeps the centring, and a full re-verification; the un-centred path is kept if it
//     fails or the minimum clearance got worse. Skipped when the wall-clock budget is spent.
//  4. Full re-verification at 0.05 m. An empty plan means "no safe route": the caller falls
//     back to its own route.
//  5. 2026-11-27 (batch 4 run 4: "no path passed re-verification", the BT flew a 64 m crumb
//     route and landed 2.0 m off the pad): when neither the coarse path nor its centred version
//     passes step 4, each A* segment that fails is re-planned on the map grid itself (map
//     resolution, a window of repair_margin_m around the segment, the exact rule step 4 checks)
//     and spliced in ("repaired"). If that fails too (or the coarse A* found nothing), one grid
//     search over the whole box ("fine") with fine_budget_s, capped so the whole call stays
//     within total_budget_s. The stage that produced the path is in the log line.
//
// Threading: exploration_node runs a single-threaded ros::spin(), so this callback is serialised
// with the map callbacks and never sees the map half-updated. No lock is needed; the price is
// that the map is not updated while a request runs (bounded by ~plan_home/budget_s, 0.8 s wall,
// plus at most one A* budget; the time is logged per call). With the 2026-11-27 repair / fine
// stages (only when nothing else verifies) a call may take up to ~plan_home/total_budget_s
// (2.6 s wall) plus the coarse A* budget.

#include <ros/ros.h>
#include <nav_msgs/GetPlan.h>
#include <Eigen/Eigen>
#include <memory>
#include <unordered_map>
#include <string>
#include <utility>
#include <vector>

namespace fast_planner {
class SDFMap;
class Astar;
class EDTEnvironment;

class PlanHomeService {
public:
  PlanHomeService(ros::NodeHandle& nh, const std::shared_ptr<EDTEnvironment>& env);
  ~PlanHomeService();

private:
  typedef std::vector<Eigen::Vector3d> Path;

  bool callback(nav_msgs::GetPlan::Request& req, nav_msgs::GetPlan::Response& res);

  // Raw clearance at pos: distance (voxel centres) to the nearest OCCUPIED voxel within r
  // horizontally and z_probe_ vertically; exact when below r, else r. Ring-ordered, so it stops
  // as soon as no closer voxel is possible; cached per voxel for one call.
  double clearance(const Eigen::Vector3d& pos, double r);
  // Known free and outside the inflation, in the box.
  bool freeOk(const Eigen::Vector3d& pos);
  // Shortcut rule: freeOk and raw clearance >= need (>= min_clear_).
  bool strictOk(const Eigen::Vector3d& pos, double need);
  // A* rule: freeOk. Near the true start (the vehicle may stand inside the band) a sample only
  // has to be known free with nearly the clearance the vehicle already has.
  bool astarOk(const Eigen::Vector3d& pos);
  bool segmentOk(const Eigen::Vector3d& a, const Eigen::Vector3d& b, bool strict, double need);
  // Every sample known FREE and in the box (no inflation test): line of sight, used so a goal
  // is never snapped across a wall.
  bool knownFreeSegment(const Eigen::Vector3d& a, const Eigen::Vector3d& b);
  // Nearest strict point at the cruise height within radius, in line of sight of `from`.
  bool nearestStrict(const Eigen::Vector3d& from, double radius, Eigen::Vector3d& out);
  // Greedy line-of-sight shortcut over `pts`. need[k] (optional) raises the clearance demanded
  // of a shortcut i->j to max(min_clear_, min(need[i..j])); lookahead_m (> 0) caps how far
  // along the path a shortcut may reach. Once the budget is spent the remaining nodes are kept
  // as they are. Returns the kept indices.
  std::vector<size_t> shortcut(const Path& pts, const std::vector<double>* need,
                               double lookahead_m);
  // Every segment of the kept points; segments between consecutive input points use the A*
  // rule, shortcut segments the strict rule with the clearance they were accepted at.
  bool verify(const Path& pts, const std::vector<size_t>& keep, const std::vector<double>* need);
  // Empty when the budget ran out.
  Path centre(const Path& in);
  // Mean and minimum raw clearance (to center_probe_r_) sampled every check_step along pts.
  std::pair<double, double> clearStats(const Path& pts);
  bool overBudget() const;
  static Path resample(const Path& pts, double max_step);
  // 2026-11-27: 8-connected A* on the map's own cells in the plane z_ (cell centres, the move
  // test is segmentOk(.., false, ..), i.e. exactly what verify() checks for an A* segment).
  // margin_m >= 0: a window of that margin around the bounding box of a and b; < 0: the whole
  // planning box. out = a, the cell centres (collinear runs merged), b. Stops at deadline_.
  bool gridSearch(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double margin_m, Path& out,
                  size_t* expanded);
  // Every consecutive segment of raw that fails the A* rule re-planned by gridSearch within
  // repair_margin_m and spliced in. Empty when a segment could not be repaired.
  Path repairSegments(const Path& raw, int* repaired);
  // Shortcut + verify of a path whose consecutive segments are A* segments; else the path
  // itself if it verifies. False when neither does.
  bool shortcutOrSelf(const Path& pts, Path& out, std::string& used);
  static double length(const Path& pts);

  std::shared_ptr<EDTEnvironment> env_;
  std::shared_ptr<SDFMap> map_;
  std::unique_ptr<Astar> astar_;
  ros::ServiceServer srv_;

  std::string frame_id_;
  double z_cruise_, min_clear_, default_tol_, max_tol_, step_, relax_radius_;
  double relax_min_clear_, relax_margin_, budget_s_, z_probe_;
  double astar_res_ = 0.1;
  double center_max_shift_, center_resample_, center_probe_r_, center_tol_, center_lookahead_;
  // 2026-11-27 segment repair / fine fallback (wall-clock seconds).
  double repair_margin_m_ = 1.0, repair_budget_s_ = 0.3, fine_budget_s_ = 1.5;
  double total_budget_s_ = 2.6;
  // Per-call state.
  ros::WallTime deadline_;
  double z_ = 1.24;
  Eigen::Vector3d start_;
  double start_clear_ = 0.0;
  std::unordered_map<int, std::pair<double, double> > clear_cache_;  // adr -> (radius, value)
};

}  // namespace fast_planner

#endif
