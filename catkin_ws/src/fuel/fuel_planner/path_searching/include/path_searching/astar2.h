#ifndef _ASTAR2_H
#define _ASTAR2_H

#include <Eigen/Eigen>
#include <iostream>
#include <map>
#include <ros/console.h>
#include <ros/ros.h>
#include <string>
#include <unordered_map>
#include "plan_env/edt_environment.h"
#include <boost/functional/hash.hpp>
#include <queue>
#include <path_searching/matrix_hash.h>
namespace fast_planner {
class Node {
public:
  Eigen::Vector3i index;
  Eigen::Vector3d position;
  double g_score, f_score;
  Node* parent;

  /* -------------------- */
  Node() {
    parent = NULL;
  }
  ~Node(){};
};
typedef Node* NodePtr;

class NodeComparator0 {
public:
  bool operator()(NodePtr node1, NodePtr node2) {
    return node1->f_score > node2->f_score;
  }
};

class Astar {
public:
  Astar();
  ~Astar();
  enum { REACH_END = 1, NO_PATH = 2 };

  void init(ros::NodeHandle& nh, const EDTEnvironment::Ptr& env);
  void reset();
  int search(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt);
  void setResolution(const double& res);
  static double pathLength(const vector<Eigen::Vector3d>& path);

  std::vector<Eigen::Vector3d> getPath();
  std::vector<Eigen::Vector3d> getVisited();
  double getEarlyTerminateCost();

  double lambda_heu_;
  double max_search_time_;
  // How far search() may move the plan origin when the vehicle is parked inside an obstacle.
  double escape_radius_;

  // Escape zone (see SDFMap::setEscapeZone). Only the vehicle's motion planner manages it
  // (FastExplorationManager sets this on planner_manager_->path_finder_); other instances, such
  // as ViewNode's cost-matrix A*, only read a zone that is already active.
  bool manage_escape_ = false;
  // 2026-11-27: expand only in the start's horizontal plane (no dz neighbours). Off for the
  // exploration planner; /planning/plan_home sets it so the route is the one flown at cruise z.
  bool planar_ = false;
  // 2026-11-27: false = never use an active escape zone (SDFMap::isEscapePassable), so the
  // search only stands on cells outside the inflation. Default true: the old behaviour.
  bool allow_escape_ = true;
  // Did the last search() start inside the inflated band, and did it get out through the zone?
  bool lastStartBlocked() const { return start_blocked_; }
  bool lastUsedEscape() const { return used_escape_; }

private:
  void backtrack(const NodePtr& end_node, const Eigen::Vector3d& end);
  void posToIndex(const Eigen::Vector3d& pt, Eigen::Vector3i& idx);
  // A cell A* is allowed to stand on: isFree(pt, true). The neighbour test in searchCore() uses
  // the same isFree(), so the two cannot drift apart.
  bool isAdmissible(const Eigen::Vector3d& pt);
  // In the box, known, and outside the inflation -- or, with allow_escape, inside an active
  // escape zone with enough raw clearance (SDFMap::isEscapePassable).
  bool isFree(const Eigen::Vector3d& pt, bool allow_escape);
  int searchCore(const Eigen::Vector3d& search_start, const Eigen::Vector3d& end_pt, bool nudged,
                 const Eigen::Vector3d& start_pt);
  // Nearest admissible cell to `from` within escape_radius_. Used to rescue a plan whose start
  // is buried in the inflated band; see the comment at the top of search().
  bool findNearestAdmissible(const Eigen::Vector3d& from, Eigen::Vector3d& out);
  double getDiagHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2);
  double getManhHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2);
  double getEuclHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2);

  // main data structure
  vector<NodePtr> path_node_pool_;
  int use_node_num_, iter_num_;
  std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator0> open_set_;
  std::unordered_map<Eigen::Vector3i, NodePtr, matrix_hash<Eigen::Vector3i>> open_set_map_;
  std::unordered_map<Eigen::Vector3i, int, matrix_hash<Eigen::Vector3i>> close_set_map_;
  std::vector<Eigen::Vector3d> path_nodes_;
  double early_terminate_cost_;

  EDTEnvironment::Ptr edt_env_;

  // parameter
  double margin_;
  bool start_blocked_ = false, used_escape_ = false;
  double escape_zone_radius_, escape_margin_, escape_min_clearance_, escape_max_clearance_;
  double escape_ttl_;
  int allocate_num_;
  double tie_breaker_;
  double resolution_, inv_resolution_;
  Eigen::Vector3d map_size_3d_, origin_;
};

}  // namespace fast_planner

#endif