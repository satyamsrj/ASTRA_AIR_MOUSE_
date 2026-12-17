#ifndef _RETIRE_POLICY_H_
#define _RETIRE_POLICY_H_

// 2026-11-29 (fix D). Pure logic, no ROS: how long a frontier cluster is held down after a
// STALL-clock retirement, and when repeated kinodynamic failures on one target become a retirement.
// Kept header-only so test/retire_policy_test.cpp can exercise it with plain g++.

#include <Eigen/Eigen>

#include <algorithm>
#include <vector>

namespace fast_planner {

// Escalating cooldown per REGION (cluster average position, not cluster id: a revived or re-found
// cluster gets a new id). n-th stall retirement of a region: base, 2 base, 4 base ... <= max.
class EscalatingCooldown {
public:
  EscalatingCooldown() : base_(60.0), max_(240.0), radius_(1.5), escalate_(true) {}
  void configure(double base, double max_s, double radius, bool escalate) {
    base_ = base;
    max_ = std::max(base, max_s);
    radius_ = std::max(0.1, radius);
    escalate_ = escalate;
  }
  // Cooldown for the n-th (1-based) retirement; pure.
  double cooldownFor(int n) const {
    if (!escalate_) return base_;
    double v = base_;
    for (int i = 1; i < n && v < max_; ++i) v *= 2.0;
    return std::min(v, max_);
  }
  // Record a stall retirement at pos (xy distance); returns the cooldown to apply, n = its ordinal.
  double record(const Eigen::Vector3d& pos, int* n_out = nullptr) {
    int n = 1;
    bool found = false;
    for (auto& r : hist_) {
      if ((r.pos.head<2>() - pos.head<2>()).norm() < radius_) {
        n = ++r.count;
        found = true;
        break;
      }
    }
    if (!found) hist_.push_back(Rec{pos, 1});
    if (n_out) *n_out = n;
    return cooldownFor(n);
  }
  size_t regions() const { return hist_.size(); }

private:
  struct Rec {
    Eigen::Vector3d pos;
    int count;
  };
  std::vector<Rec> hist_;
  double base_, max_, radius_;
  bool escalate_;
};

// Consecutive kinodynamic-search failures against ONE target (same within match_dist). The
// A*-based target_fail_streak_ is reset by every successful A* and so never passes 1 for a kino
// failure. onFail() returns true when the target must be retired (a hard failure); onSuccess()
// and a different target restart the count.
class KinoFailCounter {
public:
  KinoFailCounter() : count_(0), target_(Eigen::Vector3d::Zero()) {}
  // edge_dist: distance (m) from the target to the nearest map-box edge in xy.
  bool onFail(const Eigen::Vector3d& target, double match_dist, double edge_dist, double edge_margin,
              int limit, int edge_limit, int* limit_used = nullptr) {
    if (count_ > 0 && (target - target_).norm() < match_dist) {
      ++count_;
    } else {
      target_ = target;
      count_ = 1;
    }
    const bool on_edge = edge_dist < edge_margin;
    const int lim = std::max(1, on_edge ? std::min(edge_limit, limit) : limit);
    if (limit_used) *limit_used = lim;
    if (count_ >= lim) {
      count_ = 0;
      return true;
    }
    return false;
  }
  void onSuccess() { count_ = 0; }
  void reset() { count_ = 0; }
  int count() const { return count_; }

private:
  int count_;
  Eigen::Vector3d target_;
};

// 2026-12-04 (batch 23 runs 1 and 10): positions of confirmed TRAP regions (a narrow dead-end the
// vehicle dwelt in twice, published by the mission tree on /mission/trap_region). No viewpoint may
// stand within radius (xy distance) of one for the rest of the run. Pure logic, unit tested.
class TrapRegions {
public:
  TrapRegions() : radius_(1.2) {}
  void configure(double radius) { radius_ = std::max(0.1, radius); }
  double radius() const { return radius_; }
  // Returns true if p was recorded; a point within radius/2 (xy) of an existing trap is merged.
  bool add(const Eigen::Vector3d& p) {
    for (const auto& t : traps_)
      if ((t.head<2>() - p.head<2>()).norm() < 0.5 * radius_) return false;
    traps_.push_back(p);
    return true;
  }
  bool contains(const Eigen::Vector3d& p) const {
    for (const auto& t : traps_)
      if ((t.head<2>() - p.head<2>()).norm() < radius_) return true;
    return false;
  }
  size_t size() const { return traps_.size(); }

private:
  std::vector<Eigen::Vector3d> traps_;
  double radius_;
};

}  // namespace fast_planner

#endif
