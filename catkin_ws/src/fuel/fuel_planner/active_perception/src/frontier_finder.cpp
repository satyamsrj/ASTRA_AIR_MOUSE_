#include <active_perception/frontier_finder.h>
#include <plan_env/sdf_map.h>
#include <plan_env/raycast.h>
// #include <path_searching/astar2.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <plan_env/edt_environment.h>
#include <active_perception/perception_utils.h>
#include <active_perception/graph_node.h>

// use PCL region growing segmentation
// #include <pcl/point_types.h>
// #include <pcl/search/search.h>
// #include <pcl/search/kdtree.h>
// #include <pcl/features/normal_3d.h>
// #include <pcl/segmentation/region_growing.h>
#include <pcl/filters/voxel_grid.h>

#include <Eigen/Eigenvalues>

namespace fast_planner {
FrontierFinder::FrontierFinder(const EDTEnvironment::Ptr& edt, ros::NodeHandle& nh) {
  this->edt_env_ = edt;
  int voxel_num = edt->sdf_map_->getVoxelNum();
  frontier_flag_ = vector<char>(voxel_num, 0);
  fill(frontier_flag_.begin(), frontier_flag_.end(), 0);

  nh.param("frontier/cluster_min", cluster_min_, -1);
  nh.param("frontier/cluster_size_xy", cluster_size_xy_, -1.0);
  nh.param("frontier/cluster_size_z", cluster_size_z_, -1.0);
  nh.param("frontier/min_candidate_dist", min_candidate_dist_, -1.0);
  nh.param("frontier/min_candidate_clearance", min_candidate_clearance_, -1.0);
  // Metres of ESDF clearance a viewpoint must have BEYOND the inflation band. 0 disables the
  // first pass entirely and restores the previous behaviour exactly.
  nh.param("frontier/viewpoint_standoff", viewpoint_standoff_, 0.0);
  // Information gain in the ATSP cost. 0 = travel cost only, i.e. exactly the old matrix.
  nh.param("exploration/gain_weight", gain_weight_, 0.0);
  nh.param("exploration/gain_ref_cells", gain_ref_cells_, 200.0);
  nh.param("frontier/candidate_dphi", candidate_dphi_, -1.0);
  nh.param("frontier/candidate_rmax", candidate_rmax_, -1.0);
  nh.param("frontier/candidate_rmin", candidate_rmin_, -1.0);
  nh.param("frontier/candidate_rnum", candidate_rnum_, -1);
  nh.param("frontier/min_candidate_z", min_candidate_z_, -1e6);
  nh.param("frontier/max_candidate_z", max_candidate_z_, 1e6);
  nh.param("frontier/down_sample", down_sample_, -1);
  nh.param("frontier/min_visib_num", min_visib_num_, -1);
  nh.param("frontier/min_view_finish_fraction", min_view_finish_fraction_, -1.0);
  nh.param("frontier/retire_min_interval", retire_min_interval_, 5.0);
  nh.param("frontier/retire_cooldown", retire_cooldown_, 60.0);
  // 2026-11-29 escalating stall cooldown (mission_config.yaml nidar.exploration_stall). The base is
  // retire_cooldown_ above (60 s): 1st stall retirement of a region 60 s, 2nd 120 s, 3rd+ 240 s.
  {
    double mx = 240.0, rad = 1.5;
    bool esc = true;
    ros::param::get("/nidar/exploration_stall/retire_cooldown_max_s", mx);
    ros::param::get("/nidar/exploration_stall/retire_region_radius_m", rad);
    ros::param::get("/nidar/exploration_stall/retire_escalate", esc);
    retire_policy_.configure(retire_cooldown_, mx, rad, esc);
  }
  // 2026-12-04 (batch 23 runs 1 and 10): no viewpoint within trap_radius (xy) of a trap region
  // published on /mission/trap_region. Overridable from mission_config like the stall params.
  {
    double tr = 1.2;
    nh.param("frontier/trap_radius", tr, 1.2);
    ros::param::get("/nidar/exploration_stall/trap_radius_m", tr);
    traps_.configure(tr);
  }
  last_retire_time_ = ros::Time();  // zero == "none yet", so the first retirement is free
  nh.param("frontier/freeze_guard", freeze_guard_, true);

  raycaster_.reset(new RayCaster);
  resolution_ = edt_env_->sdf_map_->getResolution();
  Eigen::Vector3d origin, size;
  edt_env_->sdf_map_->getRegion(origin, size);
  raycaster_->setParams(resolution_, origin);

  percep_utils_.reset(new PerceptionUtils(nh));
}

FrontierFinder::~FrontierFinder() {
}

void FrontierFinder::searchFrontiers() {
  ros::Time t1 = ros::Time::now();
  tmp_frontiers_.clear();

  // Bounding box of updated region
  Vector3d update_min, update_max;
  edt_env_->sdf_map_->getUpdatedBox(update_min, update_max, true);

  // Removed changed frontiers in updated map
  auto resetFlag = [&](list<Frontier>::iterator& iter, list<Frontier>& frontiers) {
    Eigen::Vector3i idx;
    for (auto cell : iter->cells_) {
      edt_env_->sdf_map_->posToIndex(cell, idx);
      frontier_flag_[toadr(idx)] = 0;
    }
    iter = frontiers.erase(iter);
  };

  std::cout << "Before remove: " << frontiers_.size() << std::endl;

  // Does this cluster own a viewpoint that planExploreMotion gave up on reaching?
  // Returns the reason (RETIRE_HARD / RETIRE_STALL) or -1.
  auto retireRequested = [this](const Frontier& ftr) {
    for (size_t k = 0; k < pending_retire_.size(); ++k)
      for (const auto& vp : ftr.viewpoints_)
        if ((vp.pos_ - pending_retire_[k]).norm() < 1e-2)
          return k < pending_retire_reason_.size() ? pending_retire_reason_[k]
                                                   : int(RETIRE_HARD);
    return -1;
  };

  // WS-1 2026-11-20: requests queued before the map froze are dropped, not applied, while it is
  // frozen (requestRetireFrontierNear already refuses new ones).
  if (freeze_guard_ && !pending_retire_.empty() && edt_env_->sdf_map_->isMapFrozen()) {
    ROS_WARN("[FrontierFinder] map frozen %.1f s: dropping %zu queued retirement(s).",
             edt_env_->sdf_map_->getMapUpdateAge(), pending_retire_.size());
    pending_retire_.clear();
    pending_retire_reason_.clear();
  }

  removed_ids_.clear();
  int rmv_idx = 0;
  // 2026-12-04 (batch 23 runs 1 and 10): clusters owning a viewpoint inside a trap region are
  // pulled out of frontiers_ (removed_ids_, exactly like the retirement below) and re-queued
  // as tmp_frontiers_ with viewpoints cleared, like the revive path: computeFrontiersToVisit()
  // re-samples them (sampleViewpoints skips trap discs), costs them as new, and moves them to
  // dormant if no viewpoint is left. So no frontiers_ entry ever has empty viewpoints_.
  const bool trap_purge = trap_dirty_;
  trap_dirty_ = false;
  std::vector<Frontier> trap_resample;
  int trap_vp_removed = 0, trap_clusters = 0, trap_emptied = 0;
  for (auto iter = frontiers_.begin(); iter != frontiers_.end();) {
    if (haveOverlap(iter->box_min_, iter->box_max_, update_min, update_max) &&
        isFrontierChanged(*iter)) {
      resetFlag(iter, frontiers_);
      removed_ids_.push_back(rmv_idx);
    } else if (retireRequested(*iter) >= 0) {
      // Move to dormant rather than resetFlag(): dormant clusters keep their cells and
      // frontier_flag_ so the existing dormant re-check below can resurrect them if the map
      // later opens a route in. removed_ids_ still gets the index, because as far as the cost
      // matrix is concerned this cluster has left frontiers_ exactly like any other removal.
      const int why = retireRequested(*iter);
      if (why == RETIRE_STALL) {
        // A stall clock fired: nothing says the cluster is unreachable. Count the retirements of
        // this REGION (positions, not ids: a revived / re-found cluster gets a new id) and hold it
        // down longer each time.
        int n = 1;
        iter->cooldown_s_ = retire_policy_.record(iter->average_, &n);
        ROS_WARN("[FrontierFinder] retiring frontier %d to dormant (STALL clock, not a planning "
                 "failure): retirement #%d of this region, held down %.0f s.", iter->id_, n,
                 iter->cooldown_s_);
      } else {
        iter->cooldown_s_ = 0.0;
        ROS_WARN("[FrontierFinder] retiring frontier %d to dormant (unreachable: hard A*/kino "
                 "failure), held down %.0f s.", iter->id_, retire_cooldown_);
      }
      last_retire_time_ = ros::Time::now();
      iter->retired_at_ = ros::Time::now();
      dormant_frontiers_.push_back(*iter);
      iter = frontiers_.erase(iter);
      removed_ids_.push_back(rmv_idx);
    } else if (trap_purge && std::any_of(iter->viewpoints_.begin(), iter->viewpoints_.end(),
                                         [this](const Viewpoint& vp) { return traps_.contains(vp.pos_); })) {
      int in_trap = 0;
      for (const auto& vp : iter->viewpoints_)
        if (traps_.contains(vp.pos_)) ++in_trap;
      trap_vp_removed += in_trap;
      ++trap_clusters;
      if (in_trap == int(iter->viewpoints_.size())) ++trap_emptied;
      Frontier ftr = *iter;
      ftr.viewpoints_.clear();
      ftr.costs_.clear();
      ftr.paths_.clear();
      trap_resample.push_back(ftr);
      iter = frontiers_.erase(iter);
      removed_ids_.push_back(rmv_idx);
    } else {
      ++rmv_idx;
      ++iter;
    }
  }
  if (trap_purge) {
    // Dormant clusters (no cost matrix): just drop the banned viewpoints.
    for (auto& ftr : dormant_frontiers_) {
      const size_t before = ftr.viewpoints_.size();
      ftr.viewpoints_.erase(
          std::remove_if(ftr.viewpoints_.begin(), ftr.viewpoints_.end(),
                         [this](const Viewpoint& vp) { return traps_.contains(vp.pos_); }),
          ftr.viewpoints_.end());
      if (ftr.viewpoints_.size() != before) {
        trap_vp_removed += int(before - ftr.viewpoints_.size());
        ++trap_clusters;
        if (ftr.viewpoints_.empty()) ++trap_emptied;
      }
    }
    ROS_WARN("[FrontierFinder] trap region marked (%zu trap(s)), r=%.2f m: %d viewpoint(s) removed "
             "from %d cluster(s); %d cluster(s) left with none", traps_.size(), traps_.radius(),
             trap_vp_removed, trap_clusters, trap_emptied);
  }
  pending_retire_.clear();
  pending_retire_reason_.clear();
  std::cout << "After remove: " << frontiers_.size() << std::endl;
  for (auto iter = dormant_frontiers_.begin(); iter != dormant_frontiers_.end();) {
    // A cluster the watchdog retired stays down for retire_cooldown_ seconds. Without this the
    // test below resurrects it immediately -- the vehicle is still next to it, so its cells are
    // inside the update box and flickering -- and the planner re-selects the same unreachable
    // cluster under a fresh id, which is the grind measured in 20260908_091850.
    const bool cooling = !iter->retired_at_.isZero() &&
        (ros::Time::now() - iter->retired_at_).toSec() <
            (iter->cooldown_s_ > 0.0 ? iter->cooldown_s_ : retire_cooldown_);
    if (!cooling && haveOverlap(iter->box_min_, iter->box_max_, update_min, update_max) &&
        isFrontierChanged(*iter))
      resetFlag(iter, dormant_frontiers_);
    else
      ++iter;
  }

  // Search new frontier within box slightly inflated from updated box
  Vector3d search_min = update_min - Vector3d(1, 1, 0.5);
  Vector3d search_max = update_max + Vector3d(1, 1, 0.5);
  Vector3d box_min, box_max;
  edt_env_->sdf_map_->getBox(box_min, box_max);
  for (int k = 0; k < 3; ++k) {
    search_min[k] = max(search_min[k], box_min[k]);
    search_max[k] = min(search_max[k], box_max[k]);
  }
  Eigen::Vector3i min_id, max_id;
  edt_env_->sdf_map_->posToIndex(search_min, min_id);
  edt_env_->sdf_map_->posToIndex(search_max, max_id);

  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z) {
        // Scanning the updated region to find seeds of frontiers
        Eigen::Vector3i cur(x, y, z);
        if (frontier_flag_[toadr(cur)] == 0 && knownfree(cur) && isNeighborUnknown(cur)) {
          // Expand from the seed cell to find a complete frontier cluster
          expandFrontier(cur);
        }
      }
  splitLargeFrontiers(tmp_frontiers_);

  // Revive clusters retired while the vehicle was stuck (requestReviveRetiredSince). They keep
  // their cells and frontier_flag_, so they rejoin as if just found: computeFrontiersToVisit()
  // resamples viewpoints and updateFrontierCostMatrix() costs them as new.
  if (!pending_revive_since_.isZero()) {
    int revived = 0;
    for (auto iter = dormant_frontiers_.begin(); iter != dormant_frontiers_.end();) {
      if (!iter->retired_at_.isZero() && iter->retired_at_ >= pending_revive_since_) {
        Frontier ftr = *iter;
        ftr.retired_at_ = ros::Time();
        ftr.cooldown_s_ = 0.0;
        ftr.viewpoints_.clear();
        ftr.costs_.clear();
        ftr.paths_.clear();
        tmp_frontiers_.push_back(ftr);
        iter = dormant_frontiers_.erase(iter);
        ++revived;
      } else {
        ++iter;
      }
    }
    ROS_WARN("[FrontierFinder] revived %d cluster(s) retired since %.1f s (vehicle was stuck).",
             revived, pending_revive_since_.toSec());
    pending_revive_since_ = ros::Time();
  }
  // 2026-12-04: trap-purged clusters rejoin for re-sampling (see above).
  for (auto& ftr : trap_resample) tmp_frontiers_.push_back(ftr);

  ROS_WARN_THROTTLE(5.0, "Frontier t: %lf", (ros::Time::now() - t1).toSec());
}

int FrontierFinder::getRetiredCount() const {
  int n = 0;
  for (const auto& f : dormant_frontiers_)
    if (!f.retired_at_.isZero()) ++n;
  return n;
}

void FrontierFinder::markTrap(const Eigen::Vector3d& p) {
  // 2026-12-04 (batch 23 runs 1 and 10): deferred, like pending_retire_; see searchFrontiers().
  if (traps_.add(p)) {
    trap_dirty_ = true;
    ROS_WARN("[FrontierFinder] trap region recorded at (%.2f %.2f), r=%.2f m; purge at next search.",
             p.x(), p.y(), traps_.radius());
  }
}

void FrontierFinder::requestReviveRetiredSince(const ros::Time& since) {
  if (pending_revive_since_.isZero() || since < pending_revive_since_) pending_revive_since_ = since;
}

void FrontierFinder::expandFrontier(
    const Eigen::Vector3i& first /* , const int& depth, const int& parent_id */) {
  // std::cout << "depth: " << depth << std::endl;
  auto t1 = ros::Time::now();

  // Data for clustering
  queue<Eigen::Vector3i> cell_queue;
  vector<Eigen::Vector3d> expanded;
  Vector3d pos;

  edt_env_->sdf_map_->indexToPos(first, pos);
  expanded.push_back(pos);
  cell_queue.push(first);
  frontier_flag_[toadr(first)] = 1;

  // Search frontier cluster based on region growing (distance clustering)
  while (!cell_queue.empty()) {
    auto cur = cell_queue.front();
    cell_queue.pop();
    auto nbrs = allNeighbors(cur);
    for (auto nbr : nbrs) {
      // Qualified cell should be inside bounding box and frontier cell not clustered
      int adr = toadr(nbr);
      if (frontier_flag_[adr] == 1 || !edt_env_->sdf_map_->isInBox(nbr) ||
          !(knownfree(nbr) && isNeighborUnknown(nbr)))
        continue;

      edt_env_->sdf_map_->indexToPos(nbr, pos);
      if (pos[2] < 0.4) continue;  // Remove noise close to ground
      expanded.push_back(pos);
      cell_queue.push(nbr);
      frontier_flag_[adr] = 1;
    }
  }
  if (expanded.size() > cluster_min_) {
    // Compute detailed info
    Frontier frontier;
    frontier.cells_ = expanded;
    computeFrontierInfo(frontier);
    tmp_frontiers_.push_back(frontier);
  }
}

void FrontierFinder::splitLargeFrontiers(list<Frontier>& frontiers) {
  list<Frontier> splits, tmps;
  for (auto it = frontiers.begin(); it != frontiers.end(); ++it) {
    // Check if each frontier needs to be split horizontally
    if (splitHorizontally(*it, splits)) {
      tmps.insert(tmps.end(), splits.begin(), splits.end());
      splits.clear();
    } else
      tmps.push_back(*it);
  }
  frontiers = tmps;
}

bool FrontierFinder::splitHorizontally(const Frontier& frontier, list<Frontier>& splits) {
  // Split a frontier into small piece if it is too large
  auto mean = frontier.average_.head<2>();
  bool need_split = false;
  for (auto cell : frontier.filtered_cells_) {
    if ((cell.head<2>() - mean).norm() > cluster_size_xy_) {
      need_split = true;
      break;
    }
  }
  if (!need_split) return false;

  // Compute principal component
  // Covariance matrix of cells
  Eigen::Matrix2d cov;
  cov.setZero();
  for (auto cell : frontier.filtered_cells_) {
    Eigen::Vector2d diff = cell.head<2>() - mean;
    cov += diff * diff.transpose();
  }
  cov /= double(frontier.filtered_cells_.size());

  // Find eigenvector corresponds to maximal eigenvector
  Eigen::EigenSolver<Eigen::Matrix2d> es(cov);
  auto values = es.eigenvalues().real();
  auto vectors = es.eigenvectors().real();
  int max_idx;
  double max_eigenvalue = -1000000;
  for (int i = 0; i < values.rows(); ++i) {
    if (values[i] > max_eigenvalue) {
      max_idx = i;
      max_eigenvalue = values[i];
    }
  }
  Eigen::Vector2d first_pc = vectors.col(max_idx);
  std::cout << "max idx: " << max_idx << std::endl;
  std::cout << "mean: " << mean.transpose() << ", first pc: " << first_pc.transpose() << std::endl;

  // Split the frontier into two groups along the first PC
  Frontier ftr1, ftr2;
  for (auto cell : frontier.cells_) {
    if ((cell.head<2>() - mean).dot(first_pc) >= 0)
      ftr1.cells_.push_back(cell);
    else
      ftr2.cells_.push_back(cell);
  }
  computeFrontierInfo(ftr1);
  computeFrontierInfo(ftr2);

  // Recursive call to split frontier that is still too large
  list<Frontier> splits2;
  if (splitHorizontally(ftr1, splits2)) {
    splits.insert(splits.end(), splits2.begin(), splits2.end());
    splits2.clear();
  } else
    splits.push_back(ftr1);

  if (splitHorizontally(ftr2, splits2))
    splits.insert(splits.end(), splits2.begin(), splits2.end());
  else
    splits.push_back(ftr2);

  return true;
}

bool FrontierFinder::isInBoxes(
    const vector<pair<Vector3d, Vector3d>>& boxes, const Eigen::Vector3i& idx) {
  Vector3d pt;
  edt_env_->sdf_map_->indexToPos(idx, pt);
  for (auto box : boxes) {
    // Check if contained by a box
    bool inbox = true;
    for (int i = 0; i < 3; ++i) {
      inbox = inbox && pt[i] > box.first[i] && pt[i] < box.second[i];
      if (!inbox) break;
    }
    if (inbox) return true;
  }
  return false;
}

void FrontierFinder::updateFrontierCostMatrix() {
  std::cout << "cost mat size before remove: " << std::endl;
  for (auto ftr : frontiers_)
    std::cout << "(" << ftr.costs_.size() << "," << ftr.paths_.size() << "), ";
  std::cout << "" << std::endl;

  std::cout << "cost mat size remove: " << std::endl;
  if (!removed_ids_.empty()) {
    // Delete path and cost for removed clusters
    for (auto it = frontiers_.begin(); it != first_new_ftr_; ++it) {
      auto cost_iter = it->costs_.begin();
      auto path_iter = it->paths_.begin();
      int iter_idx = 0;
      for (int i = 0; i < removed_ids_.size(); ++i) {
        // Step iterator to the item to be removed
        while (iter_idx < removed_ids_[i]) {
          ++cost_iter;
          ++path_iter;
          ++iter_idx;
        }
        cost_iter = it->costs_.erase(cost_iter);
        path_iter = it->paths_.erase(path_iter);
      }
      std::cout << "(" << it->costs_.size() << "," << it->paths_.size() << "), ";
    }
    removed_ids_.clear();
  }
  std::cout << "" << std::endl;

  auto updateCost = [](const list<Frontier>::iterator& it1, const list<Frontier>::iterator& it2) {
    std::cout << "(" << it1->id_ << "," << it2->id_ << "), ";
    // Search path from old cluster's top viewpoint to new cluster'
    Viewpoint& vui = it1->viewpoints_.front();
    Viewpoint& vuj = it2->viewpoints_.front();
    vector<Vector3d> path_ij;
    double cost_ij = ViewNode::computeCost(
        vui.pos_, vuj.pos_, vui.yaw_, vuj.yaw_, Vector3d(0, 0, 0), 0, path_ij);
    // Insert item for both old and new clusters
    it1->costs_.push_back(cost_ij);
    it1->paths_.push_back(path_ij);
    reverse(path_ij.begin(), path_ij.end());
    it2->costs_.push_back(cost_ij);
    it2->paths_.push_back(path_ij);
  };

  std::cout << "cost mat add: " << std::endl;
  // Compute path and cost between old and new clusters
  for (auto it1 = frontiers_.begin(); it1 != first_new_ftr_; ++it1)
    for (auto it2 = first_new_ftr_; it2 != frontiers_.end(); ++it2)
      updateCost(it1, it2);

  // Compute path and cost between new clusters
  for (auto it1 = first_new_ftr_; it1 != frontiers_.end(); ++it1)
    for (auto it2 = it1; it2 != frontiers_.end(); ++it2) {
      if (it1 == it2) {
        std::cout << "(" << it1->id_ << "," << it2->id_ << "), ";
        it1->costs_.push_back(0);
        it1->paths_.push_back({});
      } else
        updateCost(it1, it2);
    }
  std::cout << "" << std::endl;
  std::cout << "cost mat size final: " << std::endl;
  for (auto ftr : frontiers_)
    std::cout << "(" << ftr.costs_.size() << "," << ftr.paths_.size() << "), ";
  std::cout << "" << std::endl;
}

void FrontierFinder::mergeFrontiers(Frontier& ftr1, const Frontier& ftr2) {
  // Merge ftr2 into ftr1
  ftr1.average_ =
      (ftr1.average_ * double(ftr1.cells_.size()) + ftr2.average_ * double(ftr2.cells_.size())) /
      (double(ftr1.cells_.size() + ftr2.cells_.size()));
  ftr1.cells_.insert(ftr1.cells_.end(), ftr2.cells_.begin(), ftr2.cells_.end());
  computeFrontierInfo(ftr1);
}

bool FrontierFinder::canBeMerged(const Frontier& ftr1, const Frontier& ftr2) {
  Vector3d merged_avg =
      (ftr1.average_ * double(ftr1.cells_.size()) + ftr2.average_ * double(ftr2.cells_.size())) /
      (double(ftr1.cells_.size() + ftr2.cells_.size()));
  // Check if it can merge two frontier without exceeding size limit
  for (auto c1 : ftr1.cells_) {
    auto diff = c1 - merged_avg;
    if (diff.head<2>().norm() > cluster_size_xy_ || diff[2] > cluster_size_z_) return false;
  }
  for (auto c2 : ftr2.cells_) {
    auto diff = c2 - merged_avg;
    if (diff.head<2>().norm() > cluster_size_xy_ || diff[2] > cluster_size_z_) return false;
  }
  return true;
}

bool FrontierFinder::haveOverlap(
    const Vector3d& min1, const Vector3d& max1, const Vector3d& min2, const Vector3d& max2) {
  // Check if two box have overlap part
  Vector3d bmin, bmax;
  for (int i = 0; i < 3; ++i) {
    bmin[i] = max(min1[i], min2[i]);
    bmax[i] = min(max1[i], max2[i]);
    if (bmin[i] > bmax[i] + 1e-3) return false;
  }
  return true;
}

bool FrontierFinder::isFrontierChanged(const Frontier& ft) {
  for (auto cell : ft.cells_) {
    Eigen::Vector3i idx;
    edt_env_->sdf_map_->posToIndex(cell, idx);
    if (!(knownfree(idx) && isNeighborUnknown(idx))) return true;
  }
  return false;
}

void FrontierFinder::computeFrontierInfo(Frontier& ftr) {
  // Compute average position and bounding box of cluster
  ftr.average_.setZero();
  ftr.box_max_ = ftr.cells_.front();
  ftr.box_min_ = ftr.cells_.front();
  for (auto cell : ftr.cells_) {
    ftr.average_ += cell;
    for (int i = 0; i < 3; ++i) {
      ftr.box_min_[i] = min(ftr.box_min_[i], cell[i]);
      ftr.box_max_[i] = max(ftr.box_max_[i], cell[i]);
    }
  }
  ftr.average_ /= double(ftr.cells_.size());

  // Compute downsampled cluster
  downsample(ftr.cells_, ftr.filtered_cells_);
}

void FrontierFinder::computeFrontiersToVisit() {
  first_new_ftr_ = frontiers_.end();
  int new_num = 0;
  int new_dormant_num = 0;
  // Try find viewpoints for each cluster and categorize them according to viewpoint number
  for (auto& tmp_ftr : tmp_frontiers_) {
    // Search viewpoints around frontier
    sampleViewpoints(tmp_ftr);
    if (!tmp_ftr.viewpoints_.empty()) {
      ++new_num;
      list<Frontier>::iterator inserted = frontiers_.insert(frontiers_.end(), tmp_ftr);
      // Sort the viewpoints by coverage fraction, best view in front
      sort(
          inserted->viewpoints_.begin(), inserted->viewpoints_.end(),
          [](const Viewpoint& v1, const Viewpoint& v2) { return v1.visib_num_ > v2.visib_num_; });
      if (first_new_ftr_ == frontiers_.end()) first_new_ftr_ = inserted;
    } else {
      // Find no viewpoint, move cluster to dormant list
      dormant_frontiers_.push_back(tmp_ftr);
      ++new_dormant_num;
    }
  }
  // Reset indices of frontiers
  int idx = 0;
  for (auto& ft : frontiers_) {
    ft.id_ = idx++;
    std::cout << ft.id_ << ", ";
  }
  std::cout << "\nnew num: " << new_num << ", new dormant: " << new_dormant_num << std::endl;
  std::cout << "to visit: " << frontiers_.size() << ", dormant: " << dormant_frontiers_.size()
            << std::endl;

  int total_vp = 0;
  for (const auto& ft : frontiers_) total_vp += ft.viewpoints_.size();
  ROS_WARN_THROTTLE(2.0,
      "[FUEL DIAG] Frontiers detected: %zu | Visitable: %zu | Dormant: %zu | Total Viewpoints: %d",
      tmp_frontiers_.size() + dormant_frontiers_.size(), frontiers_.size(), dormant_frontiers_.size(), total_vp);
}


bool FrontierFinder::hasViewpointNear(const Vector3d& pos, const double& tol) {
  for (const auto& ftr : frontiers_)
    for (const auto& vp : ftr.viewpoints_)
      if ((vp.pos_ - pos).norm() < tol) return true;
  return false;
}

void FrontierFinder::requestRetireFrontierNear(const Vector3d& viewpoint_pos, int reason) {
  // WS-1 2026-11-20: a frozen map says nothing about reachability or coverage.
  if (freeze_guard_ && edt_env_->sdf_map_->isMapFrozen()) {
    ROS_WARN_THROTTLE(5.0,
                      "[FrontierFinder] retirement request for (%.2f %.2f %.2f) ignored: map not "
                      "updated for %.1f s (frozen).",
                      viewpoint_pos.x(), viewpoint_pos.y(), viewpoint_pos.z(),
                      edt_env_->sdf_map_->getMapUpdateAge());
    return;
  }
  // Second, independent guard on the same failure the caller's duration test covers, kept here
  // so no future caller can mass-retire either. On 2026-09-07 a crashed vehicle retired 19
  // frontiers in 0.9 s and the emptied list published /exploration_completed at 75.7% coverage.
  // Real frontiers go unreachable gradually; refusing a second retirement within
  // retire_min_interval_ costs a genuinely-unreachable cluster only a short delay.
  if (!last_retire_time_.isZero() &&
      (ros::Time::now() - last_retire_time_).toSec() < retire_min_interval_) {
    ROS_WARN_THROTTLE(5.0,
                      "[FrontierFinder] retirement request for (%.2f %.2f %.2f) ignored: only "
                      "%.2f s since the last one (minimum %.1f s). A burst of retirements means "
                      "the vehicle cannot fly, not that the frontiers are unreachable.",
                      viewpoint_pos.x(), viewpoint_pos.y(), viewpoint_pos.z(),
                      (ros::Time::now() - last_retire_time_).toSec(), retire_min_interval_);
    return;
  }
  // Record only. See the header for why the erase cannot happen here: frontiers_ may only be
  // shrunk by searchFrontiers(), which maintains removed_ids_ so updateFrontierCostMatrix()
  // can keep every surviving frontier's costs_/paths_ lists the right length.
  for (const auto& p : pending_retire_)
    if ((p - viewpoint_pos).norm() < 1e-2) return;  // already queued
  pending_retire_.push_back(viewpoint_pos);
  pending_retire_reason_.push_back(reason);
  if (reason == RETIRE_STALL)
    ROS_WARN("[FrontierFinder] queued STALL-clock retirement of the frontier owning viewpoint "
             "(%.2f %.2f %.2f).", viewpoint_pos.x(), viewpoint_pos.y(), viewpoint_pos.z());
  else
    ROS_WARN("[FrontierFinder] queued retirement of the frontier owning viewpoint "
             "(%.2f %.2f %.2f): unreachable after repeated A*/kino failure.",
             viewpoint_pos.x(), viewpoint_pos.y(), viewpoint_pos.z());
}

void FrontierFinder::getTopViewpointsInfo(
    const Vector3d& cur_pos, vector<Eigen::Vector3d>& points, vector<double>& yaws,
    vector<Eigen::Vector3d>& averages) {
  points.clear();
  yaws.clear();
  averages.clear();
  for (auto frontier : frontiers_) {
    bool no_view = true;
    for (auto view : frontier.viewpoints_) {
      // Retrieve the first viewpoint that is far enough and has highest coverage
      if ((view.pos_ - cur_pos).norm() < min_candidate_dist_) continue;
      points.push_back(view.pos_);
      yaws.push_back(view.yaw_);
      averages.push_back(frontier.average_);
      no_view = false;
      break;
    }
    if (no_view) {
      // All viewpoints are very close, just use the first one (with highest coverage).
      auto view = frontier.viewpoints_.front();
      points.push_back(view.pos_);
      yaws.push_back(view.yaw_);
      averages.push_back(frontier.average_);
    }
  }
}

void FrontierFinder::getViewpointsInfo(
    const Vector3d& cur_pos, const vector<int>& ids, const int& view_num, const double& max_decay,
    vector<vector<Eigen::Vector3d>>& points, vector<vector<double>>& yaws) {
  points.clear();
  yaws.clear();
  for (auto id : ids) {
    // Scan all frontiers to find one with the same id
    for (auto frontier : frontiers_) {
      if (frontier.id_ == id) {
        // Get several top viewpoints that are far enough
        vector<Eigen::Vector3d> pts;
        vector<double> ys;
        int visib_thresh = frontier.viewpoints_.front().visib_num_ * max_decay;
        for (auto view : frontier.viewpoints_) {
          if (pts.size() >= view_num || view.visib_num_ <= visib_thresh) break;
          if ((view.pos_ - cur_pos).norm() < min_candidate_dist_) continue;
          pts.push_back(view.pos_);
          ys.push_back(view.yaw_);
        }
        if (pts.empty()) {
          // All viewpoints are very close, ignore the distance limit
          for (auto view : frontier.viewpoints_) {
            if (pts.size() >= view_num || view.visib_num_ <= visib_thresh) break;
            pts.push_back(view.pos_);
            ys.push_back(view.yaw_);
          }
        }
        points.push_back(pts);
        yaws.push_back(ys);
      }
    }
  }
}

void FrontierFinder::getFrontiers(vector<vector<Eigen::Vector3d>>& clusters) {
  clusters.clear();
  for (auto frontier : frontiers_)
    clusters.push_back(frontier.cells_);
  // clusters.push_back(frontier.filtered_cells_);
}

void FrontierFinder::getDormantFrontiers(vector<vector<Vector3d>>& clusters) {
  clusters.clear();
  for (auto ft : dormant_frontiers_)
    clusters.push_back(ft.cells_);
}

void FrontierFinder::getFrontierBoxes(vector<pair<Eigen::Vector3d, Eigen::Vector3d>>& boxes) {
  boxes.clear();
  for (auto frontier : frontiers_) {
    Vector3d center = (frontier.box_max_ + frontier.box_min_) * 0.5;
    Vector3d scale = frontier.box_max_ - frontier.box_min_;
    boxes.push_back(make_pair(center, scale));
  }
}

void FrontierFinder::getPathForTour(
    const Vector3d& pos, const vector<int>& frontier_ids, vector<Vector3d>& path) {
  // Make an frontier_indexer to access the frontier list easier
  vector<list<Frontier>::iterator> frontier_indexer;
  for (auto it = frontiers_.begin(); it != frontiers_.end(); ++it)
    frontier_indexer.push_back(it);

  // Compute the path from current pos to the first frontier
  vector<Vector3d> segment;
  ViewNode::searchPath(pos, frontier_indexer[frontier_ids[0]]->viewpoints_.front().pos_, segment);
  path.insert(path.end(), segment.begin(), segment.end());

  // Get paths of tour passing all clusters
  for (int i = 0; i < frontier_ids.size() - 1; ++i) {
    // Move to path to next cluster
    auto path_iter = frontier_indexer[frontier_ids[i]]->paths_.begin();
    int next_idx = frontier_ids[i + 1];
    for (int j = 0; j < next_idx; ++j)
      ++path_iter;
    path.insert(path.end(), path_iter->begin(), path_iter->end());
  }
}

// How much cheaper this cluster should look to the tour, purely because it is worth more.
//
// FUEL orders frontiers by travel cost alone -- ViewNode::computeCost() is
// max(path_len/v_max, yaw_diff/yaw_rate), seconds of flying, and nothing else -- so a cluster
// worth 17 unknown cells competes on equal terms with one worth 1188. Run 20260909_111512
// measured exactly that: at t=220 s there were 3184 unknown columns, 1188 of them in
// cx 6.5-9.0 and only 17 beyond cx 15.5, and the vehicle then spent t=223-317 s holding
// targets at cx 16.0-16.3. The 3.0 s hysteresis defended the bad pick and the only corrective
// was the 40 s global-stale watchdog, which fired three times -- about the whole 94 s stall.
//
// Returns a multiplier in [1/(1+gain_weight), 1]: big clusters get discounted, small ones are
// left alone. gain_weight_ == 0 returns exactly 1.0, which reproduces the previous matrix
// element for element -- that is the rollback, and it needs no rebuild.
double FrontierFinder::gainWeight(const Frontier& ftr) const {
  if (gain_weight_ <= 0.0 || gain_ref_cells_ <= 0.0) return 1.0;
  const double n = std::min(1.0, double(ftr.cells_.size()) / gain_ref_cells_);
  return 1.0 / (1.0 + gain_weight_ * n);
}

void FrontierFinder::getFullCostMatrix(
    const Vector3d& cur_pos, const Vector3d& cur_vel, const Vector3d cur_yaw,
    Eigen::MatrixXd& mat) {
  if (false) {
    // Use symmetric TSP formulation
    int dim = frontiers_.size() + 2;
    mat.resize(dim, dim);  // current pose (0), sites, and virtual depot finally

    int i = 1, j = 1;
    for (auto ftr : frontiers_) {
      for (auto cs : ftr.costs_)
        mat(i, j++) = cs;
      ++i;
      j = 1;
    }

    // Costs from current pose to sites
    for (auto ftr : frontiers_) {
      Viewpoint vj = ftr.viewpoints_.front();
      vector<Vector3d> path;
      mat(0, j) = mat(j, 0) =
          ViewNode::computeCost(cur_pos, vj.pos_, cur_yaw[0], vj.yaw_, cur_vel, cur_yaw[1], path);
      ++j;
    }
    // Costs from depot to sites, the same large vaule
    for (j = 1; j < dim - 1; ++j) {
      mat(dim - 1, j) = mat(j, dim - 1) = 100;
    }
    // Zero cost to depot to ensure connection
    mat(0, dim - 1) = mat(dim - 1, 0) = -10000;

  } else {
    // Use Asymmetric TSP
    int dimen = frontiers_.size();
    mat.resize(dimen + 1, dimen + 1);
    // std::cout << "mat size: " << mat.rows() << ", " << mat.cols() << std::endl;
    // Fill block for clusters
    int i = 1, j = 1;
    for (auto ftr : frontiers_) {
      for (auto cs : ftr.costs_) {
        // std::cout << "(" << i << ", " << j << ")"
        // << ", ";
        mat(i, j++) = cs;
      }
      ++i;
      j = 1;
    }
    // std::cout << "" << std::endl;

    // Fill block from current state to clusters
    mat.leftCols<1>().setZero();
    for (auto ftr : frontiers_) {
      // std::cout << "(0, " << j << ")"
      // << ", ";
      Viewpoint vj = ftr.viewpoints_.front();
      vector<Vector3d> path;
      mat(0, j++) =
          ViewNode::computeCost(cur_pos, vj.pos_, cur_yaw[0], vj.yaw_, cur_vel, cur_yaw[1], path);
    }
    // std::cout << "" << std::endl;

    // Discount the cost of ARRIVING at a cluster by how much it is worth. Scaling column k
    // covers every origin at once -- the vehicle's own row 0 and every other cluster's row --
    // so the tour prefers high-gain clusters from wherever it happens to be. Column 0 is the
    // free return-to-depot column that leftCols<1>().setZero() owns; leave it alone.
    if (gain_weight_ > 0.0) {
      int k = 1;
      double w_min = 1.0, w_max = 0.0;
      for (auto& ftr : frontiers_) {
        const double w = gainWeight(ftr);
        mat.col(k) *= w;
        w_min = std::min(w_min, w);
        w_max = std::max(w_max, w);
        ++k;
      }
      ROS_WARN_THROTTLE(5.0,
          "[FUEL GAIN] %zu clusters, arrival-cost weight in [%.3f, %.3f] (gain_weight %.2f, "
          "ref %.0f cells)", frontiers_.size(), w_min, w_max, gain_weight_, gain_ref_cells_);
    }
  }
}

void FrontierFinder::findViewpoints(
    const Vector3d& sample, const Vector3d& ftr_avg, vector<Viewpoint>& vps) {
  if (!edt_env_->sdf_map_->isInBox(sample) ||
      edt_env_->sdf_map_->getInflateOccupancy(sample) == 1 || isNearUnknown(sample))
    return;

  double left_angle_, right_angle_, vertical_angle_, ray_length_;

  // Central yaw is determined by frontier's average position and sample
  auto dir = ftr_avg - sample;
  double hc = atan2(dir[1], dir[0]);

  vector<int> slice_gains;
  // Evaluate info gain of different slices
  for (double phi_h = -M_PI_2; phi_h <= M_PI_2 + 1e-3; phi_h += M_PI / 18) {
    // Compute gain of one slice
    int gain = 0;
    for (double phi_v = -vertical_angle_; phi_v <= vertical_angle_; phi_v += vertical_angle_ / 3) {
      // Find endpoint of a ray
      Vector3d end;
      end[0] = sample[0] + ray_length_ * cos(phi_v) * cos(hc + phi_h);
      end[1] = sample[1] + ray_length_ * cos(phi_v) * sin(hc + phi_h);
      end[2] = sample[2] + ray_length_ * sin(phi_v);

      // Do raycasting to check info gain
      Vector3i idx;
      raycaster_->input(sample, end);
      while (raycaster_->nextId(idx)) {
        // Hit obstacle, stop the ray
        if (edt_env_->sdf_map_->getInflateOccupancy(idx) == 1 || !edt_env_->sdf_map_->isInBox(idx))
          break;
        // Count number of unknown cells
        if (edt_env_->sdf_map_->getOccupancy(idx) == SDFMap::UNKNOWN) ++gain;
      }
    }
    slice_gains.push_back(gain);
  }

  // Sum up slices' gain to get different yaw's gain
  vector<pair<double, int>> yaw_gains;
  for (int i = 0; i < 6; ++i)  // [-90,-10]-> [10,90], delta_yaw = 20, 6 groups
  {
    double yaw = hc - M_PI_2 + M_PI / 9.0 * i + right_angle_;
    int gain = 0;
    for (int j = 2 * i; j < 2 * i + 9; ++j)  // 80 degree hFOV, 9 slices
      gain += slice_gains[j];
    yaw_gains.push_back(make_pair(yaw, gain));
  }

  // Get several yaws with highest gain
  vps.clear();
  sort(
      yaw_gains.begin(), yaw_gains.end(),
      [](const pair<double, int>& p1, const pair<double, int>& p2) {
        return p1.second > p2.second;
      });
  for (int i = 0; i < 3; ++i) {
    if (yaw_gains[i].second < min_visib_num_) break;
    Viewpoint vp = { sample, yaw_gains[i].first, yaw_gains[i].second };
    while (vp.yaw_ < -M_PI)
      vp.yaw_ += 2 * M_PI;
    while (vp.yaw_ > M_PI)
      vp.yaw_ -= 2 * M_PI;
    vps.push_back(vp);
  }
}

// Sample viewpoints around frontier's average position, check coverage to the frontier cells
//
// STANDOFF (added 2026-09-09). Admissibility used to be getInflateOccupancy(sample) == 1 and
// nothing else, which accepts a viewpoint anywhere the inflated band does not already cover --
// including the single voxel immediately outside it. That is where the vehicle kept parking:
// on run 20260909_075414 the three most-selected viewpoints were camera_init (16.1,-6.0) x60,
// (13.6,-5.6) x42 and (16.1,-5.7) x17, all pressed against the x = 16.30 box edge, and the run
// sat at 91.2-91.7 % coverage for 240 s while flying normally at 0.24-0.47 m/s. Jammed against
// a wall the sensor sees the wall, so the frontier that justified the trip never gets observed
// and the viewpoint is selected again on the next cycle.
//
// The check uses the CONTINUOUS ESDF rather than probing more voxels. getDistance() is already
// maintained every cycle (updateESDF3d) and astar.cpp already gates on it exactly this way, so
// it costs one lookup and has no quantisation cliff -- which matters here, because raising
// obstacles_inflation instead is what severs this arena: inf_step = ceil(inflation/resolution)
// turns 0.45 into 5 cells = 0.50 m and leaves 0.8 m2 of free space. Nothing below is allowed to
// touch the map or the inflation; this only moves where a viewpoint may STAND.
//
// distance_buffer_ is built from occupancy_buffer_inflate_, so getDistance() already reads as
// clearance BEYOND the 0.40 m inflation band, and unmapped cells read default_dist_ = 5.0 --
// i.e. the test fails open, never closed, outside the ESDF's updated region.
//
// Two passes, and the second has no standoff at all. A frontier that can only be seen from
// against a wall keeps its viewpoint exactly as before, so this can reorder and improve
// viewpoint choice but can never take a frontier away and strand coverage.
void FrontierFinder::sampleViewpoints(Frontier& frontier) {
  int n_total = 0, n_out_map = 0, n_coll = 0, n_clearance = 0, n_low_vis = 0, n_acc = 0;
  int n_standoff = 0, n_trap = 0, pass_used = 0;
  for (int pass = 0; pass < 2; ++pass) {
    const double standoff = (pass == 0) ? viewpoint_standoff_ : 0.0;
    pass_used = pass;
    n_total = n_out_map = n_coll = n_clearance = n_low_vis = n_acc = n_standoff = n_trap = 0;
  // Evaluate sample viewpoints on circles, find ones that cover most cells
  for (double rc = candidate_rmin_, dr = (candidate_rmax_ - candidate_rmin_) / candidate_rnum_;
       rc <= candidate_rmax_ + 1e-3; rc += dr)
    for (double phi = -M_PI; phi < M_PI; phi += candidate_dphi_) {
      n_total++;
      Vector3d sample_pos = frontier.average_ + rc * Vector3d(cos(phi), sin(phi), 0);
      // Candidate altitude otherwise tracks the frontier cluster's own mean Z exactly (the
      // above offset has zero Z component), which drags cruise altitude up/down to match
      // wherever a frontier happens to be. Clamp to a cruise band; this only changes where the
      // viewpoint stands, not which frontier cells it must see, so visibility coverage of
      // out-of-band frontiers is reduced (viewed from the band edge) rather than lost outright.
      if (sample_pos.z() < min_candidate_z_)
        sample_pos.z() = min_candidate_z_;
      else if (sample_pos.z() > max_candidate_z_)
        sample_pos.z() = max_candidate_z_;

      // Qualified viewpoint is in bounding box and in safe region
      if (!edt_env_->sdf_map_->isInBox(sample_pos)) {
        n_out_map++;
        continue;
      }
      if (edt_env_->sdf_map_->getInflateOccupancy(sample_pos) == 1) {
        n_coll++;
        continue;
      }
      // 2026-12-04 (batch 23 runs 1 and 10): never stand inside a confirmed trap region.
      if (traps_.contains(sample_pos)) {
        n_trap++;
        continue;
      }
      if (standoff > 0.0) {
        // getDistance returns -1 outside the map; isInBox above already excluded that, and a
        // negative value must not be read as "too close" anyway.
        const double clearance = edt_env_->sdf_map_->getDistance(sample_pos);
        if (clearance >= 0.0 && clearance < standoff) {
          n_standoff++;
          continue;
        }
      }
      if (isNearUnknown(sample_pos)) {
        n_clearance++;
        continue;
      }

      // Compute average yaw
      auto& cells = frontier.filtered_cells_;
      Eigen::Vector3d ref_dir = (cells.front() - sample_pos).normalized();
      double avg_yaw = 0.0;
      for (int i = 1; i < cells.size(); ++i) {
        Eigen::Vector3d dir = (cells[i] - sample_pos).normalized();
        double yaw = acos(dir.dot(ref_dir));
        if (ref_dir.cross(dir)[2] < 0) yaw = -yaw;
        avg_yaw += yaw;
      }
      avg_yaw = avg_yaw / cells.size() + atan2(ref_dir[1], ref_dir[0]);
      wrapYaw(avg_yaw);
      // Compute the fraction of covered and visible cells
      int visib_num = countVisibleCells(sample_pos, avg_yaw, cells);
      if (visib_num > min_visib_num_) {
        Viewpoint vp = { sample_pos, avg_yaw, visib_num };
        frontier.viewpoints_.push_back(vp);
        n_acc++;
      } else {
        n_low_vis++;
      }
    }
    // Pass 0 found somewhere to stand that is not against a wall: done. Otherwise fall through
    // to pass 1, which is byte-for-byte the old behaviour.
    if (!frontier.viewpoints_.empty() || viewpoint_standoff_ <= 0.0) break;
  }

  ROS_WARN_THROTTLE(2.0,
      "[FUEL VIEWPOINT DIAG] Generated: %d | Accepted: %d | OutMap: %d | Coll: %d | Standoff: %d "
      "| Trap: %d | Clearance: %d | LowVis: %d | pass %d (standoff %.2f m)",
      n_total, n_acc, n_out_map, n_coll, n_standoff, n_trap, n_clearance, n_low_vis, pass_used,
      viewpoint_standoff_);
}

bool FrontierFinder::isFrontierCovered() {
  Vector3d update_min, update_max;
  edt_env_->sdf_map_->getUpdatedBox(update_min, update_max);

  auto checkChanges = [&](const list<Frontier>& frontiers) {
    for (auto ftr : frontiers) {
      if (!haveOverlap(ftr.box_min_, ftr.box_max_, update_min, update_max)) continue;
      const int change_thresh = min_view_finish_fraction_ * ftr.cells_.size();
      int change_num = 0;
      for (auto cell : ftr.cells_) {
        Eigen::Vector3i idx;
        edt_env_->sdf_map_->posToIndex(cell, idx);
        if (!(knownfree(idx) && isNeighborUnknown(idx)) && ++change_num >= change_thresh)
          return true;
      }
    }
    return false;
  };

  if (checkChanges(frontiers_) || checkChanges(dormant_frontiers_)) return true;

  return false;
}

// 2026-11-17 smooth A: see the declaration.
bool FrontierFinder::isFrontierCovered(const Vector3d& pos, const double& tol, bool& near_covered) {
  Vector3d update_min, update_max;
  edt_env_->sdf_map_->getUpdatedBox(update_min, update_max);
  bool covered = false;
  near_covered = false;

  auto check = [&](const list<Frontier>& frontiers) {
    for (const auto& ftr : frontiers) {
      if (near_covered) return;
      if (!haveOverlap(ftr.box_min_, ftr.box_max_, update_min, update_max)) continue;
      bool near = false;
      for (const auto& vp : ftr.viewpoints_)
        if ((vp.pos_ - pos).norm() < tol) {
          near = true;
          break;
        }
      // Once something is covered, only frontiers near the target still matter.
      if (covered && !near) continue;
      const int change_thresh = min_view_finish_fraction_ * ftr.cells_.size();
      int change_num = 0;
      for (const auto& cell : ftr.cells_) {
        Eigen::Vector3i idx;
        edt_env_->sdf_map_->posToIndex(cell, idx);
        if (!(knownfree(idx) && isNeighborUnknown(idx)) && ++change_num >= change_thresh) {
          covered = true;
          if (near) near_covered = true;
          break;
        }
      }
    }
  };
  check(frontiers_);
  check(dormant_frontiers_);
  return covered;
}

bool FrontierFinder::isNearUnknown(const Eigen::Vector3d& pos) {
  const int vox_num = floor(min_candidate_clearance_ / resolution_);
  for (int x = -vox_num; x <= vox_num; ++x)
    for (int y = -vox_num; y <= vox_num; ++y)
      for (int z = -1; z <= 1; ++z) {
        Eigen::Vector3d vox;
        vox << pos[0] + x * resolution_, pos[1] + y * resolution_, pos[2] + z * resolution_;
        if (edt_env_->sdf_map_->getOccupancy(vox) == SDFMap::UNKNOWN) return true;
      }
  return false;
}

int FrontierFinder::countVisibleCells(
    const Eigen::Vector3d& pos, const double& yaw, const vector<Eigen::Vector3d>& cluster) {
  percep_utils_->setPose(pos, yaw);
  int visib_num = 0;
  Eigen::Vector3i idx;
  for (auto cell : cluster) {
    // Check if frontier cell is inside FOV
    if (!percep_utils_->insideFOV(cell)) continue;

    // Check if frontier cell is visible (not occulded by obstacles)
    raycaster_->input(cell, pos);
    bool visib = true;
    while (raycaster_->nextId(idx)) {
      // Line of sight is a property of the WORLD, not of the vehicle's girth. This test used
      // getInflateOccupancy(), which made obstacles_inflation do three unrelated jobs at once:
      // path collision, viewpoint validity, and ray occlusion. The first two must scale with
      // the airframe; the third must not.
      //
      // In a tight arena that coupling is fatal. With obstacles_inflation = 0.42 (the
      // vehicle's 0.384 m radius plus margin), 51.9% of ARINA_NIDAR's free space is
      // inflate-occupied, and any corridor narrower than 2 x 0.42 = 0.84 m is SOLID to the
      // raycaster. No viewpoint can then see any frontier through it, every candidate is
      // rejected as LowVis, no trajectory is ever produced, and the vehicle hovers
      // indefinitely while the frontier finder still reports frontiers to visit.
      // Observed 2026-09-05 11:17 onward: "Generated: 222 | Accepted: 0 | Coll: 129 |
      // Clearance: 74 | LowVis: 19" with 55037 consecutive "plan fail".
      //
      // Occupancy (not inflated) is the correct occlusion test. Viewpoint POSITIONS are still
      // validated against the inflated map above, so the vehicle is never asked to occupy a
      // space it does not fit in -- only its eyes are allowed through gaps its body is not.
      if (edt_env_->sdf_map_->getOccupancy(idx) == SDFMap::OCCUPIED ||
          edt_env_->sdf_map_->getOccupancy(idx) == SDFMap::UNKNOWN) {
        visib = false;
        break;
      }
    }
    if (visib) visib_num += 1;
  }
  return visib_num;
}

void FrontierFinder::downsample(
    const vector<Eigen::Vector3d>& cluster_in, vector<Eigen::Vector3d>& cluster_out) {
  // downsamping cluster
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloudf(new pcl::PointCloud<pcl::PointXYZ>);
  for (auto cell : cluster_in)
    cloud->points.emplace_back(cell[0], cell[1], cell[2]);

  const double leaf_size = edt_env_->sdf_map_->getResolution() * down_sample_;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  sor.setInputCloud(cloud);
  sor.setLeafSize(leaf_size, leaf_size, leaf_size);
  sor.filter(*cloudf);

  cluster_out.clear();
  for (auto pt : cloudf->points)
    cluster_out.emplace_back(pt.x, pt.y, pt.z);
}

void FrontierFinder::wrapYaw(double& yaw) {
  while (yaw < -M_PI)
    yaw += 2 * M_PI;
  while (yaw > M_PI)
    yaw -= 2 * M_PI;
}

Eigen::Vector3i FrontierFinder::searchClearVoxel(const Eigen::Vector3i& pt) {
  queue<Eigen::Vector3i> init_que;
  vector<Eigen::Vector3i> nbrs;
  Eigen::Vector3i cur, start_idx;
  init_que.push(pt);
  // visited_flag_[toadr(pt)] = 1;

  while (!init_que.empty()) {
    cur = init_que.front();
    init_que.pop();
    if (knownfree(cur)) {
      start_idx = cur;
      break;
    }

    nbrs = sixNeighbors(cur);
    for (auto nbr : nbrs) {
      int adr = toadr(nbr);
      // if (visited_flag_[adr] == 0)
      // {
      //   init_que.push(nbr);
      //   visited_flag_[adr] = 1;
      // }
    }
  }
  return start_idx;
}

inline vector<Eigen::Vector3i> FrontierFinder::sixNeighbors(const Eigen::Vector3i& voxel) {
  vector<Eigen::Vector3i> neighbors(6);
  Eigen::Vector3i tmp;

  tmp = voxel - Eigen::Vector3i(1, 0, 0);
  neighbors[0] = tmp;
  tmp = voxel + Eigen::Vector3i(1, 0, 0);
  neighbors[1] = tmp;
  tmp = voxel - Eigen::Vector3i(0, 1, 0);
  neighbors[2] = tmp;
  tmp = voxel + Eigen::Vector3i(0, 1, 0);
  neighbors[3] = tmp;
  tmp = voxel - Eigen::Vector3i(0, 0, 1);
  neighbors[4] = tmp;
  tmp = voxel + Eigen::Vector3i(0, 0, 1);
  neighbors[5] = tmp;

  return neighbors;
}

inline vector<Eigen::Vector3i> FrontierFinder::tenNeighbors(const Eigen::Vector3i& voxel) {
  vector<Eigen::Vector3i> neighbors(10);
  Eigen::Vector3i tmp;
  int count = 0;

  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      if (x == 0 && y == 0) continue;
      tmp = voxel + Eigen::Vector3i(x, y, 0);
      neighbors[count++] = tmp;
    }
  }
  neighbors[count++] = tmp - Eigen::Vector3i(0, 0, 1);
  neighbors[count++] = tmp + Eigen::Vector3i(0, 0, 1);
  return neighbors;
}

inline vector<Eigen::Vector3i> FrontierFinder::allNeighbors(const Eigen::Vector3i& voxel) {
  vector<Eigen::Vector3i> neighbors(26);
  Eigen::Vector3i tmp;
  int count = 0;
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      for (int z = -1; z <= 1; ++z) {
        if (x == 0 && y == 0 && z == 0) continue;
        tmp = voxel + Eigen::Vector3i(x, y, z);
        neighbors[count++] = tmp;
      }
  return neighbors;
}

inline bool FrontierFinder::isNeighborUnknown(const Eigen::Vector3i& voxel) {
  // At least one neighbor is unknown
  auto nbrs = sixNeighbors(voxel);
  for (auto nbr : nbrs) {
    if (edt_env_->sdf_map_->getOccupancy(nbr) == SDFMap::UNKNOWN) return true;
  }
  return false;
}

inline int FrontierFinder::toadr(const Eigen::Vector3i& idx) {
  return edt_env_->sdf_map_->toAddress(idx);
}

inline bool FrontierFinder::knownfree(const Eigen::Vector3i& idx) {
  return edt_env_->sdf_map_->getOccupancy(idx) == SDFMap::FREE;
}

inline bool FrontierFinder::inmap(const Eigen::Vector3i& idx) {
  return edt_env_->sdf_map_->isInMap(idx);
}

}  // namespace fast_planner