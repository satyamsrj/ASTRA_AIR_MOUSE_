#include <exploration_manager/plan_home_service.h>

#include <path_searching/astar2.h>
#include <plan_env/edt_environment.h>
#include <plan_env/sdf_map.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>

namespace fast_planner {

namespace {
// Set a private parameter only when the launch file did not, so Astar::init() (which reads
// everything from "<ns>/astar/...") gets this instance's values and launch files can still
// override any of them.
template <typename T>
void defaultParam(ros::NodeHandle& nh, const std::string& key, const T& value) {
  if (!nh.hasParam(key)) nh.setParam(key, value);
}
}  // namespace

PlanHomeService::PlanHomeService(ros::NodeHandle& nh, const std::shared_ptr<EDTEnvironment>& env)
  : env_(env), map_(env->sdf_map_) {
  ros::NodeHandle ph(nh, "plan_home");

  // The map's frame (nidar_fuel_upstream*.launch sets map_ros/frame_id = camera_init).
  nh.param("map_ros/frame_id", frame_id_, std::string("world"));

  // Cruise height: ~plan_home/z_cruise, else the trajectory server's z_cruise, else 1.24 m.
  double z_traj = 1.24;
  ros::param::get("/traj_server/traj_server/z_cruise", z_traj);
  ph.param("z_cruise", z_cruise_, z_traj);
  // Clearance demanded of shortcut segments: ~plan_home/min_clear, else the mission config's
  // /nidar/return/planner/min_clear_m, else 0.45 m.
  double clear_cfg = 0.45;
  ros::param::get("/nidar/return/planner/min_clear_m", clear_cfg);
  ph.param("min_clear", min_clear_, clear_cfg);
  ph.param("goal_tolerance", default_tol_, 0.6);
  // A request may not ask for more. 29 Nov: ~plan_home/max_goal_tolerance, else the mission
  // config's /nidar/return/planner/max_goal_tolerance_m, else 0.6 (the old fixed cap). The snapped
  // cell still has to meet min_clear_ and be reachable over known-free cells (nearestStrict).
  double max_tol_cfg = 0.6;
  ros::param::get("/nidar/return/planner/max_goal_tolerance_m", max_tol_cfg);
  ph.param("max_goal_tolerance", max_tol_, max_tol_cfg);
  ph.param("check_step", step_, 0.05);
  // Leaving the vehicle's own spot inside the band: known free with at least
  // max(relax_min_clear, clearance at the start - relax_margin).
  ph.param("relax_min_clear", relax_min_clear_, 0.32);
  ph.param("relax_margin", relax_margin_, 0.02);
  // Wall-clock budget for one request; centring and the second shortcut are skipped past it.
  ph.param("budget_s", budget_s_, 0.8);
  // Clearance probes look this far up/down (the vehicle flies level at z).
  ph.param("z_probe", z_probe_, 0.30);
  // Centring (0 = off): how far a point may move up the clearance field, the spacing it is
  // resampled at first, how far the clearance is probed, the clearance a re-shortcut may give
  // back, and how far along the path a re-shortcut may reach.
  ph.param("center_max_shift", center_max_shift_, 0.30);
  ph.param("center_resample", center_resample_, 0.30);
  ph.param("center_probe_r", center_probe_r_, 0.80);
  ph.param("center_tol", center_tol_, 0.05);
  ph.param("center_lookahead_m", center_lookahead_, 3.0);
  // 2026-11-27: repair of segments that fail re-verification, then one fine search over the
  // whole box; total_budget_s caps the whole call (the mission tree waits call_timeout_s).
  ph.param("repair_margin_m", repair_margin_m_, 1.0);
  ph.param("repair_budget_s", repair_budget_s_, 0.3);
  ph.param("fine_budget_s", fine_budget_s_, 1.5);
  ph.param("total_budget_s", total_budget_s_, 2.6);

  // This instance's A*: optimal (lambda_heu 1) with a 0.5 s budget (ROS time). The exploration
  // planner's A* (astar/... in algorithm.xml: lambda_heu 10000, 1 ms) is a different instance.
  defaultParam(ph, "astar/resolution_astar", 0.1);
  defaultParam(ph, "astar/lambda_heu", 1.0);
  defaultParam(ph, "astar/max_search_time", 0.5);
  // 300k nodes (~20 MB) covers the whole 36 x 16 m x 5-layer slab at 0.1 m (288k cells).
  defaultParam(ph, "astar/allocate_num", 300000);
  // How far a blocked start may be moved to the nearest admissible cell.
  defaultParam(ph, "astar/escape_radius", 0.5);
  ph.getParam("astar/resolution_astar", astar_res_);
  astar_.reset(new Astar);
  astar_->init(ph, env_);
  astar_->manage_escape_ = false;  // never touch the motion planner's escape zone
  astar_->planar_ = true;          // search the cruise plane only: the route that is flown
  astar_->allow_escape_ = false;   // and never stand on escape-zone cells inside the band
  double esc = 0.5;
  ph.getParam("astar/escape_radius", esc);
  relax_radius_ = esc + 2.0 * map_->getResolution();

  Eigen::Vector3d bmin, bmax;
  map_->getBox(bmin, bmax);
  if (z_cruise_ <= bmin.z() || z_cruise_ >= bmax.z())
    ROS_ERROR("[plan_home] z_cruise %.3f is outside the planning box z %.3f..%.3f: every request "
              "will return an empty plan.",
              z_cruise_, bmin.z(), bmax.z());

  srv_ = nh.advertiseService("/planning/plan_home", &PlanHomeService::callback, this);
  ROS_INFO("[plan_home] /planning/plan_home ready: frame %s, z %.2f, min_clear %.2f m, goal "
           "tolerance %.2f m, A* res %.2f lambda %.1f %.2f s, budget %.2f s, centring %.2f m.",
           frame_id_.c_str(), z_cruise_, min_clear_, default_tol_,
           astar_res_, astar_->lambda_heu_, astar_->max_search_time_, budget_s_,
           center_max_shift_);
}

PlanHomeService::~PlanHomeService() {
}

double PlanHomeService::clearance(const Eigen::Vector3d& pos, double r) {
  Eigen::Vector3i c;
  map_->posToIndex(pos, c);
  if (!map_->isInMap(c)) return 0.0;
  const int adr = map_->toAddress(c);
  auto it = clear_cache_.find(adr);
  if (it != clear_cache_.end()) {
    const double rad = it->second.first, val = it->second.second;
    // Exact (an obstacle was found inside the radius), or known to be at least r.
    if (val < rad - 1e-9 || rad >= r - 1e-9) return std::min(val, r);
  }
  // Rings outward in x/y (each ring's voxels are at least ring * res away), z within z_probe_:
  // stops as soon as no voxel closer than the best one found can remain.
  const double res = map_->getResolution();
  const int R = int(std::ceil(r / res - 1e-9));
  const int K = std::min(R, int(std::ceil(z_probe_ / res - 1e-9)));
  double best2 = r * r;
  for (int ring = 0; ring <= R; ++ring) {
    const double rmin = ring * res;
    if (rmin * rmin >= best2) break;
    for (int i = -ring; i <= ring; ++i)
      for (int j = -ring; j <= ring; ++j) {
        if (std::max(std::abs(i), std::abs(j)) != ring) continue;
        for (int k = -K; k <= K; ++k) {
          const double d2 = (i * i + j * j + k * k) * res * res;
          if (d2 >= best2) continue;
          const Eigen::Vector3i id(c(0) + i, c(1) + j, c(2) + k);
          if (map_->isInMap(id) && map_->getOccupancy(id) == SDFMap::OCCUPIED) best2 = d2;
        }
      }
  }
  const double v = std::sqrt(best2);
  clear_cache_[adr] = std::make_pair(r, v);
  return v;
}

bool PlanHomeService::freeOk(const Eigen::Vector3d& pos) {
  return map_->isInBox(pos) && map_->getOccupancy(pos) == SDFMap::FREE &&  // never UNKNOWN
      map_->getInflateOccupancy(pos) == 0;
}

bool PlanHomeService::strictOk(const Eigen::Vector3d& pos, double need) {
  return freeOk(pos) && clearance(pos, need) >= need - 1e-9;
}

bool PlanHomeService::astarOk(const Eigen::Vector3d& pos) {
  if (!map_->isInBox(pos) || map_->getOccupancy(pos) != SDFMap::FREE) return false;
  if (map_->getInflateOccupancy(pos) == 0) return true;
  // Inside the band: only while leaving the spot the vehicle occupies, and never tighter than
  // (nearly) where it already is.
  if ((pos - start_).norm() > relax_radius_) return false;
  const double need = std::max(relax_min_clear_, start_clear_ - relax_margin_);
  return clearance(pos, need) >= need - 1e-9;
}

bool PlanHomeService::segmentOk(const Eigen::Vector3d& a, const Eigen::Vector3d& b, bool strict,
                                double need) {
  const double len = (b - a).norm();
  const int n = std::max(1, int(std::ceil(len / step_)));
  for (int k = 0; k <= n; ++k) {
    const Eigen::Vector3d p = a + (b - a) * (double(k) / n);
    if (!(strict ? strictOk(p, need) : astarOk(p))) return false;
  }
  return true;
}

bool PlanHomeService::knownFreeSegment(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  const int n = std::max(1, int(std::ceil((b - a).norm() / step_)));
  for (int k = 0; k <= n; ++k) {
    const Eigen::Vector3d p = a + (b - a) * (double(k) / n);
    if (!map_->isInBox(p) || map_->getOccupancy(p) != SDFMap::FREE) return false;
  }
  return true;
}

bool PlanHomeService::nearestStrict(const Eigen::Vector3d& from, double radius,
                                    Eigen::Vector3d& out) {
  if (strictOk(from, min_clear_)) {
    out = from;
    return true;
  }
  const double res = map_->getResolution();
  const int rings = std::max(1, int(std::ceil(radius / res)));
  for (int r = 1; r <= rings; ++r) {
    double best = std::numeric_limits<double>::max();
    bool found = false;
    for (int i = -r; i <= r; ++i)
      for (int j = -r; j <= r; ++j) {
        if (std::max(std::abs(i), std::abs(j)) != r) continue;
        const Eigen::Vector3d c = from + res * Eigen::Vector3d(i, j, 0.0);
        const double d = (c - from).norm();
        if (d > radius || d >= best || !strictOk(c, min_clear_)) continue;
        if (!knownFreeSegment(from, c)) continue;  // never across a (thin) wall
        best = d;
        out = c;
        found = true;
      }
    if (found) return true;
  }
  return false;
}

namespace {
double segmentNeed(const std::vector<double>* need, size_t i, size_t j, double floor_v) {
  if (need == nullptr) return floor_v;
  double m = std::numeric_limits<double>::max();
  for (size_t k = i; k <= j; ++k) m = std::min(m, (*need)[k]);
  return std::max(floor_v, m);
}
}  // namespace

std::vector<size_t> PlanHomeService::shortcut(const Path& pts, const std::vector<double>* need,
                                              double lookahead_m) {
  std::vector<size_t> keep{ 0 };
  size_t i = 0;
  while (i + 1 < pts.size()) {
    size_t jmax = pts.size() - 1;
    if (lookahead_m > 0.0) {
      double l = 0.0;
      size_t j = i;
      while (j + 1 < pts.size() && l + (pts[j + 1] - pts[j]).norm() <= lookahead_m) {
        l += (pts[j + 1] - pts[j]).norm();
        ++j;
      }
      jmax = std::max(j, i + 1);
    }
    size_t next = i + 1;
    // Farthest visible node first: a blocked line fails at its first bad sample, so cheap.
    // Past the budget the remaining nodes are kept as they are.
    for (size_t j = jmax; j > i + 1 && !overBudget(); --j)
      if (segmentOk(pts[i], pts[j], true, segmentNeed(need, i, j, min_clear_))) {
        next = j;
        break;
      }
    keep.push_back(next);
    i = next;
  }
  return keep;
}

bool PlanHomeService::verify(const Path& pts, const std::vector<size_t>& keep,
                             const std::vector<double>* need) {
  for (size_t k = 0; k + 1 < keep.size(); ++k) {
    const size_t a = keep[k], b = keep[k + 1];
    const bool original = b == a + 1;
    if (!segmentOk(pts[a], pts[b], !original, segmentNeed(need, a, b, min_clear_))) return false;
  }
  return true;
}

PlanHomeService::Path PlanHomeService::centre(const Path& in) {
  Path pts = resample(in, center_resample_);
  const double res = map_->getResolution();
  const double s = std::sqrt(0.5);
  const double dirs[8][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 },
                              { s, s }, { s, -s }, { -s, s }, { -s, -s } };
  const int max_iter = 2 * int(std::ceil(center_max_shift_ / res));
  for (size_t k = 1; k + 1 < pts.size(); ++k) {
    if (overBudget()) return Path();
    const Eigen::Vector3d p0 = pts[k];
    if ((p0 - start_).norm() <= relax_radius_) continue;  // leaving the vehicle's spot: as is
    Eigen::Vector3d p = p0;
    double c = clearance(p, center_probe_r_);
    // Hill-climb the raw clearance in 0.05 m steps, never more than center_max_shift_ from
    // where the point started, only through known-free, non-inflated cells.
    for (int it = 0; it < max_iter; ++it) {
      Eigen::Vector3d best = p;
      double bc = c;
      for (const auto& d : dirs) {
        const Eigen::Vector3d q = p + res * Eigen::Vector3d(d[0], d[1], 0.0);
        if ((q - p0).norm() > center_max_shift_ + 1e-9 || !freeOk(q)) continue;
        const double cq = clearance(q, center_probe_r_);
        if (cq > bc + 1e-6) {
          best = q;
          bc = cq;
        }
      }
      if (bc <= c + 1e-6) break;
      p = best;
      c = bc;
    }
    pts[k] = p;
  }
  return pts;
}

std::pair<double, double> PlanHomeService::clearStats(const Path& pts) {
  double sum = 0.0, mn = std::numeric_limits<double>::max();
  int n = 0;
  for (size_t k = 0; k + 1 < pts.size(); ++k) {
    const int m = std::max(1, int(std::ceil((pts[k + 1] - pts[k]).norm() / step_)));
    for (int i = (k == 0 ? 0 : 1); i <= m; ++i) {
      const double c = clearance(pts[k] + (pts[k + 1] - pts[k]) * (double(i) / m),
                                 center_probe_r_);
      sum += c;
      mn = std::min(mn, c);
      ++n;
    }
  }
  if (n == 0) return std::make_pair(0.0, 0.0);
  return std::make_pair(sum / n, mn);
}

bool PlanHomeService::overBudget() const {
  return ros::WallTime::now() > deadline_;
}

PlanHomeService::Path PlanHomeService::resample(const Path& pts, double max_step) {
  Path out;
  if (pts.empty()) return out;
  out.push_back(pts[0]);
  for (size_t k = 0; k + 1 < pts.size(); ++k) {
    const int n = std::max(1, int(std::ceil((pts[k + 1] - pts[k]).norm() / max_step - 1e-9)));
    for (int i = 1; i <= n; ++i) out.push_back(pts[k] + (pts[k + 1] - pts[k]) * (double(i) / n));
  }
  return out;
}

double PlanHomeService::length(const Path& pts) {
  double l = 0.0;
  for (size_t k = 0; k + 1 < pts.size(); ++k) l += (pts[k + 1] - pts[k]).norm();
  return l;
}

bool PlanHomeService::gridSearch(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                                 double margin_m, Path& out, size_t* expanded) {
  out.clear();
  if (expanded) *expanded = 0;
  const double res = map_->getResolution();
  Eigen::Vector3i ia, ib;
  map_->posToIndex(Eigen::Vector3d(a.x(), a.y(), z_), ia);
  map_->posToIndex(Eigen::Vector3d(b.x(), b.y(), z_), ib);
  if (!map_->isInMap(ia) || !map_->isInMap(ib)) return false;
  // Window (x/y cell indices, inclusive), clipped to the planning box.
  Eigen::Vector3d bmin, bmax;
  map_->getBox(bmin, bmax);
  Eigen::Vector3d lo_p(bmin.x(), bmin.y(), z_), hi_p(bmax.x() - 1e-6, bmax.y() - 1e-6, z_);
  if (margin_m >= 0.0) {
    lo_p.x() = std::max(lo_p.x(), std::min(a.x(), b.x()) - margin_m);
    lo_p.y() = std::max(lo_p.y(), std::min(a.y(), b.y()) - margin_m);
    hi_p.x() = std::min(hi_p.x(), std::max(a.x(), b.x()) + margin_m);
    hi_p.y() = std::min(hi_p.y(), std::max(a.y(), b.y()) + margin_m);
  }
  Eigen::Vector3i lo, hi;
  map_->posToIndex(lo_p, lo);
  map_->posToIndex(hi_p, hi);
  for (int k = 0; k < 2; ++k) {
    lo[k] = std::min(lo[k], std::min(ia[k], ib[k]));
    hi[k] = std::max(hi[k], std::max(ia[k], ib[k]));
  }
  const int W = hi[0] - lo[0] + 1, H = hi[1] - lo[1] + 1;
  if (W <= 0 || H <= 0) return false;
  const int N = W * H;
  const int zc = ia[2];
  auto cellPos = [&](int cx, int cy) {
    Eigen::Vector3d p;
    map_->indexToPos(Eigen::Vector3i(cx, cy, zc), p);
    p.z() = z_;
    return p;
  };
  std::vector<float> g(N, std::numeric_limits<float>::infinity());
  std::vector<int> parent(N, -1);
  std::vector<signed char> ok(N, -1), closed(N, 0);
  auto id = [&](int cx, int cy) { return (cy - lo[1]) * W + (cx - lo[0]); };
  auto heur = [&](int cx, int cy) {
    const double dx = std::abs(cx - ib[0]), dy = std::abs(cy - ib[1]);
    return res * (std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy));
  };
  typedef std::pair<double, int> QE;  // (f, cell id)
  std::priority_queue<QE, std::vector<QE>, std::greater<QE> > open;
  const int s_id = id(ia[0], ia[1]), g_id = id(ib[0], ib[1]);
  g[s_id] = 0.0f;
  ok[s_id] = 1;  // the segment start: the vehicle / a verified path point stands there
  open.push(QE(heur(ia[0], ia[1]), s_id));
  const int dxs[8] = { 1, -1, 0, 0, 1, 1, -1, -1 }, dys[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
  size_t n_exp = 0;
  bool found = false;
  while (!open.empty()) {
    const int cur = open.top().second;
    open.pop();
    if (closed[cur]) continue;
    closed[cur] = 1;
    if (cur == g_id) {
      found = true;
      break;
    }
    if ((++n_exp & 255) == 0 && overBudget()) break;
    const int cx = lo[0] + cur % W, cy = lo[1] + cur / W;
    const Eigen::Vector3d cp = cellPos(cx, cy);
    for (int d = 0; d < 8; ++d) {
      const int nx = cx + dxs[d], ny = cy + dys[d];
      if (nx < lo[0] || nx > hi[0] || ny < lo[1] || ny > hi[1]) continue;
      const int nid = id(nx, ny);
      if (closed[nid]) continue;
      const Eigen::Vector3d np = cellPos(nx, ny);
      if (ok[nid] < 0) ok[nid] = astarOk(np) ? 1 : 0;
      if (!ok[nid]) continue;
      const float ng = g[cur] + float(d < 4 ? res : res * std::sqrt(2.0));
      if (ng >= g[nid]) continue;
      // The move itself, sampled exactly as verify() samples an A* segment.
      if (d >= 4 && !segmentOk(cp, np, false, 0.0)) continue;
      g[nid] = ng;
      parent[nid] = cur;
      open.push(QE(ng + heur(nx, ny), nid));
    }
  }
  if (expanded) *expanded = n_exp;
  if (!found) return false;
  std::vector<int> cells;
  for (int c = g_id; c >= 0; c = parent[c]) cells.push_back(c);
  std::reverse(cells.begin(), cells.end());
  out.push_back(Eigen::Vector3d(a.x(), a.y(), z_));
  // Cell centres, collinear runs merged (keep the cells where the direction changes).
  for (size_t k = 0; k < cells.size(); ++k) {
    if (k > 0 && k + 1 < cells.size()) {
      const int d1 = cells[k] - cells[k - 1], d2 = cells[k + 1] - cells[k];
      if (d1 == d2) continue;
    }
    const Eigen::Vector3d p = cellPos(lo[0] + cells[k] % W, lo[1] + cells[k] / W);
    if ((p - out.back()).norm() > 1e-6) out.push_back(p);
  }
  const Eigen::Vector3d be(b.x(), b.y(), z_);
  if ((be - out.back()).norm() > 1e-6) out.push_back(be);
  return out.size() >= 2;
}

PlanHomeService::Path PlanHomeService::repairSegments(const Path& raw, int* repaired) {
  if (repaired) *repaired = 0;
  Path out;
  if (raw.empty()) return out;
  out.push_back(raw[0]);
  for (size_t k = 0; k + 1 < raw.size(); ++k) {
    if (segmentOk(raw[k], raw[k + 1], false, 0.0)) {
      out.push_back(raw[k + 1]);
      continue;
    }
    Path local;
    if (overBudget() || !gridSearch(raw[k], raw[k + 1], repair_margin_m_, local, nullptr))
      return Path();
    for (size_t j = 1; j < local.size(); ++j) out.push_back(local[j]);
    if (repaired) ++*repaired;
  }
  return out;
}

bool PlanHomeService::shortcutOrSelf(const Path& pts, Path& out, std::string& used) {
  if (pts.size() < 2) return false;
  const std::vector<size_t> keep = shortcut(pts, nullptr, 0.0);
  if (verify(pts, keep, nullptr)) {
    out.clear();
    for (size_t k : keep) out.push_back(pts[k]);
    used = "shortcut";
    return true;
  }
  std::vector<size_t> all(pts.size());
  for (size_t k = 0; k < pts.size(); ++k) all[k] = k;
  if (verify(pts, all, nullptr)) {
    out = pts;
    used = "A*";
    return true;
  }
  return false;
}

bool PlanHomeService::callback(nav_msgs::GetPlan::Request& req,
                               nav_msgs::GetPlan::Response& res) {
  const ros::WallTime t0 = ros::WallTime::now();
  deadline_ = t0 + ros::WallDuration(budget_s_);
  res.plan.header.frame_id = frame_id_;
  res.plan.header.stamp = ros::Time::now();
  clear_cache_.clear();

  const auto& sp = req.start.pose.position;
  const auto& gp = req.goal.pose.position;
  if (!std::isfinite(sp.x) || !std::isfinite(sp.y) || !std::isfinite(gp.x) ||
      !std::isfinite(gp.y)) {
    ROS_WARN("[plan_home] non-finite start or goal: empty plan.");
    return true;
  }
  // The caller's flight height when it is inside the planning box, else z_cruise.
  Eigen::Vector3d bmin, bmax;
  map_->getBox(bmin, bmax);
  z_ = (std::isfinite(sp.z) && sp.z > bmin.z() && sp.z < bmax.z()) ? double(sp.z) : z_cruise_;
  start_ = Eigen::Vector3d(sp.x, sp.y, z_);
  const Eigen::Vector3d goal_req(gp.x, gp.y, z_);
  const double tol =
      std::min(max_tol_, req.tolerance > 0.0 ? double(req.tolerance) : default_tol_);
  const bool frozen = map_->isMapFrozen();

  if (!map_->isInBox(start_)) {
    ROS_WARN("[plan_home] start (%.2f, %.2f) is outside the planning box: empty plan.",
             start_.x(), start_.y());
    return true;
  }
  Eigen::Vector3d goal;
  if (!nearestStrict(goal_req, tol, goal)) {
    ROS_WARN("[plan_home] no known-free cell with %.2f m clearance within %.2f m of the goal "
             "(%.2f, %.2f): empty plan.",
             min_clear_, tol, goal_req.x(), goal_req.y());
    return true;
  }
  start_clear_ = clearance(start_, center_probe_r_);

  // A* keeps unsnapped node positions and indexes them by floor(): from a start lying on a cell
  // boundary, accumulated rounding makes neighbours collide with closed cells and the search
  // seals itself in (seen offline: start (2.0, -3.0) on the 0.1 m lattice). A start within 1%
  // of a cell edge is moved inside by at most 1 mm; the true start is put back in front below.
  Eigen::Vector3d origin, size;
  map_->getRegion(origin, size);
  const double ares = astar_res_;
  Eigen::Vector3d s0 = start_;
  for (int k = 0; k < 2; ++k) {
    const double f = (start_[k] - origin[k]) / ares;
    const double frac = f - std::floor(f);
    if (frac < 0.01) s0[k] += (0.01 - frac) * ares;
    if (frac > 0.99) s0[k] -= (frac - 0.99) * ares;
  }

  astar_->reset();
  const int r = astar_->search(s0, goal);
  const size_t expanded = astar_->getVisited().size();
  // 2026-11-27: the fine search over the whole box (map resolution), with its own wall-clock
  // budget capped by total_budget_s for the whole call. Used when the coarse A* found nothing
  // and when no coarse, centred or repaired path passed re-verification.
  auto fineSearch = [&](Path& fine_out, std::string& fine_used) {
    const double left = total_budget_s_ - (ros::WallTime::now() - t0).toSec();
    const double b = std::min(fine_budget_s_, left);
    if (b < 0.05) {
      ROS_WARN("[plan_home] fine search skipped: %.2f s of the %.2f s total budget left.",
               std::max(0.0, left), total_budget_s_);
      return false;
    }
    deadline_ = ros::WallTime::now() + ros::WallDuration(b);
    Path grid;
    size_t n_exp = 0;
    const ros::WallTime tf = ros::WallTime::now();
    const bool ok = gridSearch(start_, goal, -1.0, grid, &n_exp) &&
        shortcutOrSelf(grid, fine_out, fine_used);
    ROS_INFO("[plan_home] fine search (%.2f m cells, %.2f s budget): %s, %zu cells expanded, "
             "%.0f ms.",
             map_->getResolution(), b, ok ? "verified path" : "no verified path", n_exp,
             (ros::WallTime::now() - tf).toSec() * 1e3);
    return ok;
  };
  Path raw{ start_ };
  Path out;
  std::string used = "shortcut", stage = "coarse";
  bool base_ok = false;
  if (r != Astar::REACH_END) {
    ROS_WARN("[plan_home] A* found no path (%.2f, %.2f) -> (%.2f, %.2f), %zu cells expanded, "
             "%.0f ms%s: trying the fine search.",
             start_.x(), start_.y(), goal.x(), goal.y(), expanded,
             (ros::WallTime::now() - t0).toSec() * 1e3, frozen ? ", map FROZEN" : "");
    if (!fineSearch(out, used)) {
      ROS_WARN("[plan_home] A* found no path (%.2f, %.2f) -> (%.2f, %.2f), %zu cells expanded, "
               "%.0f ms%s: empty plan.",
               start_.x(), start_.y(), goal.x(), goal.y(), expanded,
               (ros::WallTime::now() - t0).toSec() * 1e3, frozen ? ", map FROZEN" : "");
      return true;
    }
    stage = "fine";
    base_ok = true;
    raw = out;
    // Centring below only with what is left of the whole call's budget.
    const ros::WallTime cap = t0 + ros::WallDuration(total_budget_s_);
    if (cap < deadline_) deadline_ = cap;
  } else {
    // The vehicle flies at the cruise height, so the path is checked and returned there.
    for (auto p : astar_->getPath()) {
      p.z() = z_;
      if (raw.empty() || (p - raw.back()).norm() > 1e-6) raw.push_back(p);
    }
    if (raw.size() < 2) raw.push_back(goal);
    std::vector<size_t> raw_idx(raw.size());
    for (size_t k = 0; k < raw.size(); ++k) raw_idx[k] = k;

    // Shortcut, then verify every segment again (0.05 m; A* itself only samples every 0.1 m).
    const std::vector<size_t> keep = shortcut(raw, nullptr, 0.0);
    for (size_t k : keep) out.push_back(raw[k]);
    base_ok = verify(raw, keep, nullptr);
    if (!base_ok && verify(raw, raw_idx, nullptr)) {
      ROS_WARN("[plan_home] shortcut path failed re-verification: using the A* path.");
      out = raw;
      used = "A*";
      base_ok = true;
    }
  }
  const double short_len = length(out);

  // Centring: away from the inflation edge, then a shortcut that keeps the clearance it gained.
  // It may also rescue a base path that clipped the inflation between A*'s 0.1 m samples; it is
  // only accepted after its own full verification.
  std::pair<double, double> before = clearStats(out);
  std::pair<double, double> after = before;
  bool centred = false;
  const bool late = overBudget();
  if (late) ROS_WARN("[plan_home] %.2f s budget spent before centring: not centred.", budget_s_);
  const Path dense = (center_max_shift_ > 0.0 && out.size() >= 2 && !late) ? centre(out) : Path();
  if (center_max_shift_ > 0.0 && !late && (dense.empty() || overBudget())) {
    ROS_WARN("[plan_home] %.2f s budget spent during centring: not centred.", budget_s_);
  } else if (!dense.empty()) {
    std::vector<double> need(dense.size());
    for (size_t k = 0; k < dense.size(); ++k)
      need[k] = clearance(dense[k], center_probe_r_) - center_tol_;
    const std::vector<size_t> keep_c = shortcut(dense, &need, center_lookahead_);
    Path cpath;
    for (size_t k : keep_c) cpath.push_back(dense[k]);
    if (!verify(dense, keep_c, &need)) {
      ROS_WARN("[plan_home] centred path failed re-verification%s.",
               base_ok ? ": keeping the un-centred path" : "");
    } else {
      const std::pair<double, double> c = clearStats(cpath);
      if (base_ok && c.second + 1e-6 < before.second) {
        ROS_WARN("[plan_home] centring lowered the minimum clearance %.2f -> %.2f m: keeping the "
                 "un-centred path.",
                 before.second, c.second);
      } else {
        out = cpath;
        after = c;
        used += "+centred";
        centred = true;
      }
    }
  }
  if (!base_ok && !centred) {
    // 2026-11-27: repair the failing A* segments on the map grid, else one fine search.
    int n_rep = 0;
    deadline_ = ros::WallTime::now() + ros::WallDuration(repair_budget_s_);
    const ros::WallTime cap = t0 + ros::WallDuration(total_budget_s_);
    if (cap < deadline_) deadline_ = cap;  // the repair also stays within the whole budget
    const Path rep = repairSegments(raw, &n_rep);
    std::string rep_used;
    Path rep_out;
    if (!rep.empty() && shortcutOrSelf(rep, rep_out, rep_used)) {
      ROS_WARN("[plan_home] coarse path failed re-verification: %d segment(s) repaired on the "
               "%.2f m grid.",
               n_rep, map_->getResolution());
      out = rep_out;
      used = rep_used;
      stage = "repaired";
      after = before = clearStats(out);
    } else {
      ROS_WARN("[plan_home] coarse path failed re-verification and the segment repair %s: "
               "trying the fine search.",
               rep.empty() ? "found no route" : "did not verify");
      Path fine_out;
      std::string fine_used;
      if (!fineSearch(fine_out, fine_used)) {
        ROS_WARN("[plan_home] no path passed re-verification at z %.2f (inflated or unknown "
                 "cells between A* samples): empty plan.",
                 z_);
        return true;
      }
      out = fine_out;
      used = fine_used;
      stage = "fine";
      after = before = clearStats(out);
    }
  }

  res.plan.poses.reserve(out.size());
  for (const auto& p : out) {
    geometry_msgs::PoseStamped ps;
    ps.header = res.plan.header;
    ps.pose.position.x = p.x();
    ps.pose.position.y = p.y();
    ps.pose.position.z = p.z();
    ps.pose.orientation.w = 1.0;
    res.plan.poses.push_back(ps);
  }
  ROS_INFO("[plan_home] (%.2f, %.2f) -> (%.2f, %.2f): %zu cells expanded, A* %.2f m, shortcut "
           "%.2f m, final (%s, stage %s) %.2f m, %zu waypoints, clearance mean/min %.2f/%.2f -> "
           "%.2f/%.2f m, %.0f ms%s%s",
           start_.x(), start_.y(), goal.x(), goal.y(), expanded, length(raw), short_len,
           used.c_str(), stage.c_str(), length(out), out.size(), before.first, before.second,
           after.first,
           after.second, (ros::WallTime::now() - t0).toSec() * 1e3,
           astar_->lastStartBlocked() ? ", start inside the band" : "",
           frozen ? ", map FROZEN" : "");
  return true;
}

}  // namespace fast_planner
