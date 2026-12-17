// 2026-11-17 smooth E offline check: runs the REAL BsplineOptimizer (bspline_optimizer.cpp is
// #included) the way FastPlannerManager::planExploreTraj calls it, on analytic 2D maps whose
// distance field mimics FUEL's ESDF (distance to the obstacles inflated by 0.40 m, 0 inside).
// No ROS master, no simulator. Questions:
//   (1) wall centring: how far from walls does the optimised trajectory run for
//       (dist0, ld_dist) = old (0.5, 10) versus candidates, in corridors, a door and a corner?
//   (2) pass-through: speed at the viewpoint when the leg ends on it versus continues past it.
#include <ros/ros.h>
#include <Eigen/Eigen>
#include <nlopt.hpp>
#include <thread>
#include <sstream>
#include <iostream>
#include <memory>
#include <plan_env/edt_environment.h>
#include <plan_env/sdf_map.h>
#include <active_perception/traj_visibility.h>
#include <bspline/non_uniform_bspline.h>
#include <poly_traj/polynomial_traj.h>
#define private public   // harness only: set BsplineOptimizer's members without a ROS master
#define protected public
#include "/home/developer/NIDAR/catkin_ws/src/fuel/fuel_planner/bspline_opt/src/bspline_optimizer.cpp"
#undef private
#undef protected
#include <bspline/non_uniform_bspline.h>
#include <poly_traj/polynomial_traj.h>
#include <cstdio>

using namespace fast_planner;
using Eigen::Vector3d;

struct Seg { Eigen::Vector2d a, b; };
static std::vector<Seg> g_walls;
static const double kInfl = 0.40;

static double rawDist(const Eigen::Vector2d& p) {
  double best = 1e9;
  for (auto& s : g_walls) {
    Eigen::Vector2d ab = s.b - s.a;
    double t = std::max(0.0, std::min(1.0, (p - s.a).dot(ab) / ab.squaredNorm()));
    best = std::min(best, (p - (s.a + t * ab)).norm());
  }
  return best;
}
static double esdf(const Vector3d& p) { return std::max(rawDist(p.head<2>()) - kInfl, 0.0); }

namespace fast_planner {
void EDTEnvironment::evaluateEDTWithGrad(const Eigen::Vector3d& pos, double, double& dist,
                                         Eigen::Vector3d& grad) {
  dist = esdf(pos);
  const double h = 0.05;  // ~ FUEL voxel scale: trilinear ESDF gradient
  grad = Vector3d((esdf(pos + Vector3d(h, 0, 0)) - esdf(pos - Vector3d(h, 0, 0))) / (2 * h),
                  (esdf(pos + Vector3d(0, h, 0)) - esdf(pos - Vector3d(0, h, 0))) / (2 * h), 0);
}
void SDFMap::getBox(Eigen::Vector3d& bmin, Eigen::Vector3d& bmax) {
  bmin = Vector3d(-50, -50, 0);
  bmax = Vector3d(50, 50, 3);
}
}  // namespace fast_planner

struct Result { double dmin, dmean, dur, vmax, v_at_view, short_m; };

static BsplineOptimizer::Ptr makeOpt(double dist0, double ld_dist) {
  BsplineOptimizer::Ptr o(new BsplineOptimizer);
  o->ld_smooth_ = 20.0; o->ld_dist_ = ld_dist; o->ld_feasi_ = 2.0; o->ld_start_ = 100.0;
  o->ld_end_ = 0.5; o->ld_guide_ = 1.5; o->ld_waypt_ = 0.3; o->ld_view_ = 0.0; o->ld_time_ = 1.0;
  o->ld_alt_ = 5.0; o->z_cruise_ = 1.24; o->dist0_ = dist0; o->max_vel_ = 0.6; o->max_acc_ = 0.3;
  o->dlmin_ = 0.1; o->wnl_ = 0.0; o->algorithm1_ = 15; o->algorithm2_ = 11;
  o->max_iteration_num_[0] = 2; o->max_iteration_num_[1] = 2000; o->max_iteration_num_[2] = 200;
  o->max_iteration_num_[3] = 200; o->max_iteration_time_[0] = 0.0001;
  o->max_iteration_time_[1] = 0.005; o->max_iteration_time_[2] = 0.003;
  o->max_iteration_time_[3] = 0.003; o->bspline_degree_ = 3;
  o->time_lb_ = -1.0;
  EDTEnvironment::Ptr env(new EDTEnvironment);
  static char dummy[16];
  env->sdf_map_ = std::shared_ptr<SDFMap>(reinterpret_cast<SDFMap*>(dummy), [](SDFMap*) {});
  o->setEnvironment(env);
  return o;
}

// Copy of FastPlannerManager::planExploreTraj (ctrl_pt_dist 0.35, max_vel 0.6).
static Result plan(const std::vector<Vector3d>& tour, Vector3d v0, double dist0, double ld,
                   const Vector3d* view = nullptr) {
  const double ctrl_pt_dist = 0.35, max_vel = 0.6;
  int n = tour.size();
  Eigen::MatrixXd pos(n, 3);
  for (int i = 0; i < n; ++i) pos.row(i) = tour[i];
  Eigen::VectorXd times(n - 1);
  for (int i = 0; i < n - 1; ++i) times(i) = (pos.row(i + 1) - pos.row(i)).norm() / (max_vel * 0.5);
  Vector3d zero(0, 0, 0);
  PolynomialTraj init;
  PolynomialTraj::waypointsTraj(pos, v0, zero, zero, zero, times, init);
  double duration = init.getTotalTime();
  int seg = std::max(8, int(init.getLength() / ctrl_pt_dist));
  double dt = duration / seg;
  std::vector<Vector3d> pts, der;
  for (double t = 0; t <= duration + 1e-4; t += dt) pts.push_back(init.evaluate(t, 0));
  der = {init.evaluate(0, 1), init.evaluate(duration, 1), init.evaluate(0, 2),
         init.evaluate(duration, 2)};
  Eigen::MatrixXd ctrl;
  NonUniformBspline::parameterizeToBspline(dt, pts, der, 3, ctrl);
  NonUniformBspline tmp(ctrl, 3, dt);
  std::vector<Vector3d> s, e;
  tmp.getBoundaryStates(2, 0, s, e);
  auto opt = makeOpt(dist0, ld);
  opt->setBoundaryStates(s, e);
  opt->optimize(ctrl, dt, BsplineOptimizer::NORMAL_PHASE | BsplineOptimizer::MINTIME, 1, 1);
  NonUniformBspline traj(ctrl, 3, dt);
  NonUniformBspline vel = traj.getDerivative();
  Result r{1e9, 0, traj.getTimeSum(), 0, -1, (traj.evaluateDeBoorT(traj.getTimeSum()) - tour.back()).norm()};
  int k = 0;
  double best_view = 1e9;
  for (double t = 0; t <= r.dur; t += 0.01, ++k) {
    Vector3d p = traj.evaluateDeBoorT(t);
    double d = rawDist(p.head<2>());
    r.dmin = std::min(r.dmin, d);
    r.dmean += d;
    double sp = vel.evaluateDeBoorT(t).head<2>().norm();
    r.vmax = std::max(r.vmax, sp);
    if (view && (p - *view).norm() < best_view) { best_view = (p - *view).norm(); r.v_at_view = sp; }
  }
  r.dmean /= k;
  return r;
}

static void corridorCase(const char* name, std::vector<Seg> walls, std::vector<Vector3d> tour,
                         Vector3d v0) {
  g_walls = walls;
  const double cfg[][2] = {{0.5, 10}, {0.6, 10}, {0.6, 15}, {0.6, 20}, {0.7, 20}, {0.5, 20}};
  for (auto& c : cfg) {
    // median over repeats (the optimiser is time-limited, so results vary slightly)
    std::vector<Result> rs;
    for (int i = 0; i < 7; ++i) rs.push_back(plan(tour, v0, c[0], c[1]));
    std::sort(rs.begin(), rs.end(), [](const Result& a, const Result& b) { return a.dmin < b.dmin; });
    Result r = rs[3];
    printf("%-34s dist0 %.1f ld_dist %4.0f | wall min %.3f mean %.3f m | dur %.2f s vmax %.2f "
           "end off %.2f m\n", name, c[0], c[1], r.dmin, r.dmean, r.dur, r.vmax, r.short_m);
  }
}

int main(int argc, char** argv) {
  ros::Time::init();
  using V2 = Eigen::Vector2d;
  const double z = 1.24;
  // (1) wall centring
  // 1.6 m corridor (walls y = +-0.8), A* path hugging the north wall at 0.45 m from it.
  corridorCase("corridor 1.6 m, path 0.45 m off wall",
               {{V2(-5, 0.8), V2(10, 0.8)}, {V2(-5, -0.8), V2(10, -0.8)}},
               {Vector3d(0, 0.35, z), Vector3d(1.5, 0.35, z), Vector3d(3, 0.35, z)},
               Vector3d(0.5, 0, 0));
  // 2.0 m corridor, path 0.5 m off the wall.
  corridorCase("corridor 2.0 m, path 0.50 m off wall",
               {{V2(-5, 1.0), V2(10, 1.0)}, {V2(-5, -1.0), V2(10, -1.0)}},
               {Vector3d(0, 0.5, z), Vector3d(1.5, 0.5, z), Vector3d(3, 0.5, z)},
               Vector3d(0.5, 0, 0));
  // 1.2 m corridor, centred path (cannot do better than 0.6 m).
  corridorCase("corridor 1.2 m, centred path",
               {{V2(-5, 0.6), V2(10, 0.6)}, {V2(-5, -0.6), V2(10, -0.6)}},
               {Vector3d(0, 0, z), Vector3d(1.5, 0, z), Vector3d(3, 0, z)}, Vector3d(0.5, 0, 0));
  // 1.0 m door in a wall at x = 1.5 (gap y in [-0.5, 0.5]), diagonal approach.
  corridorCase("door 1.0 m, diagonal through it",
               {{V2(1.5, 0.5), V2(1.5, 5)}, {V2(1.5, -0.5), V2(1.5, -5)}},
               {Vector3d(0, 0.6, z), Vector3d(1.5, 0.0, z), Vector3d(3, -0.6, z)},
               Vector3d(0.4, -0.2, 0));
  // 0.9 m door (narrowest the inflation 0.40 lets A* pass: 0.05 m each side).
  corridorCase("door 0.9 m, straight through it",
               {{V2(1.5, 0.45), V2(1.5, 5)}, {V2(1.5, -0.45), V2(1.5, -5)}},
               {Vector3d(0, 0.0, z), Vector3d(1.5, 0.0, z), Vector3d(3, 0.0, z)},
               Vector3d(0.5, 0, 0));
  // L corner of a 1.6 m corridor, path cutting the inner corner (0.45 m from it).
  corridorCase("corner 1.6 m, cut inner corner",
               {{V2(-5, 0.8), V2(2.2, 0.8)}, {V2(2.2, 0.8), V2(2.2, 6)},  // outer
                {V2(-5, -0.8), V2(3.8, -0.8)}, {V2(3.8, -0.8), V2(3.8, 6)}},
               {Vector3d(0, 0, z), Vector3d(2.2 + 0.32, 0.8 - 0.32 - 0.0, z) + Vector3d(0, -0.0, 0),
                Vector3d(3.0, 3.0, z)},
               Vector3d(0.5, 0, 0));
  // (2) pass-through, free space, view 1.2 m ahead, next view 1.5 m further with a 45 deg turn.
  g_walls = {{V2(-50, 40), V2(50, 40)}};
  Vector3d p0(0, 0, z), v1(1.2, 0, z), v2 = v1 + 1.5 * Vector3d(cos(M_PI / 4), sin(M_PI / 4), 0);
  for (double v0 : {0.0, 0.2, 0.5}) {
    Result end_on = plan({p0, 0.5 * (p0 + v1), v1}, Vector3d(v0, 0, 0), 0.5, 10, &v1);
    Result pass = plan({p0, v1, v2}, Vector3d(v0, 0, 0), 0.5, 10, &v1);
    printf("pass-through, start %.1f m/s: speed at the view: end-on-view %.2f m/s (dur %.2f s, "
           "ends %.2f m short), pass-through %.2f m/s (dur %.2f s, vmax %.2f)\n",
           v0, end_on.v_at_view, end_on.dur, end_on.short_m, pass.v_at_view, pass.dur, pass.vmax);
  }
  return 0;
}
