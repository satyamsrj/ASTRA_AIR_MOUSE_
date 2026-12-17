// Offline check of PlanHomeService on a synthetic map (private rosmaster, no sim).
#include <ros/ros.h>
#include <nav_msgs/GetPlan.h>
#include <exploration_manager/plan_home_service.h>
#include <plan_env/edt_environment.h>
#include <plan_env/sdf_map.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <unistd.h>
namespace fast_planner { class SDFMapTestAccess { public: static void inflate(SDFMap& m) { m.clearAndInflateLocalMap(); }
  // Mark a square (all z) unknown again, as if never observed.
  static void unknown(SDFMap& m, double x0, double y0, double x1, double y1) {
    for (double x = x0; x <= x1; x += 0.025) for (double y = y0; y <= y1; y += 0.025) for (double z = 0.4; z <= 2.2; z += 0.025) {
      Eigen::Vector3i id; m.posToIndex(Eigen::Vector3d(x, y, z), id); if (!m.isInMap(id)) continue;
      m.md_->occupancy_buffer_[m.toAddress(id)] = m.mp_->clamp_min_log_ - m.mp_->unknown_flag_; } } }; }
using namespace fast_planner; using Eigen::Vector3d;

static SDFMap::Ptr g_map;
static int g_fail = 0;
void wallSeg(pcl::PointCloud<pcl::PointXYZ>& pc, double x0, double y0, double x1, double y1) {
  double L = std::hypot(x1 - x0, y1 - y0); int n = std::max(1, int(L / 0.025));
  for (int i = 0; i <= n; ++i) for (double z = 0.95; z <= 1.75; z += 0.05)
    pc.push_back(pcl::PointXYZ(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, z));
}
size_t plan(double sx, double sy, double gx, double gy, double tol, const char* name, bool expect_path) {
  nav_msgs::GetPlan q;
  q.request.start.pose.position.x = sx; q.request.start.pose.position.y = sy; q.request.start.pose.position.z = 1.24;
  q.request.goal.pose.position.x = gx; q.request.goal.pose.position.y = gy; q.request.tolerance = tol;
  if (!ros::service::call("/planning/plan_home", q)) { printf("%s: CALL FAILED\n", name); ++g_fail; return 0; }
  auto& P = q.response.plan.poses;
  double mn = 9, len = 0; int bad = 0;
  for (size_t k = 0; k + 1 < P.size(); ++k) {
    Vector3d A(P[k].pose.position.x, P[k].pose.position.y, P[k].pose.position.z), B(P[k+1].pose.position.x, P[k+1].pose.position.y, P[k+1].pose.position.z);
    len += (B - A).norm();
    int n = std::ceil((B - A).norm() / 0.02);
    for (int i = 0; i <= n; ++i) {
      Vector3d X = A + (B - A) * (double(i) / std::max(n, 1));
      bool near_start = (X - Vector3d(sx, sy, 1.24)).norm() < 0.6;
      if (!g_map->isInBox(X) || g_map->getOccupancy(X) != SDFMap::FREE || (!near_start && g_map->getInflateOccupancy(X))) ++bad;
      if (!near_start) mn = std::min(mn, g_map->getRawClearance(X, 1.0));
    }
  }
  bool ok = (P.size() > 0) == expect_path && bad == 0;
  if (!ok) ++g_fail;
  printf("%-34s %s: %zu poses, %.2f m, bad %d, min clr %.2f\n", name, ok ? "OK  " : "FAIL", P.size(), len, bad, P.empty() ? 0.0 : mn);
  return P.size();
}
int main(int argc, char** argv) {
  setvbuf(stdout, NULL, _IONBF, 0);
  ros::init(argc, argv, "phcheck"); ros::NodeHandle nh("~");
  nh.setParam("sdf_map/resolution", 0.05); nh.setParam("sdf_map/map_size_x", 20.0);
  nh.setParam("sdf_map/map_size_y", 20.0); nh.setParam("sdf_map/map_size_z", 2.0);
  nh.setParam("sdf_map/ground_height", 0.3); nh.setParam("sdf_map/obstacles_inflation", 0.4);
  nh.setParam("sdf_map/local_bound_inflate", 0.5); nh.setParam("sdf_map/local_map_margin", 50);
  nh.setParam("sdf_map/default_dist", 5.0); nh.setParam("sdf_map/optimistic", false);
  nh.setParam("sdf_map/signed_dist", false); nh.setParam("sdf_map/max_ray_length", 8.0);
  nh.setParam("sdf_map/virtual_ceil_height", -0.1);
  nh.setParam("sdf_map/box_min_x", -0.2); nh.setParam("sdf_map/box_min_y", -4.2); nh.setParam("sdf_map/box_min_z", 1.095);
  nh.setParam("sdf_map/box_max_x", 8.2); nh.setParam("sdf_map/box_max_y", 4.2); nh.setParam("sdf_map/box_max_z", 1.595);
  nh.setParam("map_ros/frame_id", std::string("camera_init"));
  nh.setParam("plan_home/max_goal_tolerance", 1.0);  // so the thin-wall case tests line of sight, not the clamp
  g_map.reset(new SDFMap); g_map->initMap(nh);
  EDTEnvironment::Ptr env(new EDTEnvironment); env->setMap(g_map);
  // 8 x 8 room; wall x=4 from y=-4 to 1 (gap above); wall x=5.5 from y=-1.5 to 2.5 (1.5 m
  // corridor between them); a 0.6 m slot between thin walls x=6.5 and x=7.1 (y -4..-2);
  // a closed 1.2 m pillar at x 1..2.2, y 1..2.2 (its inside stays unknown).
  pcl::PointCloud<pcl::PointXYZ> pc;
  wallSeg(pc, 0, -4, 8, -4); wallSeg(pc, 8, -4, 8, 4); wallSeg(pc, 8, 4, 0, 4); wallSeg(pc, 0, 4, 0, -4);
  wallSeg(pc, 4, -4, 4, 1.0); wallSeg(pc, 5.5, -1.5, 5.5, 2.5);
  wallSeg(pc, 6.5, -4, 6.5, -2.0); wallSeg(pc, 7.1, -4, 7.1, -2.0);
  wallSeg(pc, 1.0, 1.0, 2.2, 1.0); wallSeg(pc, 2.2, 1.0, 2.2, 2.2); wallSeg(pc, 2.2, 2.2, 1.0, 2.2); wallSeg(pc, 1.0, 2.2, 1.0, 1.0);
  for (int rep = 0; rep < 2; ++rep)
    for (double x = 0.75; x <= 7.5; x += 0.5) for (double y = -3.25; y <= 3.5; y += 0.5) {
      if (x > 0.9 && x < 2.3 && y > 0.9 && y < 2.3) continue;  // no camera inside the pillar
      for (double z : {1.15, 1.35, 1.55}) { g_map->inputPointCloud(pc, pc.size(), Vector3d(x, y, z)); SDFMapTestAccess::inflate(*g_map); }
    }
  SDFMapTestAccess::unknown(*g_map, 1.15, -1.15, 1.45, -0.85);
  PlanHomeService svc(nh, env);
  ros::AsyncSpinner sp(1); sp.start();
  printf("unknown patch occupancy %d (0 = unknown)\n", g_map->getOccupancy(Vector3d(1.3, -1.0, 1.24)));

  plan(2.0, -3.0, 2.0, 3.0, 0.6, "same room", true);
  plan(2.0, -3.0, 4.8, 2.5, 0.6, "over the wall end", true);
  plan(2.0, -3.0, 4.8, -3.0, 0.6, "down the 1.5 m corridor", true);
  plan(2.0, -3.0, 7.6, -3.0, 0.6, "far side (corridor + under 5.5)", true);
  plan(2.0, -3.0, 7.3, 3.3, 0.6, "far corner", true);
  plan(2.0, -3.0, 3.75, -2.0, 0.6, "goal in the band: snapped", true);
  // Thin-wall snap: goal 0.1 m from the x=7.1 wall inside the 0.6 m slot. Every strict cell
  // within 1.0 m is across a wall; the old snap would pick one there.
  plan(5.0, -3.0, 7.0, -3.0, 1.0, "thin-wall goal: no snap across", false);
  // Unknown start (a 0.3 m patch never observed): must not plan out of unknown space (the old
  // relaxed start rule accepted any non-occupied sample there).
  plan(1.3, -1.0, 2.0, -3.0, 0.6, "start in unknown space", false);
  // Start inside the band next to the pillar (known free): escapes.
  plan(1.3, 0.62, 2.0, -3.0, 0.6, "start inside the band", true);
  // An exploration escape zone active over the x=4 wall band: plan_home must ignore it.
  g_map->setEscapeZone(Vector3d(4.0, -2.0, 1.24), 1.5, 0.0, 100.0);
  printf("escape zone active %d, band cell passable %d\n", g_map->escapeZoneActive(), g_map->isEscapePassable(Vector3d(3.75, -2.0, 1.24)));
  plan(3.2, -2.0, 4.8, -2.0, 0.6, "escape zone set: ignored", true);
  printf("RESULT: %s (%d failures)\n", g_fail ? "FAIL" : "PASS", g_fail);
  sp.stop(); fflush(stdout); _exit(g_fail ? 1 : 0);
}
