// Escape zone (SDFMap::setEscapeZone + Astar::search), 2026-10-22.
//
// Reproduces run 20261022_093342 on a synthetic map: a 1.0 m corridor whose north wall juts in
// to leave a 0.80 m pinch. With obstacles_inflation 0.40 the pinch has no admissible voxel, and
// the vehicle is standing inside it, 0.2 m from its back end and 0.5 m from its front. The old
// behaviour nudged the start to the nearest admissible cell -- behind the pinch -- and found no
// path; the escape zone must plan straight through, never tighter than where the vehicle stands.
#include <gtest/gtest.h>
#include <ros/ros.h>
#include <path_searching/astar2.h>
#include <plan_env/edt_environment.h>
#include <plan_env/sdf_map.h>

namespace fast_planner {
class SDFMapTestAccess {
public:
  static void inflate(SDFMap& m) { m.clearAndInflateLocalMap(); }
};
}  // namespace fast_planner

using namespace fast_planner;
using Eigen::Vector3d;

namespace {
const double kRes = 0.1;

struct World {
  SDFMap::Ptr map;
  EDTEnvironment::Ptr env;
};

void setParams(ros::NodeHandle& nh) {
  nh.setParam("sdf_map/resolution", kRes);
  nh.setParam("sdf_map/map_size_x", 16.0);  // corridor ends well inside the map
  nh.setParam("sdf_map/map_size_y", 12.0);
  nh.setParam("sdf_map/map_size_z", 4.0);
  nh.setParam("sdf_map/ground_height", -1.0);
  nh.setParam("sdf_map/obstacles_inflation", 0.4);
  nh.setParam("sdf_map/local_bound_inflate", 0.5);
  nh.setParam("sdf_map/local_map_margin", 50);
  nh.setParam("sdf_map/default_dist", 5.0);
  nh.setParam("sdf_map/optimistic", false);
  nh.setParam("sdf_map/signed_dist", false);
  nh.setParam("sdf_map/max_ray_length", 5.0);
  nh.setParam("sdf_map/virtual_ceil_height", -0.1);
  nh.setParam("sdf_map/box_min_x", -1.0);
  nh.setParam("sdf_map/box_min_y", -2.0);
  nh.setParam("sdf_map/box_min_z", 1.1);
  nh.setParam("sdf_map/box_max_x", 7.0);
  nh.setParam("sdf_map/box_max_y", 2.0);
  nh.setParam("sdf_map/box_max_z", 1.6);
  nh.setParam("astar/resolution_astar", 0.2);
  nh.setParam("astar/lambda_heu", 1.0);
  nh.setParam("astar/allocate_num", 200000);
  nh.setParam("astar/max_search_time", 5.0);
}

// Wall points: south face y=-0.5 and north face y=+0.5 along x in [0, 6], except that the
// north wall juts in to y=+0.30 for x in [2.0, 2.6] (the pinch). Points sit half a voxel
// inside the wall so each face lands in the voxel it belongs to.
pcl::PointCloud<pcl::PointXYZ> walls() {
  pcl::PointCloud<pcl::PointXYZ> pc;
  for (double x = 0.0; x <= 6.0 + 1e-6; x += 0.05)
    for (double z = 0.95; z <= 1.75 + 1e-6; z += 0.05) {
      pc.push_back(pcl::PointXYZ(x, -0.55, z));
      const bool pinch = x >= 2.0 - 1e-6 && x <= 2.6 + 1e-6;
      pc.push_back(pcl::PointXYZ(x, pinch ? 0.35 : 0.55, z));
    }
  return pc;
}

World build() {
  ros::NodeHandle nh("~");
  setParams(nh);
  World w;
  w.map.reset(new SDFMap);
  w.map->initMap(nh);
  w.env.reset(new EDTEnvironment);
  w.env->setMap(w.map);
  const auto pc = walls();
  // Sweep cameras along the corridor so every interior voxel is observed free, several times
  // so wall voxels clear the occupancy threshold.
  for (int rep = 0; rep < 6; ++rep)
    for (double x = 0.0; x <= 6.0 + 1e-6; x += 0.25)
      for (double y : { -0.1, 0.1 })
        for (double z : { 1.15, 1.35, 1.55 }) {
          w.map->inputPointCloud(pc, pc.size(), Vector3d(x, y, z));
          SDFMapTestAccess::inflate(*w.map);

        }
  return w;
}

World& world() {
  static World w = build();
  return w;
}

std::unique_ptr<Astar> makeAstar(bool escape, double zone_radius = 1.0) {
  ros::NodeHandle nh("~");
  nh.setParam("astar/escape_zone_radius", zone_radius);
  std::unique_ptr<Astar> a(new Astar);
  a->init(nh, world().env);
  a->manage_escape_ = escape;
  return a;
}

const Vector3d kStartInPinch(2.15, -0.10, 1.35);  // 0.2 m from the pinch's back end
const Vector3d kGoal(5.0, 0.0, 1.35);             // beyond the pinch
const Vector3d kStartFree(1.0, 0.0, 1.35);        // in the corridor, before the pinch
}  // namespace

TEST(AstarEscape, MapReproducesTheTrap) {
  auto& m = *world().map;
  EXPECT_EQ(m.getOccupancy(Vector3d(1.0, -0.55, 1.35)), SDFMap::OCCUPIED);
  EXPECT_EQ(m.getOccupancy(Vector3d(2.3, 0.35, 1.35)), SDFMap::OCCUPIED);
  EXPECT_EQ(m.getOccupancy(kStartInPinch), SDFMap::FREE);
  EXPECT_EQ(m.getInflateOccupancy(kStartInPinch), 1) << "start must be inside the inflated band";
  EXPECT_EQ(m.getInflateOccupancy(kGoal), 0);
  // The pinch has no voxel outside the inflation at any y.
  for (double y = -0.45; y <= 0.25; y += 0.1)
    EXPECT_EQ(m.getInflateOccupancy(Vector3d(2.3, y, 1.35)), 1) << "y=" << y;
}

TEST(AstarEscape, OldNudgeFailsLikeRun10) {
  auto a = makeAstar(false);
  a->reset();
  EXPECT_EQ(a->search(kStartInPinch, kGoal), Astar::NO_PATH);
  EXPECT_TRUE(a->lastStartBlocked());
  EXPECT_FALSE(a->lastUsedEscape());
}

TEST(AstarEscape, EscapePlansThroughThePinch) {
  auto a = makeAstar(true);
  a->reset();
  ASSERT_EQ(a->search(kStartInPinch, kGoal), Astar::REACH_END);
  EXPECT_TRUE(a->lastStartBlocked());
  EXPECT_TRUE(a->lastUsedEscape());
  auto& m = *world().map;
  ASSERT_TRUE(m.escapeZoneActive());
  const auto path = a->getPath();
  ASSERT_GE(path.size(), 2u);
  EXPECT_LT((path.front() - kStartInPinch).norm(), 1e-6) << "path must start at the vehicle";
  EXPECT_LT((path.back() - kGoal).norm(), 0.35);
  // Every point along the path (0.05 m steps) is either outside the inflation or passable in
  // the zone -- the same test checkTrajCollision applies -- and never closer to a wall than
  // the vehicle already was (0.40 m here, clamped to 0.35 m).
  const double have = m.getRawClearance(kStartInPinch, 1.0);
  double min_clear = 1e9;
  for (size_t i = 1; i < path.size(); ++i) {
    const Vector3d d = path[i] - path[i - 1];
    const int n = std::max(1, int(std::ceil(d.norm() / 0.05)));
    for (int k = 0; k <= n; ++k) {
      const Vector3d p = path[i - 1] + d * (double(k) / n);
      EXPECT_TRUE(m.getInflateOccupancy(p) == 0 || m.isEscapePassable(p))
          << "point " << p.transpose() << " is neither free nor escape-passable";
      min_clear = std::min(min_clear, m.getRawClearance(p, 1.0));
    }
  }
  EXPECT_GE(min_clear, std::min(have, 0.35) - 1e-6);
  ROS_INFO("escape path: %zu points, start clearance %.2f m, min clearance %.2f m", path.size(),
           have, min_clear);
}

TEST(AstarEscape, FreeStartClearsTheZoneAndRespectsTheMap) {
  auto a = makeAstar(true);
  a->reset();
  a->search(kStartInPinch, kGoal);  // leaves a zone behind
  ASSERT_TRUE(world().map->escapeZoneActive());
  a->reset();
  // From free space the pinch is still closed: the zone only lets a vehicle leave a spot it
  // already occupies, it does not relax the map for anybody else.
  EXPECT_EQ(a->search(kStartFree, kGoal), Astar::NO_PATH);
  EXPECT_FALSE(a->lastStartBlocked());
  EXPECT_FALSE(world().map->escapeZoneActive()) << "a free start must clear the zone";
  // And an ordinary reachable goal is unaffected.
  a->reset();
  EXPECT_EQ(a->search(kStartFree, Vector3d(0.2, 0.0, 1.35)), Astar::REACH_END);
}

TEST(AstarEscape, ZoneRejectsTightCellsAndExpires) {
  auto& m = *world().map;
  m.setEscapeZone(kStartInPinch, 1.0, 0.35, 0.3);
  // In the pinch row closest to the protrusion: 0.30 m from the wall voxel -> not passable.
  EXPECT_FALSE(m.isEscapePassable(Vector3d(2.3, 0.0, 1.35)));
  // Outside the radius -> not passable even if clear.
  EXPECT_FALSE(m.isEscapePassable(Vector3d(4.0, -0.05, 1.35)));
  EXPECT_TRUE(m.isEscapePassable(Vector3d(2.3, -0.10, 1.35)));
  ros::WallDuration(0.4).sleep();
  EXPECT_FALSE(m.escapeZoneActive()) << "zone must expire after its ttl";
  EXPECT_FALSE(m.isEscapePassable(Vector3d(2.3, -0.10, 1.35)));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_astar_escape");
  return RUN_ALL_TESTS();
}
