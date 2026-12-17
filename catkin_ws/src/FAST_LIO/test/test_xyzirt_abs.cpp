// lidar_type 5 (XYZIRT_ABS): PointCloud2 with an absolute per-point time, as rslidar_sdk (Airy) and
// HesaiLidar_ROS_2.0 (JT128) publish it. Checks the scan start, the per-point offsets, NaN and
// blind rejection, decimation, and that a padded layout loads the same as the drivers' packed one.
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/PointCloud2.h>

#include "../src/preprocess.h"

namespace {

struct Pt { float x, y, z, intensity; uint16_t ring; double t; };

void addField(sensor_msgs::PointCloud2 &m, const char *name, uint32_t offset, uint8_t type)
{
  sensor_msgs::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = type;
  f.count = 1;
  m.fields.push_back(f);
}

// point_step 26 = the drivers' packed layout (x 0, y 4, z 8, intensity 12, ring 16, timestamp 18);
// 32 = the same fields with padding, as a driver built with an aligned struct would send.
sensor_msgs::PointCloud2::Ptr makeCloud(const std::vector<Pt> &pts, uint32_t step, double header_t)
{
  sensor_msgs::PointCloud2::Ptr m(new sensor_msgs::PointCloud2);
  const uint32_t ts_off = step == 26 ? 18 : 24;
  addField(*m, "x", 0, sensor_msgs::PointField::FLOAT32);
  addField(*m, "y", 4, sensor_msgs::PointField::FLOAT32);
  addField(*m, "z", 8, sensor_msgs::PointField::FLOAT32);
  addField(*m, "intensity", 12, sensor_msgs::PointField::FLOAT32);
  addField(*m, "ring", 16, sensor_msgs::PointField::UINT16);
  addField(*m, "timestamp", ts_off, sensor_msgs::PointField::FLOAT64);
  m->header.stamp = ros::Time(header_t);
  m->header.frame_id = "lidar_frame";
  m->height = 1;
  m->width = pts.size();
  m->point_step = step;
  m->row_step = step * pts.size();
  m->is_bigendian = false;
  m->is_dense = false;
  m->data.assign(m->row_step, 0);
  for (size_t i = 0; i < pts.size(); ++i)
  {
    uint8_t *d = &m->data[i * step];
    std::memcpy(d + 0, &pts[i].x, 4);
    std::memcpy(d + 4, &pts[i].y, 4);
    std::memcpy(d + 8, &pts[i].z, 4);
    std::memcpy(d + 12, &pts[i].intensity, 4);
    std::memcpy(d + 16, &pts[i].ring, 2);
    std::memcpy(d + ts_off, &pts[i].t, 8);
  }
  return m;
}

Preprocess makePre(int filter, double blind)
{
  Preprocess p;
  p.lidar_type = XYZIRT_ABS;
  p.point_filter_num = filter;
  p.blind = blind;
  p.time_unit = US;
  return p;
}

const double T0 = 1700000000.25;   // epoch seconds: ms offsets must survive the large base

}  // namespace

TEST(XyzirtAbs, OffsetsFromTheEarliestPointNotTheHeader)
{
  // Out of time order, and the header says the LAST point (rslidar ts_first_point false).
  std::vector<Pt> pts = {
      {2, 0, 0, 10, 0, T0 + 0.050},
      {0, 2, 0, 20, 1, T0 + 0.000},
      {0, 0, 2, 30, 2, T0 + 0.099},
  };
  Preprocess p = makePre(1, 0.2);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  p.process(makeCloud(pts, 26, T0 + 0.099), out);
  ASSERT_EQ(out->size(), 3u);
  EXPECT_NEAR(p.scan_t0, T0, 1e-9);
  EXPECT_NEAR(out->points[0].curvature, 50.0, 1e-3);
  EXPECT_NEAR(out->points[1].curvature, 0.0, 1e-3);
  EXPECT_NEAR(out->points[2].curvature, 99.0, 1e-3);
  EXPECT_FLOAT_EQ(out->points[1].y, 2.0f);
  EXPECT_FLOAT_EQ(out->points[2].intensity, 30.0f);
}

TEST(XyzirtAbs, PaddedLayoutLoadsTheSame)
{
  std::vector<Pt> pts = {{1, 2, 3, 40, 7, T0 + 0.010}, {3, 2, 1, 50, 8, T0 + 0.030}};
  Preprocess a = makePre(1, 0.2), b = makePre(1, 0.2);
  PointCloudXYZI::Ptr oa(new PointCloudXYZI), ob(new PointCloudXYZI);
  a.process(makeCloud(pts, 26, T0), oa);
  b.process(makeCloud(pts, 32, T0), ob);
  ASSERT_EQ(oa->size(), 2u);
  ASSERT_EQ(ob->size(), 2u);
  for (size_t i = 0; i < 2; ++i)
  {
    EXPECT_FLOAT_EQ(oa->points[i].x, ob->points[i].x);
    EXPECT_FLOAT_EQ(oa->points[i].curvature, ob->points[i].curvature);
  }
  EXPECT_NEAR(a.scan_t0, T0 + 0.010, 1e-9);
  EXPECT_NEAR(oa->points[1].curvature, 20.0, 1e-3);
}

TEST(XyzirtAbs, DropsNanAndBlindPoints)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<Pt> pts = {
      {nan, 0, 0, 1, 0, T0},           // NaN: dropped, but its time may still set nothing wrong
      {0.1f, 0, 0, 1, 0, T0 + 0.01},   // inside blind 0.2
      {1, 0, 0, 1, 0, T0 + 0.02},
  };
  Preprocess p = makePre(1, 0.2);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  p.process(makeCloud(pts, 26, T0), out);
  ASSERT_EQ(out->size(), 1u);
  EXPECT_FLOAT_EQ(out->points[0].x, 1.0f);
  EXPECT_NEAR(out->points[0].curvature, 20.0, 1e-3);
}

TEST(XyzirtAbs, DecimatesByIndex)
{
  std::vector<Pt> pts;
  for (int i = 0; i < 20; ++i) pts.push_back({1.0f + i, 0, 0, 1, uint16_t(i % 4), T0 + 0.001 * i});
  Preprocess p = makePre(5, 0.2);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  p.process(makeCloud(pts, 26, T0), out);
  ASSERT_EQ(out->size(), 4u);   // indices 0, 5, 10, 15
  EXPECT_FLOAT_EQ(out->points[3].x, 16.0f);
  EXPECT_NEAR(out->points[3].curvature, 15.0, 1e-3);
}

TEST(XyzirtAbs, EmptyCloudKeepsTheHeaderTime)
{
  Preprocess p = makePre(1, 0.2);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  p.process(makeCloud({}, 26, T0 + 1.0), out);
  EXPECT_EQ(out->size(), 0u);
  EXPECT_NEAR(p.scan_t0, T0 + 1.0, 1e-9);
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
