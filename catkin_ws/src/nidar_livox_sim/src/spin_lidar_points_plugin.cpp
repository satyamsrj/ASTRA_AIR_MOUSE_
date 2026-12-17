/*
 * Spinning multi-ring LiDAR for Gazebo Classic (2026-10-23): the RoboSense Airy (96 rings,
 * 0..+90 deg) and the Hesai JT128 (128 rings, about -4.5..+90.5 deg), published the way their
 * ROS 1 drivers publish them (rslidar_sdk with POINT_TYPE XYZIRT, HesaiLidar_ROS_2.0):
 *
 *   sensor_msgs/PointCloud2, one message per revolution (frame_rate), fields packed 26 bytes:
 *     x y z intensity  FLOAT32   (offsets 0 4 8 12)
 *     ring             UINT16    (16)
 *     timestamp        FLOAT64   (18)  absolute seconds (sim time here), per point
 *   header.stamp = the frame's first point (rslidar ts_first_point true; Hesai's frame start).
 *
 * Points are emitted column by column (all rings of one azimuth, then the next), the order the
 * real drivers use, so FAST-LIO's index decimation behaves as it will on hardware.
 *
 * MOTION DISTORTION IS REAL, as in the Mid-360 plugin: a revolution is cast in batches at the
 * sensor's update rate, each batch a contiguous slice of azimuth cast from the vehicle's pose at
 * that instant and stamped with that time.
 *
 * DENSITY. The real sensors fire ~0.86 M (Airy 96) and 1.15 M (JT128) points/s. ODE ray casting
 * at that rate would slow the whole simulation, so ring_stride and columns thin the pattern
 * (every ring_stride-th ring keeps its real elevation and ring index). The geometry, the field
 * of view and the timing are the real ones; only the density is lower.
 *
 * Ray casting uses Livox's LivoxOdeMultiRayShape (MIT, LICENSE.livox). Requires the sensor's
 * own <pose> to be identity: put the mount pose on the link.
 */
#include <cmath>
#include <cstring>
#include <random>
#include <vector>

#include <gazebo/physics/physics.hh>
#include <gazebo/plugins/RayPlugin.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <ignition/math/Vector3.hh>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include "nidar_livox_sim/livox_ode_multiray_shape.h"

namespace gazebo {

class SpinLidarPointsPlugin : public RayPlugin {
 public:
  void Load(sensors::SensorPtr _parent, sdf::ElementPtr _sdf) override {
    RayPlugin::Load(_parent, _sdf);
    sensor_ = _parent;
    auto get = [&](const char* k, double def) { return _sdf->HasElement(k) ? _sdf->Get<double>(k) : def; };
    auto gets = [&](const char* k, const std::string& def) {
      return _sdf->HasElement(k) ? _sdf->Get<std::string>(k) : def;
    };
    topic_ = gets("topic", "/lidar_points");
    frame_id_ = gets("frame_id", "lidar_frame");
    const int rings = static_cast<int>(get("rings", 128));
    const double el_min = get("el_min_deg", -4.5) * M_PI / 180.0;
    const double el_max = get("el_max_deg", 90.5) * M_PI / 180.0;
    const int stride = std::max(1, static_cast<int>(get("ring_stride", 1)));
    columns_ = std::max(1, static_cast<int>(get("columns", 900)));
    const double frame_rate = get("frame_rate", 10.0);
    min_range_ = get("min_range", 0.1);
    max_range_ = get("max_range", 60.0);
    noise_ = get("range_noise", 0.02);
    ang_noise_ = get("angular_noise_deg", 0.05) * M_PI / 180.0;
    rng_.seed(static_cast<unsigned>(get("seed", 2)));

    for (int r = 0; r < rings; r += stride) {
      ring_id_.push_back(static_cast<uint16_t>(r));
      ring_el_.push_back(rings > 1 ? el_min + (el_max - el_min) * r / (rings - 1) : el_min);
    }

    const double update_rate = sensor_->UpdateRate();
    if (update_rate <= 0) {
      gzerr << "[spin_lidar] the sensor needs an <update_rate> (batches per second)\n";
      return;
    }
    batches_per_frame_ = std::max(1, static_cast<int>(std::round(update_rate / frame_rate)));
    cols_per_batch_ = (columns_ + batches_per_frame_ - 1) / batches_per_frame_;
    batch_ = cols_per_batch_ * static_cast<int>(ring_el_.size());

    if (sensor_->Pose() != ignition::math::Pose3d::Zero)
      gzwarn << "[spin_lidar] sensor <pose> is not identity; put the mount pose on the link instead\n";

    if (!ros::isInitialized()) {
      gzerr << "[spin_lidar] ROS is not initialised: load the world through gazebo_ros\n";
      return;
    }
    nh_.reset(new ros::NodeHandle());
    pub_ = nh_->advertise<sensor_msgs::PointCloud2>(topic_, 5);

    world_ = physics::get_world(sensor_->WorldName());
    auto physics = world_->Physics();
    collision_ = physics->CreateCollision("multiray", sensor_->ParentName());
    collision_->SetName("spin_lidar_ray_collision");
    collision_->SetRelativePose(sensor_->Pose());
    collision_->SetInitialRelativePose(sensor_->Pose());
    shape_.reset(new physics::LivoxOdeMultiRayShape(collision_));
    collision_->SetShape(shape_);
    shape_->RayShapes().reserve(batch_);
    shape_->Load(_sdf);
    shape_->Init();
    dirs_.resize(batch_);
    rings_of_.resize(batch_);
    for (int i = 0; i < batch_; ++i) {
      const ignition::math::Vector3d a = Dir(i / ring_el_.size(), i % ring_el_.size());
      shape_->AddRay(min_range_ * a, max_range_ * a);
    }
    ROS_INFO("[spin_lidar] %s on %s: %zu of %d rings (%.1f..%.1f deg), %d columns, %d rays/batch, "
             "%d batches/frame (%.0f pts/s, %.0f Hz), range %.2f-%.0f m, noise %.3f m, %.2f deg",
             frame_id_.c_str(), topic_.c_str(), ring_el_.size(), rings, el_min * 180.0 / M_PI,
             el_max * 180.0 / M_PI, columns_, batch_, batches_per_frame_,
             double(ring_el_.size()) * columns_ * frame_rate, frame_rate, min_range_, max_range_, noise_,
             ang_noise_ * 180.0 / M_PI);
  }

 protected:
  void OnNewLaserScans() override {
    if (!shape_ || !pub_) return;
    const common::Time now = world_->SimTime();
    const size_t nr = ring_el_.size();

    // This batch: the next cols_per_batch_ columns of the revolution, every simulated ring.
    auto& rays = shape_->RayShapes();
    for (int i = 0; i < batch_; ++i) {
      const int col = (col_cursor_ + i / static_cast<int>(nr)) % columns_;
      dirs_[i] = Dir(col, i % nr);
      rings_of_[i] = ring_id_[i % nr];
      rays[i]->SetPoints(min_range_ * dirs_[i], max_range_ * dirs_[i]);
    }
    shape_->Update();

    if (batches_in_frame_ == 0) {
      frame_start_ = now;
      cloud_.clear();
      cloud_.reserve(static_cast<size_t>(batch_) * batches_per_frame_ * kStep);
    }
    const double t = now.Double();
    const double max_len = max_range_ - min_range_;
    uint8_t buf[kStep];
    for (int i = 0; i < batch_; ++i) {
      const double len = rays[i]->GetLength();
      if (len >= max_len - 1e-6) continue;  // no return
      double r = min_range_ + len + noise_ * n01_(rng_);
      if (r <= min_range_ || r >= max_range_) continue;
      ignition::math::Vector3d d = dirs_[i];
      d += ignition::math::Vector3d(n01_(rng_), n01_(rng_), n01_(rng_)) * ang_noise_;
      d.Normalize();
      const float x = static_cast<float>(r * d.X()), y = static_cast<float>(r * d.Y()),
                  z = static_cast<float>(r * d.Z());
      const double retro = rays[i]->GetRetro();
      const float intensity = retro > 0 ? static_cast<float>(std::min(255.0, retro)) : 100.0f;
      std::memcpy(buf + 0, &x, 4);
      std::memcpy(buf + 4, &y, 4);
      std::memcpy(buf + 8, &z, 4);
      std::memcpy(buf + 12, &intensity, 4);
      std::memcpy(buf + 16, &rings_of_[i], 2);
      std::memcpy(buf + 18, &t, 8);
      cloud_.insert(cloud_.end(), buf, buf + kStep);
    }
    col_cursor_ = (col_cursor_ + cols_per_batch_) % columns_;

    if (++batches_in_frame_ >= batches_per_frame_) {
      Publish();
      batches_in_frame_ = 0;
    }
  }

 private:
  static constexpr uint32_t kStep = 26;

  void Publish() {
    sensor_msgs::PointCloud2 m;
    m.header.stamp = ros::Time(frame_start_.sec, frame_start_.nsec);
    m.header.frame_id = frame_id_;
    auto field = [&](const char* name, uint32_t off, uint8_t type) {
      sensor_msgs::PointField f;
      f.name = name;
      f.offset = off;
      f.datatype = type;
      f.count = 1;
      m.fields.push_back(f);
    };
    field("x", 0, sensor_msgs::PointField::FLOAT32);
    field("y", 4, sensor_msgs::PointField::FLOAT32);
    field("z", 8, sensor_msgs::PointField::FLOAT32);
    field("intensity", 12, sensor_msgs::PointField::FLOAT32);
    field("ring", 16, sensor_msgs::PointField::UINT16);
    field("timestamp", 18, sensor_msgs::PointField::FLOAT64);
    m.height = 1;
    m.width = cloud_.size() / kStep;
    m.point_step = kStep;
    m.row_step = cloud_.size();
    m.is_bigendian = false;
    m.is_dense = true;  // no-return rays are dropped, as the drivers do with dense_points
    m.data.swap(cloud_);
    pub_.publish(m);
  }

  // Ray k of column col, in the sensor's own (upright) frame.
  ignition::math::Vector3d Dir(int col, size_t k) const {
    const double az = 2.0 * M_PI * col / columns_, el = ring_el_[k];
    return ignition::math::Vector3d(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
  }

  sensors::SensorPtr sensor_;
  physics::WorldPtr world_;
  physics::CollisionPtr collision_;
  boost::shared_ptr<physics::LivoxOdeMultiRayShape> shape_;
  std::vector<double> ring_el_;
  std::vector<uint16_t> ring_id_, rings_of_;
  std::vector<ignition::math::Vector3d> dirs_;
  std::vector<uint8_t> cloud_;
  std::unique_ptr<ros::NodeHandle> nh_;
  ros::Publisher pub_;
  common::Time frame_start_;
  std::string topic_, frame_id_;
  double min_range_ = 0.1, max_range_ = 60.0, noise_ = 0.02, ang_noise_ = 0.0;
  int columns_ = 900, cols_per_batch_ = 36, batches_per_frame_ = 25, batch_ = 0, batches_in_frame_ = 0;
  int col_cursor_ = 0;
  std::mt19937 rng_;
  std::normal_distribution<double> n01_{0.0, 1.0};
};

GZ_REGISTER_SENSOR_PLUGIN(SpinLidarPointsPlugin)

}  // namespace gazebo
