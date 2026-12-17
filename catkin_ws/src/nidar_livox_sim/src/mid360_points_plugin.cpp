/*
 * Livox Mid-360 / Mid-360S point cloud for Gazebo Classic, published exactly as the real
 * livox_ros_driver2 publishes it (msg_MID360s.launch): livox_ros_driver2/CustomMsg on
 * /livox/lidar, frame livox_frame, 10 Hz frames, per-point offset_time from the frame start.
 *
 * Datasheet (Mid-360S, livoxtech.com/mid-360s/specs) and how each item is modelled:
 *   FOV 360 x (-7..+52 deg)          the real non-repeating pattern (scan_mode/mid360.bin,
 *                                    800k rays = 4 s at 200 kHz), fired in order
 *   200,000 pts/s, 10 Hz frames      points_per_second / frame_rate
 *   blind zone 0.1 m                 rays start at min_range: nothing closer can return
 *   range precision <= 2 cm @10 m,   gaussian range noise, sigma rising linearly from
 *                   <= 4 cm @0.2 m   range_noise_far (>= 1 m) to range_noise_near (0.2 m)
 *   angular precision < 0.15 deg     gaussian perturbation of each ray's direction
 *   100 m cut-off                    max_range
 *
 * MOTION DISTORTION IS REAL HERE. A frame is cast in batches at the sensor's update rate
 * (10 batches per 100 ms frame at update_rate 100), each from the vehicle's pose at that
 * instant, and every point carries the time it was really cast. So a moving, rotating vehicle
 * produces a smeared frame that FAST-LIO must undistort with the IMU, as on the real sensor.
 * (The plugin this is based on cast a whole frame at one instant but labelled the points as
 * spread over 100 ms, so FAST-LIO "corrected" motion that had never happened.)
 *
 * Ray casting uses Livox's LivoxOdeMultiRayShape (MIT, LICENSE.livox). Requires the sensor's
 * own <pose> to be identity: put the pose on the link.
 */
#include <cmath>
#include <fstream>
#include <random>
#include <vector>

#include <gazebo/physics/physics.hh>
#include <gazebo/plugins/RayPlugin.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <ignition/math/Vector3.hh>
#include <livox_ros_driver2/CustomMsg.h>
#include <ros/package.h>
#include <ros/ros.h>

#include "nidar_livox_sim/livox_ode_multiray_shape.h"

namespace gazebo {

class Mid360PointsPlugin : public RayPlugin {
 public:
  void Load(sensors::SensorPtr _parent, sdf::ElementPtr _sdf) override {
    RayPlugin::Load(_parent, _sdf);
    sensor_ = _parent;
    auto get = [&](const char* k, double def) { return _sdf->HasElement(k) ? _sdf->Get<double>(k) : def; };
    auto gets = [&](const char* k, const std::string& def) {
      return _sdf->HasElement(k) ? _sdf->Get<std::string>(k) : def;
    };
    topic_ = gets("topic", "/livox/lidar");
    frame_id_ = gets("frame_id", "livox_frame");
    const double pps = get("points_per_second", 200000.0);
    const double frame_rate = get("frame_rate", 10.0);
    min_range_ = get("min_range", 0.1);
    max_range_ = get("max_range", 100.0);
    noise_far_ = get("range_noise_far", 0.02);
    noise_near_ = get("range_noise_near", 0.04);
    ang_noise_ = get("angular_noise_deg", 0.15) * M_PI / 180.0;
    lidar_id_ = static_cast<uint8_t>(get("lidar_id", 0));
    rng_.seed(static_cast<unsigned>(get("seed", 2)));

    const double update_rate = sensor_->UpdateRate();
    if (update_rate <= 0) {
      gzerr << "[mid360] the sensor needs an <update_rate> (batches per second)\n";
      return;
    }
    batch_ = static_cast<int>(std::round(pps / update_rate));
    batches_per_frame_ = std::max(1, static_cast<int>(std::round(update_rate / frame_rate)));

    std::string pattern = gets("pattern", "scan_mode/mid360.bin");
    if (pattern.empty() || pattern[0] != '/') pattern = ros::package::getPath("nidar_livox_sim") + "/" + pattern;
    if (!LoadPattern(pattern)) return;

    if (sensor_->Pose() != ignition::math::Pose3d::Zero)
      gzwarn << "[mid360] sensor <pose> is not identity; put the mount pose on the link instead\n";

    if (!ros::isInitialized()) {
      gzerr << "[mid360] ROS is not initialised: load the world through gazebo_ros\n";
      return;
    }
    nh_.reset(new ros::NodeHandle());
    pub_ = nh_->advertise<livox_ros_driver2::CustomMsg>(topic_, 5);

    world_ = physics::get_world(sensor_->WorldName());
    auto physics = world_->Physics();
    collision_ = physics->CreateCollision("multiray", sensor_->ParentName());
    collision_->SetName("mid360_ray_collision");
    collision_->SetRelativePose(sensor_->Pose());
    collision_->SetInitialRelativePose(sensor_->Pose());
    shape_.reset(new physics::LivoxOdeMultiRayShape(collision_));
    collision_->SetShape(shape_);
    shape_->RayShapes().reserve(batch_);
    shape_->Load(_sdf);
    shape_->Init();
    dirs_.resize(batch_);
    for (int i = 0; i < batch_; ++i) {
      const ignition::math::Vector3d a = Dir(i);
      shape_->AddRay(min_range_ * a, max_range_ * a);
    }
    ROS_INFO("[mid360] %s on %s: %d rays/batch, %d batches/frame (%.0f pts/s, %.0f Hz), range "
             "%.2f-%.0f m, noise %.3f-%.3f m, %.2f deg",
             frame_id_.c_str(), topic_.c_str(), batch_, batches_per_frame_, pps, frame_rate,
             min_range_, max_range_, noise_far_, noise_near_, ang_noise_ * 180.0 / M_PI);
  }

 protected:
  void OnNewLaserScans() override {
    if (!shape_ || !pub_) return;
    const common::Time now = world_->SimTime();

    // Aim this batch's rays at the next slice of the pattern, cast them from the current pose.
    auto& rays = shape_->RayShapes();
    for (int i = 0; i < batch_; ++i) {
      dirs_[i] = Dir(cursor_ + i);
      rays[i]->SetPoints(min_range_ * dirs_[i], max_range_ * dirs_[i]);
    }
    shape_->Update();

    if (batches_in_frame_ == 0) {
      frame_start_ = now;
      msg_ = livox_ros_driver2::CustomMsg();
      msg_.points.reserve(batch_ * batches_per_frame_);
    }
    const uint32_t offset_ns = static_cast<uint32_t>(std::max(0.0, (now - frame_start_).Double() * 1e9));
    const double max_len = max_range_ - min_range_;
    for (int i = 0; i < batch_; ++i) {
      const double len = rays[i]->GetLength();
      if (len >= max_len - 1e-6) continue;  // no return
      double r = min_range_ + len;
      const double t = std::min(1.0, std::max(0.0, (1.0 - r) / 0.8));  // 1 at 0.2 m, 0 beyond 1 m
      r += (noise_far_ + (noise_near_ - noise_far_) * t) * n01_(rng_);
      if (r <= min_range_ || r >= max_range_) continue;
      ignition::math::Vector3d d = dirs_[i];
      d += ignition::math::Vector3d(n01_(rng_), n01_(rng_), n01_(rng_)) * ang_noise_;
      d.Normalize();
      livox_ros_driver2::CustomPoint p;
      p.offset_time = offset_ns;
      p.x = static_cast<float>(r * d.X());
      p.y = static_cast<float>(r * d.Y());
      p.z = static_cast<float>(r * d.Z());
      const double retro = rays[i]->GetRetro();
      p.reflectivity = retro > 0 ? static_cast<uint8_t>(std::min(255.0, retro)) : 100;
      p.tag = 0;
      p.line = static_cast<uint8_t>((cursor_ + i) % 4);  // 4 laser lines
      msg_.points.push_back(p);
    }
    cursor_ = (cursor_ + batch_) % pattern_.size();

    if (++batches_in_frame_ >= batches_per_frame_) {
      msg_.header.stamp = ros::Time(frame_start_.sec, frame_start_.nsec);
      msg_.header.frame_id = frame_id_;
      msg_.timebase = static_cast<uint64_t>(frame_start_.sec) * 1000000000ULL + frame_start_.nsec;
      msg_.point_num = msg_.points.size();
      msg_.lidar_id = lidar_id_;
      pub_.publish(msg_);
      batches_in_frame_ = 0;
    }
  }

 private:
  bool LoadPattern(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
      gzerr << "[mid360] cannot open scan pattern " << path << "\n";
      return false;
    }
    const std::streamsize bytes = f.tellg();
    f.seekg(0);
    std::vector<float> raw(bytes / sizeof(float));
    f.read(reinterpret_cast<char*>(raw.data()), raw.size() * sizeof(float));
    pattern_.resize(raw.size() / 2);
    for (size_t i = 0; i < pattern_.size(); ++i) {
      const double az = raw[2 * i], el = raw[2 * i + 1];
      pattern_[i] = ignition::math::Vector3d(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
    }
    return !pattern_.empty();
  }
  ignition::math::Vector3d Dir(size_t k) const { return pattern_[k % pattern_.size()]; }

  sensors::SensorPtr sensor_;
  physics::WorldPtr world_;
  physics::CollisionPtr collision_;
  boost::shared_ptr<physics::LivoxOdeMultiRayShape> shape_;
  std::vector<ignition::math::Vector3d> pattern_, dirs_;
  std::unique_ptr<ros::NodeHandle> nh_;
  ros::Publisher pub_;
  livox_ros_driver2::CustomMsg msg_;
  common::Time frame_start_;
  std::string topic_, frame_id_;
  double min_range_ = 0.1, max_range_ = 100.0, noise_far_ = 0.02, noise_near_ = 0.04, ang_noise_ = 0.0;
  int batch_ = 2000, batches_per_frame_ = 10, batches_in_frame_ = 0;
  size_t cursor_ = 0;
  uint8_t lidar_id_ = 0;
  std::mt19937 rng_;
  std::normal_distribution<double> n01_{0.0, 1.0};
};

GZ_REGISTER_SENSOR_PLUGIN(Mid360PointsPlugin)

}  // namespace gazebo
