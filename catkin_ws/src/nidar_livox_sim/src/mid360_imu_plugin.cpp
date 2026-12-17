/*
 * The Mid-360 / Mid-360S built-in IMU (ICM-40609), published as the real livox_ros_driver2
 * publishes it: sensor_msgs/Imu on /livox/imu, frame livox_frame, 200 Hz, angular velocity in
 * rad/s and linear acceleration in g (the driver's unit; FAST-LIO rescales by the measured norm).
 *
 * WHERE THE IMU IS. The IMU axes are parallel to the LiDAR's but it sits inside the housing,
 * offset from the optical centre. FAST-LIO's Mid-360 config gives the LiDAR origin in the IMU
 * frame as extrinsic_T = (-0.011, -0.02329, 0.04412) m, so the IMU is at minus that from the
 * link (LiDAR) origin. The specific force is evaluated at that point, lever arm included
 * (a + alpha x r + w x (w x r)), so the simulated extrinsic is the real one.
 *
 * NOISE: ICM-40609-D datasheet, gyro 4.5 mdps/sqrt(Hz), accel 100 ug/sqrt(Hz); bias terms as
 * PX4's IMU model. Plus rotor vibration (rotor_vibration.h, shared with PX4's FC IMU plugin):
 * the Mid-360 is bolted to a mast with no isolation, so the defaults in the vehicle SDF are
 * well above the flight controller's.
 */
#include <cmath>
#include <random>
#include <sstream>

#include <gazebo/common/common.hh>
#include <gazebo/physics/physics.hh>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

#include "rotor_vibration.h"

namespace gazebo {

class Mid360ImuPlugin : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    world_ = model->GetWorld();
    auto get = [&](sdf::ElementPtr e, const char* k, double def) {
      return e->HasElement(k) ? e->Get<double>(k) : def;
    };
    auto gets = [&](sdf::ElementPtr e, const char* k, const std::string& def) {
      return e->HasElement(k) ? e->Get<std::string>(k) : def;
    };
    const std::string link_name = gets(sdf, "linkName", "mid360_link");
    link_ = FindLink(link_name);
    if (!link_) {
      gzerr << "[mid360_imu] link " << link_name << " not found\n";
      return;
    }
    topic_ = gets(sdf, "topic", "/livox/imu");
    frame_id_ = gets(sdf, "frame_id", "livox_frame");
    rate_ = get(sdf, "rate", 200.0);
    accel_in_g_ = get(sdf, "accelInG", 1.0) > 0.5;
    std::istringstream off(gets(sdf, "imuOffset", "0.011 0.02329 -0.04412"));
    off >> r_.X() >> r_.Y() >> r_.Z();
    // Other sensors' IMUs (2026-10-23, the Airy / JT128 vehicles): axes rotated against the LiDAR
    // (lidarToImuR, row-major, v_imu = M * v_lidar) and angular velocity in deg/s (gyroInDeg),
    // as their drivers are reported to publish. Both default to the Mid-360's: identity, rad/s.
    if (sdf->HasElement("lidarToImuR")) {
      std::istringstream m(sdf->Get<std::string>("lidarToImuR"));
      for (int i = 0; i < 9; ++i) m >> M_[i];
      rotate_ = !(M_[0] == 1 && M_[1] == 0 && M_[2] == 0 && M_[3] == 0 && M_[4] == 1 && M_[5] == 0 &&
                  M_[6] == 0 && M_[7] == 0 && M_[8] == 1);
    }
    gyro_in_deg_ = get(sdf, "gyroInDeg", 0.0) > 0.5;
    gyro_nd_ = get(sdf, "gyroscopeNoiseDensity", 7.854e-5);     // 4.5 mdps/sqrt(Hz)
    gyro_rw_ = get(sdf, "gyroscopeRandomWalk", 3.8785e-05);
    gyro_bon_ = get(sdf, "gyroscopeTurnOnBiasSigma", 0.0087);
    acc_nd_ = get(sdf, "accelerometerNoiseDensity", 9.81e-4);    // 100 ug/sqrt(Hz)
    acc_rw_ = get(sdf, "accelerometerRandomWalk", 0.006);
    acc_bon_ = get(sdf, "accelerometerTurnOnBiasSigma", 0.196);
    rng_.seed(static_cast<unsigned>(get(sdf, "seed", 3)));
    for (int i = 0; i < 3; ++i) {
      gyro_bias_[i] = gyro_bon_ * n01_(rng_);
      acc_bias_[i] = acc_bon_ * n01_(rng_);
    }

    if (sdf->HasElement("vibration")) {
      sdf::ElementPtr v = sdf->GetElement("vibration");
      rotor_vibration::Params p;
      p.ref_rotor_speed = get(v, "refRotorSpeed", p.ref_rotor_speed);
      p.accel_imbalance = get(v, "accelImbalance", 0);
      p.accel_blade_pass = get(v, "accelBladePass", 0);
      p.gyro_imbalance = get(v, "gyroImbalance", 0);
      p.accel_broadband = get(v, "accelBroadband", 0);
      p.gyro_broadband = get(v, "gyroBroadband", 0);
      p.cutoff_hz = get(v, "cutoffHz", p.cutoff_hz);
      p.blade_count = static_cast<int>(get(v, "bladeCount", p.blade_count));
      p.freq_scale = get(v, "freqScale", p.freq_scale);
      slowdown_ = get(v, "rotorVelocitySlowdownSim", 10.0);
      std::istringstream names(gets(v, "rotorJoints", "rotor_0_joint rotor_1_joint rotor_2_joint rotor_3_joint"));
      for (std::string n; names >> n;) {
        physics::JointPtr j = FindJoint(n);
        if (!j) {
          gzerr << "[mid360_imu] rotor joint " << n << " not found, vibration off\n";
          joints_.clear();
          break;
        }
        joints_.push_back(j);
      }
      if (!joints_.empty()) {
        vib_.Init(p, joints_.size(), static_cast<unsigned>(get(v, "seed", 4)));
        speeds_.resize(joints_.size());
      }
    }

    if (!ros::isInitialized()) {
      gzerr << "[mid360_imu] ROS is not initialised: load the world through gazebo_ros\n";
      return;
    }
    nh_.reset(new ros::NodeHandle());
    pub_ = nh_->advertise<sensor_msgs::Imu>(topic_, 200);
    last_ = world_->SimTime();
    conn_ = event::Events::ConnectWorldUpdateBegin(std::bind(&Mid360ImuPlugin::OnUpdate, this));
    ROS_INFO("[mid360_imu] %s at %.0f Hz on %s, accel in %s, gyro in %s, axes %s, vibration %s",
             frame_id_.c_str(), rate_, topic_.c_str(), accel_in_g_ ? "g" : "m/s^2", gyro_in_deg_ ? "deg/s" : "rad/s",
             rotate_ ? "rotated from the LiDAR's" : "the LiDAR's", vib_.enabled() && !joints_.empty() ? "on" : "off");
  }

 private:
  void OnUpdate() {
    const common::Time now = world_->SimTime();
    const double dt = (now - last_).Double();
    // The real IMU streams at 200 Hz; physics steps every 4 ms (250 Hz), so the nearest the sim
    // can do is every step. A strict ">= 5 ms" would publish every 2nd step: 125 Hz.
    if (dt < 0.75 / rate_) return;
    last_ = now;

    const ignition::math::Pose3d pose = link_->WorldPose();
    const ignition::math::Vector3d w = link_->RelativeAngularVel();
    const ignition::math::Vector3d alpha = link_->RelativeAngularAccel();
    const ignition::math::Vector3d g_body = pose.Rot().RotateVectorReverse(world_->Gravity());
    // specific force at the IMU point, in the link (= IMU) axes
    ignition::math::Vector3d f = link_->RelativeLinearAccel() + alpha.Cross(r_) + w.Cross(w.Cross(r_)) - g_body;
    ignition::math::Vector3d gyr = w;

    const double sg = gyro_nd_ / std::sqrt(dt), sa = acc_nd_ / std::sqrt(dt);
    for (int i = 0; i < 3; ++i) {
      gyro_bias_[i] += gyro_rw_ * std::sqrt(dt) * n01_(rng_);
      acc_bias_[i] += acc_rw_ * std::sqrt(dt) * n01_(rng_);
    }
    gyr += ignition::math::Vector3d(gyro_bias_[0] + sg * n01_(rng_), gyro_bias_[1] + sg * n01_(rng_),
                                    gyro_bias_[2] + sg * n01_(rng_));
    f += ignition::math::Vector3d(acc_bias_[0] + sa * n01_(rng_), acc_bias_[1] + sa * n01_(rng_),
                                  acc_bias_[2] + sa * n01_(rng_));
    if (!joints_.empty() && vib_.enabled()) {
      for (size_t i = 0; i < joints_.size(); ++i) speeds_[i] = joints_[i]->GetVelocity(0) * slowdown_;
      Eigen::Vector3d va, vg;
      vib_.Step(dt, speeds_, &va, &vg);
      f += ignition::math::Vector3d(va[0], va[1], va[2]);
      gyr += ignition::math::Vector3d(vg[0], vg[1], vg[2]);
    }

    if (rotate_) {
      f = Rotate(f);
      gyr = Rotate(gyr);
    }
    if (gyro_in_deg_) gyr *= 180.0 / M_PI;
    sensor_msgs::Imu m;
    m.header.stamp = ros::Time(now.sec, now.nsec);
    m.header.frame_id = frame_id_;
    m.orientation_covariance[0] = -1;  // the driver provides no orientation
    m.angular_velocity.x = gyr.X();
    m.angular_velocity.y = gyr.Y();
    m.angular_velocity.z = gyr.Z();
    const double k = accel_in_g_ ? 1.0 / 9.80665 : 1.0;
    m.linear_acceleration.x = f.X() * k;
    m.linear_acceleration.y = f.Y() * k;
    m.linear_acceleration.z = f.Z() * k;
    pub_.publish(m);
  }

  ignition::math::Vector3d Rotate(const ignition::math::Vector3d& v) const {
    return ignition::math::Vector3d(M_[0] * v.X() + M_[1] * v.Y() + M_[2] * v.Z(),
                                    M_[3] * v.X() + M_[4] * v.Y() + M_[5] * v.Z(),
                                    M_[6] * v.X() + M_[7] * v.Y() + M_[8] * v.Z());
  }
  // Plain name, else any entity whose scoped name ends in ::<name> (included models are scoped).
  physics::LinkPtr FindLink(const std::string& n) {
    if (auto l = model_->GetLink(n)) return l;
    for (const auto& l : model_->GetLinks()) if (EndsWith(l->GetScopedName(), "::" + n)) return l;
    return nullptr;
  }
  physics::JointPtr FindJoint(const std::string& n) {
    if (auto j = model_->GetJoint(n)) return j;
    for (const auto& j : model_->GetJoints()) if (EndsWith(j->GetScopedName(), "::" + n)) return j;
    return nullptr;
  }
  static bool EndsWith(const std::string& s, const std::string& t) {
    return s.size() >= t.size() && s.compare(s.size() - t.size(), t.size(), t) == 0;
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr link_;
  std::vector<physics::JointPtr> joints_;
  std::vector<double> speeds_;
  double slowdown_ = 10.0;
  rotor_vibration::RotorVibration vib_;
  event::ConnectionPtr conn_;
  std::unique_ptr<ros::NodeHandle> nh_;
  ros::Publisher pub_;
  std::string topic_, frame_id_;
  double rate_ = 200.0;
  bool accel_in_g_ = true;
  bool rotate_ = false, gyro_in_deg_ = false;
  double M_[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  ignition::math::Vector3d r_;
  double gyro_nd_, gyro_rw_, gyro_bon_, acc_nd_, acc_rw_, acc_bon_;
  double gyro_bias_[3], acc_bias_[3];
  common::Time last_;
  std::mt19937 rng_;
  std::normal_distribution<double> n01_{0.0, 1.0};
};

GZ_REGISTER_MODEL_PLUGIN(Mid360ImuPlugin)

}  // namespace gazebo
