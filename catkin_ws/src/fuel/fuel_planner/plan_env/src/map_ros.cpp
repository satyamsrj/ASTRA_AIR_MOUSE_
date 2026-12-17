#include <plan_env/sdf_map.h>
#include <plan_env/map_ros.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/String.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

#include <fstream>

namespace fast_planner {
MapROS::MapROS() {
}

MapROS::~MapROS() {
}

void MapROS::setMap(SDFMap* map) {
  this->map_ = map;
}

void MapROS::init() {
  node_.param("map_ros/fx", fx_, -1.0);
  node_.param("map_ros/fy", fy_, -1.0);
  node_.param("map_ros/cx", cx_, -1.0);
  node_.param("map_ros/cy", cy_, -1.0);
  node_.param("map_ros/depth_filter_maxdist", depth_filter_maxdist_, -1.0);
  node_.param("map_ros/depth_filter_mindist", depth_filter_mindist_, -1.0);
  node_.param("map_ros/depth_filter_margin", depth_filter_margin_, -1);
  node_.param("map_ros/k_depth_scaling_factor", k_depth_scaling_factor_, -1.0);
  node_.param("map_ros/skip_pixel", skip_pixel_, -1);

  node_.param("map_ros/esdf_slice_height", esdf_slice_height_, -0.1);
  node_.param("map_ros/visualization_truncate_height", visualization_truncate_height_, -0.1);
  node_.param("map_ros/visualization_truncate_low", visualization_truncate_low_, -0.1);
  node_.param("map_ros/show_occ_time", show_occ_time_, false);
  node_.param("map_ros/show_esdf_time", show_esdf_time_, false);
  node_.param("map_ros/show_all_map", show_all_map_, false);
  node_.param("map_ros/frame_id", frame_id_, string("world"));

  // B11: SDFMap owns the param (it also needs it to merge the local bounds across scans).
  inflate_esdf_period_ =
      map_->mp_->inflate_esdf_rate_ > 0.0 ? 1.0 / map_->mp_->inflate_esdf_rate_ : 0.0;
  last_inflate_time_ = ros::Time(0);

  proj_points_.resize(640 * 480 / (skip_pixel_ * skip_pixel_));
  point_cloud_.points.resize(640 * 480 / (skip_pixel_ * skip_pixel_));
  // proj_points_.reserve(640 * 480 / map_->mp_->skip_pixel_ / map_->mp_->skip_pixel_);
  proj_points_cnt = 0;

  local_updated_ = false;
  esdf_need_update_ = false;
  fuse_time_ = 0.0;
  esdf_time_ = 0.0;
  max_fuse_time_ = 0.0;
  max_esdf_time_ = 0.0;
  fuse_num_ = 0;
  esdf_num_ = 0;
  depth_image_.reset(new cv::Mat);

  rand_noise_ = normal_distribution<double>(0, 0.1);
  random_device rd;
  eng_ = default_random_engine(rd());

  esdf_timer_ = node_.createTimer(ros::Duration(0.05), &MapROS::updateESDFCallback, this);
  vis_timer_ = node_.createTimer(ros::Duration(0.05), &MapROS::visCallback, this);

  // Coverage accounting. The question "how much of the arena is still unmapped" can only be
  // answered here: the occupancy buffer is the only place that knows which cells are UNKNOWN,
  // and it is never published in full (publishUnknown() is commented out upstream, and
  // occupancy_all carries only OCCUPIED cells). Anything downstream trying to infer coverage
  // from the published clouds is guessing.
  node_.param("map_ros/coverage_interval", coverage_interval_, 2.0);
  node_.param("map_ros/publish_unknown", publish_unknown_, false);
  node_.param("map_ros/arena_area_m2", arena_area_m2_, -1.0);
  coverage_last_known_ = -1;
  coverage_pub_ = node_.advertise<std_msgs::Float64MultiArray>("/sdf_map/coverage", 10);
  coverage_timer_ =
      node_.createTimer(ros::Duration(coverage_interval_), &MapROS::coverageCallback, this);

  map_all_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/occupancy_all", 10);
  map_local_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/occupancy_local", 10);
  map_local_inflate_pub_ =
      node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/occupancy_local_inflate", 10);
  unknown_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/unknown", 10);
  esdf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/esdf", 10);
  update_range_pub_ = node_.advertise<visualization_msgs::Marker>("/sdf_map/update_range", 10);
  depth_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/depth_cloud", 10);

  depth_sub_.reset(new message_filters::Subscriber<sensor_msgs::Image>(node_, "/map_ros/depth", 50));
  cloud_sub_.reset(
      new message_filters::Subscriber<sensor_msgs::PointCloud2>(node_, "/map_ros/cloud", 50));
  pose_sub_.reset(
      new message_filters::Subscriber<geometry_msgs::PoseStamped>(node_, "/map_ros/pose", 25));

  sync_image_pose_.reset(new message_filters::Synchronizer<MapROS::SyncPolicyImagePose>(
      MapROS::SyncPolicyImagePose(100), *depth_sub_, *pose_sub_));
  sync_image_pose_->registerCallback(boost::bind(&MapROS::depthPoseCallback, this, _1, _2));
  sync_cloud_pose_.reset(new message_filters::Synchronizer<MapROS::SyncPolicyCloudPose>(
      MapROS::SyncPolicyCloudPose(100), *cloud_sub_, *pose_sub_));
  sync_cloud_pose_->registerCallback(boost::bind(&MapROS::cloudPoseCallback, this, _1, _2));

  // WS-1 2026-11-20: health instrumentation and sync fallback. The raw taps are registered on
  // the same message_filters subscribers AFTER the synchronizers, so for each message the
  // synchronizer sees it first (a pair it completes is counted as synced before the tap runs).
  node_.param("map_ros/health_interval", health_interval_, 1.0);
  node_.param("map_ros/freeze_timeout", freeze_timeout_, 3.0);
  node_.param("map_ros/fault_frozen_s", fault_frozen_s_, 30.0);
  node_.param("map_ros/fault_moved_m", fault_moved_m_, 3.0);
  node_.param("map_ros/sync_fallback_s", sync_fallback_s_, 1.0);
  node_.param("map_ros/fallback_max_gap", fallback_max_gap_, 0.10);
  if (health_interval_ <= 0.0) health_interval_ = 1.0;
  n_cloud_rx_ = n_pose_rx_ = n_synced_ = n_fallback_ = n_integrated_ = 0;
  n_ret_out_of_map_ = n_ret_empty_cloud_ = n_ret_fallback_gap_ = n_ret_fallback_no_pose_ = 0;
  n_depth_out_of_map_ = 0;
  n_ret_dup_after_fallback_ = 0;
  h_cloud_rx_ = h_pose_rx_ = h_synced_ = h_integrated_ = h_fallback_ = 0;
  last_gap_ = 0.0;
  max_abs_gap_interval_ = 0.0;
  have_pose_ = false;
  last_pose_pos_ = pos_at_last_update_ = last_out_of_map_pos_ = Eigen::Vector3d::Zero();
  frozen_reported_ = false;
  fault_active_ = false;
  node_.param("map_ros/content_freeze_s", content_freeze_s_, 30.0);
  node_.param("map_ros/content_moved_m", content_moved_m_, 3.0);
  content_sig_[0] = content_sig_[1] = content_sig_[2] = 0;
  content_init_ = content_have_pos_ = content_reported_ = false;
  content_path_m_ = 0.0;
  content_last_pos_ = Eigen::Vector3d::Zero();
  last_scan_pts_ = last_scan_inmap_z_ = 0;
  cloud_sub_->registerCallback(&MapROS::cloudRawCallback, this);
  pose_sub_->registerCallback(&MapROS::poseRawCallback, this);
  health_pub_ = node_.advertise<std_msgs::String>("/sdf_map/health", 10);
  health_timer_ =
      node_.createTimer(ros::Duration(health_interval_), &MapROS::healthCallback, this);

  map_start_time_ = ros::Time::now();
  h_last_tick_ = map_start_time_;
}

double MapROS::mapUpdateAge() const {
  const ros::Time ref = last_update_time_.isZero() ? map_start_time_ : last_update_time_;
  const ros::Time now = ros::Time::now();
  return now < ref ? 0.0 : (now - ref).toSec();
}

bool MapROS::mapFrozen() const {
  return mapUpdateAge() > freeze_timeout_;
}

// Seconds since the box content (free/occ/unknown counts of the coverage sweep) last changed;
// -1 before the first sweep.
double MapROS::contentAge() const {
  if (!content_init_) return -1.0;
  const ros::Time now = ros::Time::now();
  return now < content_change_time_ ? 0.0 : (now - content_change_time_).toSec();
}

// A real 10 Hz lidar with range noise never leaves the content identical for 30 s while the
// vehicle travels 3 m (0 identical 2 s steps while moving in the 8460fa15 runs without a freeze;
// see NOTES.md). Independent of integration: a cloud can be integrated and change nothing.
bool MapROS::contentFrozen() const {
  if (content_freeze_s_ <= 0.0 || content_moved_m_ <= 0.0 || !content_init_) return false;
  return contentAge() >= content_freeze_s_ && content_path_m_ >= content_moved_m_;
}

// Sweep the map box once and report how much of the arena has actually been seen.
//
// Counted over the FULL 3D box, then converted to an AREA by dividing out the number of z
// layers: the map is a thin fixed-altitude slab (box_z_halfspan either side of cruise), so
// every column carries the same handful of layers and the ratio is exact rather than a
// projection. Reporting area is what makes the number comparable to the arena's own measured
// free area, which is how "how much is left" gets a meaningful denominator.
//
// FREE vs OCCUPIED vs UNKNOWN come straight from SDFMap::getOccupancy, so this reports what the
// planner believes, not what the sensor happened to return -- which is the whole point when
// diagnosing why exploration keeps revisiting somewhere it has already flown.
void MapROS::coverageCallback(const ros::TimerEvent& e) {
  // MapROS is a friend of SDFMap, so read box_min_/box_max_ directly: they are already voxel
  // INDICES, and the same half-open bounds publishMapAll() iterates. Going through getRegion()
  // would have given the whole map's origin and size in metres, which is a different and
  // larger volume than the planning box.
  const Eigen::Vector3i& imin = map_->mp_->box_min_;
  const Eigen::Vector3i& imax = map_->mp_->box_max_;

  int free_n = 0, occ_n = 0, unk_n = 0;
  // The unknown cloud is assembled from this same sweep rather than from a second pass: the
  // loop already visits every voxel in the box and already asks getOccupancy for each, so the
  // only added cost is the push_back for cells that are unknown. roscpp only skips the final
  // serialisation when nothing is subscribed, not this assembly (up to ~0.8 M points early in a
  // run), so 2026-11-02 it is also gated on a subscriber being present. Nothing onboard
  // subscribes to /sdf_map/unknown (RViz and rosbag record do, and count as subscribers).
  const bool build_unknown = publish_unknown_ && unknown_pub_.getNumSubscribers() > 0;
  pcl::PointCloud<pcl::PointXYZ> unknown_cloud;
  pcl::PointXYZ upt;
  for (int x = imin(0); x < imax(0); ++x)
    for (int y = imin(1); y < imax(1); ++y)
      for (int z = imin(2); z < imax(2); ++z) {
        const Eigen::Vector3i idx(x, y, z);
        const int s = map_->getOccupancy(idx);
        if (s == SDFMap::UNKNOWN) {
          ++unk_n;
          if (build_unknown) {
            Eigen::Vector3d pos;
            map_->indexToPos(idx, pos);
            upt.x = pos(0);
            upt.y = pos(1);
            upt.z = pos(2);
            unknown_cloud.push_back(upt);
          }
        } else if (s == SDFMap::OCCUPIED)
          ++occ_n;
        else
          ++free_n;
      }

  if (build_unknown) {
    unknown_cloud.width = unknown_cloud.points.size();
    unknown_cloud.height = 1;
    unknown_cloud.is_dense = true;
    unknown_cloud.header.frame_id = frame_id_;
    sensor_msgs::PointCloud2 unknown_msg;
    pcl::toROSMsg(unknown_cloud, unknown_msg);
    unknown_pub_.publish(unknown_msg);
  }

  // Content signature for contentFrozen(): any change of any count restarts the clock and the
  // path length.
  if (!content_init_ || free_n != content_sig_[0] || occ_n != content_sig_[1] ||
      unk_n != content_sig_[2]) {
    content_sig_[0] = free_n;
    content_sig_[1] = occ_n;
    content_sig_[2] = unk_n;
    content_change_time_ = ros::Time::now();
    content_path_m_ = 0.0;
    content_init_ = true;
  }

  const int layers = std::max(1, imax(2) - imin(2));
  const double res = map_->getResolution();
  const double cell_area = res * res;
  const double known_area = double(free_n + occ_n) / layers * cell_area;
  const double free_area = double(free_n) / layers * cell_area;
  const double unknown_area = double(unk_n) / layers * cell_area;
  // WHAT IS LEFT TO MAP IS THE UNKNOWN AREA. Nothing else. This used to be computed as
  // (configured arena area - free area), which is a different quantity entirely and was wrong
  // in a way that ended runs early:
  //
  //   2026-09-06 run 16_05_50 at t=638 reported "162.3 m2 free of 158.0 m2 arena = 102.7%;
  //   0.0 m2 left" while the SAME message carried 8294 unknown cells = 16.6 m2 genuinely
  //   never observed. The map was declared complete with 16.6 m2 unseen, which is also why
  //   the frontier list never emptied: there really was unmapped space left.
  //
  // The cause was a region mismatch. arena_area_m2 (158.0) is the free floor of the WHOLE
  // 15 x 15 arena, but this loop only ever sweeps the planning box, which is a subset
  // (world x[-6.8,6.8] y[-7.3,6.8], 191.8 m2 of box). Measured from the arena mesh over that
  // box, the free floor is 157.5-174.5 m2 depending on how a partly-occupied 0.1 m cell is
  // classified -- which is exactly why no hand-entered constant belongs in this calculation.
  // Dividing a box quantity by a whole-arena constant let the ratio pass 100% and, worse,
  // clamped "left" to zero.
  //
  // Both numbers below are now derived from the sweep itself, so they cannot drift from the
  // box the way a hand-entered constant did:
  //   left = unknown_area                       - the honest "still to see"
  //   pct  = free / (free + unknown)            - fraction of OBSERVABLE space seen, where
  //                                               observable excludes cells known to be wall
  // pct can legitimately sit below 100% forever if some unknown space is sealed behind walls
  // or outside the reachable region; that is a true statement about the map, not an error.
  const double observable = free_area + unknown_area;
  const double pct = observable > 1e-6 ? 100.0 * free_area / observable : 0.0;
  const double left = unknown_area;
  // Kept only as a cross-check in the published message and to warn on a stale config value.
  const double occ_area = double(occ_n) / layers * cell_area;
  const double denom = arena_area_m2_ > 0.0 ? arena_area_m2_ : observable;
  // Only compare once the map has largely converged. Early in a run almost everything is
  // UNKNOWN, so `observable` starts at the whole box area (191.8) and only falls towards the
  // true free floor as walls are discovered. Comparing before then fires on every fresh run
  // and says nothing. Wait until unknown is under a fifth of the observable space.
  if (arena_area_m2_ > 0.0 && unknown_area < 0.2 * observable &&
      std::abs(arena_area_m2_ - observable) > 20.0)
    ROS_WARN_THROTTLE(60.0,
                      "[coverage] map_ros/arena_area_m2 = %.1f m2 does not describe this planning "
                      "box (observable free+unknown = %.1f, wall = %.1f, box total = %.1f). It is "
                      "reported for reference ONLY and is not used for 'left' or the percentage.",
                      arena_area_m2_, observable, occ_area, observable + occ_area);

  std_msgs::Float64MultiArray msg;
  msg.data = { double(free_n), double(occ_n),   double(unk_n), free_area,
               known_area,     unknown_area,    denom,         pct,
               left,           double(layers),  (ros::Time::now() - map_start_time_).toSec() };
  coverage_pub_.publish(msg);

  // Only log when the picture actually changed, so a stalled map is visible as silence in the
  // log rather than as an unchanging line scrolling past every two seconds.
  const int known_now = free_n + occ_n;
  if (known_now != coverage_last_known_) {
    // "left" is the UNKNOWN area, which is the only thing that means "still to map". Do not
    // reintroduce a form of this line that derives it from a configured arena size; see above.
    ROS_INFO("[coverage] mapped %.1f m2 free of %.1f m2 observable = %.1f%%; "
             "%.1f m2 STILL UNKNOWN (%d cells); wall %.1f m2; t+%.0fs",
             free_area, observable, pct, left, unk_n, occ_area,
             (ros::Time::now() - map_start_time_).toSec());
    coverage_last_known_ = known_now;
  }
}

void MapROS::visCallback(const ros::TimerEvent& e) {
  // 2026-11-02: both clouds are visualisation only. publishMapLocal sweeps the local box in xy
  // times every z layer at 20 Hz and nothing onboard subscribes to occupancy_local (RViz, rosbag
  // record and plan_manage/test/process_msg do). occupancy_all does have onboard consumers
  // (coverage_reporter.py, lidar/map_2d_slicer.py) so it keeps its rate, but only builds when one
  // is connected. getNumSubscribers() is a cheap counter read.
  if (map_local_pub_.getNumSubscribers() > 0) publishMapLocal();
  if (show_all_map_ && map_all_pub_.getNumSubscribers() > 0) {
    // Limit the frequency of all map
    static double tpass = 0.0;
    tpass += (e.current_real - e.last_real).toSec();
    if (tpass > 0.1) {
      publishMapAll();
      tpass = 0.0;
    }
  }
  // publishUnknown();
  // publishESDF();

  // publishUpdateRange();
  // publishDepth();
}

void MapROS::updateESDFCallback(const ros::TimerEvent& /*event*/) {
  if (inflate_esdf_period_ > 0.0) {
    // Decimated mode: scans only raycast (occupancy_buffer_) and widen local_bound_*; the
    // derived inflate buffer and ESDF are rebuilt here, over the merged bounds, once per period.
    // Half a timer tick of slack so the 20 Hz tick grid does not round 3 Hz down to 2.9 Hz.
    // Running it from the timer also flushes the last scans of a burst, which a per-scan gate
    // would leave pending until the next scan.
    if (!local_updated_) return;
    auto now = ros::Time::now();
    // Time went backwards (bag loop, simulator reset): restart the gate instead of waiting.
    if (now < last_inflate_time_) last_inflate_time_ = ros::Time(0);
    if ((now - last_inflate_time_).toSec() < inflate_esdf_period_ - 0.025) return;
    map_->clearAndInflateLocalMap();
    map_->updateESDF3d();
    local_updated_ = false;
    esdf_need_update_ = false;
    map_->md_->bound_pending_ = false;
    last_inflate_time_ = now;
    if (show_esdf_time_) {
      ROS_WARN("Inflate+ESDF (decimated) t: %lf", (ros::Time::now() - now).toSec());
    }
    return;
  }
  if (!esdf_need_update_) return;
  auto t1 = ros::Time::now();

  map_->updateESDF3d();
  esdf_need_update_ = false;

  auto t2 = ros::Time::now();
  esdf_time_ += (t2 - t1).toSec();
  max_esdf_time_ = max(max_esdf_time_, (t2 - t1).toSec());
  esdf_num_++;
  if (show_esdf_time_)
    ROS_WARN("ESDF t: cur: %lf, avg: %lf, max: %lf", (t2 - t1).toSec(), esdf_time_ / esdf_num_,
             max_esdf_time_);
}

void MapROS::depthPoseCallback(const sensor_msgs::ImageConstPtr& img,
                               const geometry_msgs::PoseStampedConstPtr& pose) {
  camera_pos_(0) = pose->pose.position.x;
  camera_pos_(1) = pose->pose.position.y;
  camera_pos_(2) = pose->pose.position.z;
  if (!map_->isInMap(camera_pos_)) {  // exceed mapped region
    ++n_depth_out_of_map_;
    ROS_WARN_THROTTLE(1.0, "[map_ros] depth scan skipped: pose (%.2f %.2f %.2f) outside map.",
                      camera_pos_(0), camera_pos_(1), camera_pos_(2));
    return;
  }

  camera_q_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                 pose->pose.orientation.y, pose->pose.orientation.z);
  cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, k_depth_scaling_factor_);
  cv_ptr->image.copyTo(*depth_image_);

  auto t1 = ros::Time::now();

  // generate point cloud, update map
  proessDepthImage();
  map_->inputPointCloud(point_cloud_, proj_points_cnt, camera_pos_);
  if (local_updated_ && inflate_esdf_period_ <= 0.0) {
    map_->clearAndInflateLocalMap();
    esdf_need_update_ = true;
    local_updated_ = false;
  }

  auto t2 = ros::Time::now();
  fuse_time_ += (t2 - t1).toSec();
  max_fuse_time_ = max(max_fuse_time_, (t2 - t1).toSec());
  fuse_num_ += 1;
  if (show_occ_time_)
    ROS_WARN("Fusion t: cur: %lf, avg: %lf, max: %lf", (t2 - t1).toSec(), fuse_time_ / fuse_num_,
             max_fuse_time_);
}

void MapROS::cloudPoseCallback(const sensor_msgs::PointCloud2ConstPtr& msg,
                               const geometry_msgs::PoseStampedConstPtr& pose) {
  const ros::Time now = ros::Time::now();
  ++n_synced_;
  last_synced_ = now;
  last_gap_ = (msg->header.stamp - pose->header.stamp).toSec();
  max_abs_gap_interval_ = std::max(max_abs_gap_interval_, std::fabs(last_gap_));
  pruneFallbackStamps(msg->header.stamp);
  if (std::find(fallback_stamps_.begin(), fallback_stamps_.end(), msg->header.stamp) !=
      fallback_stamps_.end()) {
    ++n_ret_dup_after_fallback_;
    ROS_WARN_THROTTLE(1.0, "[map_ros] synced scan skipped: stamp %.3f already integrated by the "
                           "sync fallback.", msg->header.stamp.toSec());
    return;
  }
  integrateCloud(msg, *pose, false);
}

namespace {
const double kFallbackStampKeepS = 15.0;  // > sync queue (100) at 10 Hz
const size_t kFallbackStampMax = 200;
}  // namespace

void MapROS::pruneFallbackStamps(const ros::Time& cloud_stamp) {
  if (fallback_stamps_.empty()) return;
  const ros::Time now = ros::Time::now();
  // Stamp or clock reset (sim restart, bag loop): stamps from before it mean nothing now, and a
  // stale entry must never block a new cloud.
  if ((!last_fallback_time_.isZero() && now < last_fallback_time_) ||
      cloud_stamp + ros::Duration(kFallbackStampKeepS) < fallback_stamps_.back()) {
    ROS_WARN("[map_ros] stamp reset detected: clearing %zu fallback stamps.",
             fallback_stamps_.size());
    fallback_stamps_.clear();
    last_fallback_time_ = ros::Time();
    return;
  }
  while (!fallback_stamps_.empty() &&
         (fallback_stamps_.size() > kFallbackStampMax ||
          fallback_stamps_.front() + ros::Duration(kFallbackStampKeepS) < cloud_stamp))
    fallback_stamps_.pop_front();
}

// WS-1 2026-11-20. Counts every cloud that reaches this node, and if the synchronizer has not
// produced a pair for sync_fallback_s while clouds keep arriving, pairs this cloud with the
// buffered pose nearest in stamp. /cloud_registered is already in the world frame, so the pose
// only supplies the ray origin and the in-map check; fallback_max_gap bounds that origin error
// (0.10 s at 0.6 m/s = 0.06 m; 0.25 s / 0.15 m could clear wall cells at grazing angles) so a
// stale pose cannot carve free space through walls.
void MapROS::cloudRawCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
  const ros::Time now = ros::Time::now();
  ++n_cloud_rx_;
  last_cloud_rx_ = now;
  pruneFallbackStamps(msg->header.stamp);
  if (sync_fallback_s_ <= 0.0) return;
  const ros::Time ref = last_synced_.isZero() ? map_start_time_ : last_synced_;
  if (now < ref || (now - ref).toSec() < sync_fallback_s_) return;
  if (pose_buf_.empty()) {
    ++n_ret_fallback_no_pose_;
    ROS_WARN_THROTTLE(1.0, "[map_ros] sync silent %.1f s and no pose buffered: scan dropped.",
                      (now - ref).toSec());
    return;
  }
  geometry_msgs::PoseStampedConstPtr best;
  double best_gap = 1e9;
  for (const auto& p : pose_buf_) {
    const double g = (msg->header.stamp - p->header.stamp).toSec();
    if (std::fabs(g) < std::fabs(best_gap)) {
      best_gap = g;
      best = p;
    }
  }
  last_gap_ = best_gap;
  max_abs_gap_interval_ = std::max(max_abs_gap_interval_, std::fabs(best_gap));
  if (std::fabs(best_gap) > fallback_max_gap_) {
    ++n_ret_fallback_gap_;
    ROS_WARN_THROTTLE(1.0, "[map_ros] sync silent %.1f s; fallback refused: nearest pose is "
                           "%.3f s from the scan (max %.2f s).",
                      (now - ref).toSec(), best_gap, fallback_max_gap_);
    return;
  }
  ++n_fallback_;
  ROS_WARN_THROTTLE(1.0, "[map_ros] sync silent %.1f s: integrating scan with nearest pose "
                         "(gap %.3f s), fallback #%ld.", (now - ref).toSec(), best_gap, n_fallback_);
  if (integrateCloud(msg, *best, true)) {
    fallback_stamps_.push_back(msg->header.stamp);
    last_fallback_time_ = now;
    pruneFallbackStamps(msg->header.stamp);
  }
}

void MapROS::poseRawCallback(const geometry_msgs::PoseStampedConstPtr& pose) {
  ++n_pose_rx_;
  last_pose_rx_ = ros::Time::now();
  last_pose_pos_ = Eigen::Vector3d(pose->pose.position.x, pose->pose.position.y,
                                   pose->pose.position.z);
  have_pose_ = true;
  // Path since the last content change (contentFrozen). A step over 2 m in one 10 Hz sample is
  // a pose jump, not travel.
  if (last_pose_pos_.allFinite()) {
    if (content_have_pos_) {
      const double step = (last_pose_pos_ - content_last_pos_).norm();
      if (step < 2.0) content_path_m_ += step;
    }
    content_last_pos_ = last_pose_pos_;
    content_have_pos_ = true;
  }
  pose_buf_.push_back(pose);
  // ~5 s at the 10 Hz relay rate; also drop anything older than 5 s by stamp.
  while (pose_buf_.size() > 50 ||
         (!pose_buf_.empty() &&
          (pose->header.stamp - pose_buf_.front()->header.stamp).toSec() > 5.0))
    pose_buf_.pop_front();
}

bool MapROS::integrateCloud(const sensor_msgs::PointCloud2ConstPtr& msg,
                            const geometry_msgs::PoseStamped& pose, bool fallback) {
  camera_pos_(0) = pose.pose.position.x;
  camera_pos_(1) = pose.pose.position.y;
  camera_pos_(2) = pose.pose.position.z;
  camera_q_ = Eigen::Quaterniond(pose.pose.orientation.w, pose.pose.orientation.x,
                                 pose.pose.orientation.y, pose.pose.orientation.z);
  // Same guard as depthPoseCallback: rays cast from a sensor outside the map index past it.
  // Since 2026-10-29 the map starts at z 0.3, so this skips the pad and the first of the climb.
  // isInMap() is false for a NaN position too (explicit check: NaN compares false both ways).
  if (!camera_pos_.allFinite() || !map_->isInMap(camera_pos_)) {
    ++n_ret_out_of_map_;
    last_out_of_map_pos_ = camera_pos_;
    ROS_WARN_THROTTLE(1.0, "[map_ros] scan skipped (%s): pose (%.2f %.2f %.2f) outside map.",
                      fallback ? "fallback" : "synced", camera_pos_(0), camera_pos_(1),
                      camera_pos_(2));
    return false;
  }
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromROSMsg(*msg, cloud);
  int num = cloud.points.size();
  if (num == 0) {
    // SDFMap::inputPointCloud returns on an empty cloud without touching the map.
    ++n_ret_empty_cloud_;
    ROS_WARN_THROTTLE(1.0, "[map_ros] scan skipped (%s): empty cloud (stamp %.3f).",
                      fallback ? "fallback" : "synced", msg->header.stamp.toSec());
    return false;
  }

  // Diagnostic: how much of this cloud lies inside the map's z range at all.
  {
    const double zlo = map_->mp_->map_min_boundary_(2), zhi = map_->mp_->map_max_boundary_(2);
    long in_z = 0;
    for (const auto& p : cloud.points)
      if (p.z > zlo && p.z < zhi) ++in_z;
    last_scan_pts_ = num;
    last_scan_inmap_z_ = in_z;
  }
  map_->inputPointCloud(cloud, num, camera_pos_);
  ++n_integrated_;
  last_update_time_ = ros::Time::now();
  pos_at_last_update_ = camera_pos_;

  // With inflate_esdf_period_ > 0 the update is left pending (local_updated_ stays set and the
  // bounds keep merging) for updateESDFCallback to run at the decimated rate.
  if (local_updated_ && inflate_esdf_period_ <= 0.0) {
    map_->clearAndInflateLocalMap();
    esdf_need_update_ = true;
    local_updated_ = false;
  }
  return true;
}

// WS-1 2026-11-20: one JSON line per health_interval on /sdf_map/health, plus a 1 Hz log line.
void MapROS::healthCallback(const ros::TimerEvent& /*event*/) {
  const ros::Time now = ros::Time::now();
  double dt = (now - h_last_tick_).toSec();
  if (dt <= 1e-3) dt = health_interval_;
  auto age = [&](const ros::Time& t) { return t.isZero() || now < t ? -1.0 : (now - t).toSec(); };
  const double update_age = mapUpdateAge();
  const bool frozen = mapFrozen();
  const double moved = have_pose_ ? (last_pose_pos_ - pos_at_last_update_).norm() : 0.0;
  // The fault needs an update to compare against: before the first scan the vehicle is on the
  // pad (below the map floor), which is not a freeze.
  const bool fault = frozen && !last_update_time_.isZero() && update_age >= fault_frozen_s_ &&
      moved > fault_moved_m_;

  if (frozen && !frozen_reported_) {
    ROS_WARN("[map_ros] MAP FROZEN: no scan integrated for %.1f s (cloud age %.2f s, pose age "
             "%.2f s, sync age %.2f s, out_of_map %ld, fallback_gap %ld).",
             update_age, age(last_cloud_rx_), age(last_pose_rx_), age(last_synced_),
             n_ret_out_of_map_, n_ret_fallback_gap_);
    frozen_reported_ = true;
  } else if (!frozen && frozen_reported_) {
    ROS_WARN("[map_ros] map updating again.");
    frozen_reported_ = false;
  }
  if (fault && !fault_active_)
    ROS_ERROR("[map_ros] FAULT map_frozen: map frozen %.1f s while the pose moved %.2f m.",
              update_age, moved);
  fault_active_ = fault;

  const double content_age = contentAge();
  const bool content_frozen = contentFrozen();
  const double inmap_z_frac =
      last_scan_pts_ > 0 ? double(last_scan_inmap_z_) / double(last_scan_pts_) : -1.0;
  if (content_frozen && !content_reported_) {
    ROS_ERROR("[map_ros] FAULT map_content_frozen: box content unchanged for %.1f s while the "
              "pose travelled %.1f m, although scans integrate at the normal rate (last cloud: "
              "%ld points, %.0f%% inside the map z range).",
              content_age, content_path_m_, last_scan_pts_, 100.0 * inmap_z_frac);
    content_reported_ = true;
  } else if (!content_frozen && content_reported_) {
    ROS_WARN("[map_ros] map content changing again.");
    content_reported_ = false;
  }
  const char* fault_str = fault ? "map_frozen" : (content_frozen ? "map_content_frozen" : "");

  const double cloud_hz = (n_cloud_rx_ - h_cloud_rx_) / dt;
  const double pose_hz = (n_pose_rx_ - h_pose_rx_) / dt;
  const double sync_hz = (n_synced_ - h_synced_) / dt;
  const double upd_hz = (n_integrated_ - h_integrated_) / dt;
  const double fb_hz = (n_fallback_ - h_fallback_) / dt;

  char buf[1800];
  snprintf(buf, sizeof(buf),
           "{\"t\":%.3f,\"cloud_rx\":%ld,\"pose_rx\":%ld,\"synced\":%ld,\"fallback\":%ld,"
           "\"integrated\":%ld,\"cloud_hz\":%.2f,\"pose_hz\":%.2f,\"sync_hz\":%.2f,"
           "\"fallback_hz\":%.2f,\"update_hz\":%.2f,\"ret_out_of_map\":%ld,"
           "\"ret_empty_cloud\":%ld,\"ret_fallback_gap\":%ld,\"ret_fallback_no_pose\":%ld,"
           "\"ret_dup_after_fallback\":%ld,\"depth_out_of_map\":%ld,\"gap_last_s\":%.4f,"
           "\"gap_max_abs_s\":%.4f,\"cloud_age_s\":%.3f,\"pose_age_s\":%.3f,\"sync_age_s\":%.3f,"
           "\"update_age_s\":%.3f,\"frozen\":%s,\"moved_since_update_m\":%.3f,"
           "\"pose\":[%.3f,%.3f,%.3f],\"last_out_of_map_pose\":[%.3f,%.3f,%.3f],"
           "\"content_age_s\":%.3f,\"content_moved_m\":%.3f,\"content_frozen\":%s,"
           "\"scan_pts\":%ld,\"scan_inmap_z_frac\":%.3f,"
           "\"fault\":\"%s\"}",
           now.toSec(), n_cloud_rx_, n_pose_rx_, n_synced_, n_fallback_, n_integrated_, cloud_hz,
           pose_hz, sync_hz, fb_hz, upd_hz, n_ret_out_of_map_, n_ret_empty_cloud_,
           n_ret_fallback_gap_, n_ret_fallback_no_pose_, n_ret_dup_after_fallback_,
           n_depth_out_of_map_, last_gap_, max_abs_gap_interval_, age(last_cloud_rx_),
           age(last_pose_rx_), age(last_synced_), update_age, frozen ? "true" : "false", moved,
           last_pose_pos_(0), last_pose_pos_(1), last_pose_pos_(2), last_out_of_map_pos_(0),
           last_out_of_map_pos_(1), last_out_of_map_pos_(2), content_age, content_path_m_,
           content_frozen ? "true" : "false", last_scan_pts_, inmap_z_frac, fault_str);
  std_msgs::String h;
  h.data = buf;
  health_pub_.publish(h);

  ROS_INFO_THROTTLE(1.0, "[map_health] cloud %.1f Hz pose %.1f Hz sync %.1f Hz fb %.1f Hz upd %.1f Hz"
                         " | gap %.3f (max %.3f) s | age cloud %.2f pose %.2f sync %.2f upd %.2f s"
                         " | ret oom %ld empty %ld fbgap %ld | content %.0f s %.1f m inz %.2f"
                         " | %s%s%s",
                    cloud_hz, pose_hz, sync_hz, fb_hz, upd_hz, last_gap_, max_abs_gap_interval_,
                    age(last_cloud_rx_), age(last_pose_rx_), age(last_synced_), update_age,
                    n_ret_out_of_map_, n_ret_empty_cloud_, n_ret_fallback_gap_, content_age,
                    content_path_m_, inmap_z_frac, frozen ? "FROZEN" : "ok",
                    fault ? " FAULT map_frozen" : "",
                    content_frozen ? " FAULT map_content_frozen" : "");

  h_cloud_rx_ = n_cloud_rx_;
  h_pose_rx_ = n_pose_rx_;
  h_synced_ = n_synced_;
  h_integrated_ = n_integrated_;
  h_fallback_ = n_fallback_;
  h_last_tick_ = now;
  max_abs_gap_interval_ = 0.0;
}

void MapROS::proessDepthImage() {
  proj_points_cnt = 0;

  uint16_t* row_ptr;
  int cols = depth_image_->cols;
  int rows = depth_image_->rows;
  double depth;
  Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();
  Eigen::Vector3d pt_cur, pt_world;
  const double inv_factor = 1.0 / k_depth_scaling_factor_;

  for (int v = depth_filter_margin_; v < rows - depth_filter_margin_; v += skip_pixel_) {
    row_ptr = depth_image_->ptr<uint16_t>(v) + depth_filter_margin_;
    for (int u = depth_filter_margin_; u < cols - depth_filter_margin_; u += skip_pixel_) {
      depth = (*row_ptr) * inv_factor;
      row_ptr = row_ptr + skip_pixel_;

      // // filter depth
      // if (depth > 0.01)
      //   depth += rand_noise_(eng_);

      // TODO: simplify the logic here
      if (*row_ptr == 0 || depth > depth_filter_maxdist_)
        depth = depth_filter_maxdist_;
      else if (depth < depth_filter_mindist_)
        continue;

      pt_cur(0) = (u - cx_) * depth / fx_;
      pt_cur(1) = (v - cy_) * depth / fy_;
      pt_cur(2) = depth;
      pt_world = camera_r * pt_cur + camera_pos_;
      auto& pt = point_cloud_.points[proj_points_cnt++];
      pt.x = pt_world[0];
      pt.y = pt_world[1];
      pt.z = pt_world[2];
    }
  }

  publishDepth();
}

void MapROS::publishMapAll() {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud1, cloud2;
  for (int x = map_->mp_->box_min_(0) /* + 1 */; x < map_->mp_->box_max_(0); ++x)
    for (int y = map_->mp_->box_min_(1) /* + 1 */; y < map_->mp_->box_max_(1); ++y)
      for (int z = map_->mp_->box_min_(2) /* + 1 */; z < map_->mp_->box_max_(2); ++z) {
        if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->mp_->min_occupancy_log_) {
          Eigen::Vector3d pos;
          map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (pos(2) > visualization_truncate_height_) continue;
          if (pos(2) < visualization_truncate_low_) continue;
          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud1.push_back(pt);
        }
      }
  cloud1.width = cloud1.points.size();
  cloud1.height = 1;
  cloud1.is_dense = true;
  cloud1.header.frame_id = frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud1, cloud_msg);
  map_all_pub_.publish(cloud_msg);

  // 2026-11-02: removed the second box sweep (known_volumn) and the per-call ofstream append to
  // /home/boboyu/.../curve1.txt (upstream author's path, does not exist here): the sweep fed
  // only that file, and nothing reads it.
}

void MapROS::publishMapLocal() {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::PointCloud<pcl::PointXYZ> cloud2;
  Eigen::Vector3i min_cut = map_->md_->local_bound_min_;
  Eigen::Vector3i max_cut = map_->md_->local_bound_max_;
  map_->boundIndex(min_cut);
  map_->boundIndex(max_cut);

  // for (int z = min_cut(2); z <= max_cut(2); ++z)
  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = map_->mp_->box_min_(2); z < map_->mp_->box_max_(2); ++z) {
        if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->mp_->min_occupancy_log_) {
          // Occupied cells
          Eigen::Vector3d pos;
          map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (pos(2) > visualization_truncate_height_) continue;
          if (pos(2) < visualization_truncate_low_) continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }
        // else if (map_->md_->occupancy_buffer_inflate_[map_->toAddress(x, y, z)] == 1)
        // {
        //   // Inflated occupied cells
        //   Eigen::Vector3d pos;
        //   map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
        //   if (pos(2) > visualization_truncate_height_)
        //     continue;
        //   if (pos(2) < visualization_truncate_low_)
        //     continue;

        //   pt.x = pos(0);
        //   pt.y = pos(1);
        //   pt.z = pos(2);
        //   cloud2.push_back(pt);
        // }
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_local_pub_.publish(cloud_msg);
  // 2026-11-02: occupancy_local_inflate used to be published here as an always-empty cloud (the
  // inflated-cell branch above is commented out). Keep the advertisement so RViz configs still
  // resolve the topic, but stop serialising and sending an empty message every tick.
}

void MapROS::publishUnknown() {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  Eigen::Vector3i min_cut = map_->md_->local_bound_min_;
  Eigen::Vector3i max_cut = map_->md_->local_bound_max_;
  map_->boundIndex(max_cut);
  map_->boundIndex(min_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z) {
        if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] < map_->mp_->clamp_min_log_ - 1e-3) {
          Eigen::Vector3d pos;
          map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (pos(2) > visualization_truncate_height_) continue;
          if (pos(2) < visualization_truncate_low_) continue;
          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }
      }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  unknown_pub_.publish(cloud_msg);
}

void MapROS::publishDepth() {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (int i = 0; i < proj_points_cnt; ++i) {
    cloud.push_back(point_cloud_.points[i]);
  }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  depth_pub_.publish(cloud_msg);
}

void MapROS::publishUpdateRange() {
  Eigen::Vector3d esdf_min_pos, esdf_max_pos, cube_pos, cube_scale;
  visualization_msgs::Marker mk;
  map_->indexToPos(map_->md_->local_bound_min_, esdf_min_pos);
  map_->indexToPos(map_->md_->local_bound_max_, esdf_max_pos);

  cube_pos = 0.5 * (esdf_min_pos + esdf_max_pos);
  cube_scale = esdf_max_pos - esdf_min_pos;
  mk.header.frame_id = frame_id_;
  mk.header.stamp = ros::Time::now();
  mk.type = visualization_msgs::Marker::CUBE;
  mk.action = visualization_msgs::Marker::ADD;
  mk.id = 0;
  mk.pose.position.x = cube_pos(0);
  mk.pose.position.y = cube_pos(1);
  mk.pose.position.z = cube_pos(2);
  mk.scale.x = cube_scale(0);
  mk.scale.y = cube_scale(1);
  mk.scale.z = cube_scale(2);
  mk.color.a = 0.3;
  mk.color.r = 1.0;
  mk.color.g = 0.0;
  mk.color.b = 0.0;
  mk.pose.orientation.w = 1.0;
  mk.pose.orientation.x = 0.0;
  mk.pose.orientation.y = 0.0;
  mk.pose.orientation.z = 0.0;

  update_range_pub_.publish(mk);
}

void MapROS::publishESDF() {
  double dist;
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::PointXYZI pt;

  const double min_dist = 0.0;
  const double max_dist = 3.0;

  Eigen::Vector3i min_cut = map_->md_->local_bound_min_ - Eigen::Vector3i(map_->mp_->local_map_margin_,
                                                                          map_->mp_->local_map_margin_,
                                                                          map_->mp_->local_map_margin_);
  Eigen::Vector3i max_cut = map_->md_->local_bound_max_ + Eigen::Vector3i(map_->mp_->local_map_margin_,
                                                                          map_->mp_->local_map_margin_,
                                                                          map_->mp_->local_map_margin_);
  map_->boundIndex(min_cut);
  map_->boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y) {
      Eigen::Vector3d pos;
      map_->indexToPos(Eigen::Vector3i(x, y, 1), pos);
      pos(2) = esdf_slice_height_;
      dist = map_->getDistance(pos);
      dist = min(dist, max_dist);
      dist = max(dist, min_dist);
      pt.x = pos(0);
      pt.y = pos(1);
      pt.z = -0.2;
      pt.intensity = (dist - min_dist) / (max_dist - min_dist);
      cloud.push_back(pt);
    }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);

  esdf_pub_.publish(cloud_msg);

  // ROS_INFO("pub esdf");
}
}