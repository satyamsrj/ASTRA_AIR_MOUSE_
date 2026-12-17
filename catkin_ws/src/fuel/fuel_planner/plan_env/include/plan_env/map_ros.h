#ifndef _MAP_ROS_H
#define _MAP_ROS_H

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <pcl_conversions/pcl_conversions.h>

#include <ros/ros.h>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>

#include <deque>
#include <memory>
#include <random>

using std::shared_ptr;
using std::normal_distribution;
using std::default_random_engine;

namespace fast_planner {
class SDFMap;

class MapROS {
public:
  MapROS();
  ~MapROS();
  void setMap(SDFMap* map);
  void init();
  // WS-1 2026-11-20: map liveness, read by SDFMap::getMapUpdateAge / isMapFrozen.
  double mapUpdateAge() const;
  bool mapFrozen() const;

private:
  void depthPoseCallback(const sensor_msgs::ImageConstPtr& img,
                         const geometry_msgs::PoseStampedConstPtr& pose);
  void cloudPoseCallback(const sensor_msgs::PointCloud2ConstPtr& msg,
                         const geometry_msgs::PoseStampedConstPtr& pose);
  // WS-1 2026-11-20. Raw taps on the same message_filters subscribers the synchronizer uses
  // (no extra subscription): count arrivals, buffer poses, and feed the sync fallback.
  void cloudRawCallback(const sensor_msgs::PointCloud2ConstPtr& msg);
  void poseRawCallback(const geometry_msgs::PoseStampedConstPtr& pose);
  // Integrate one world-frame cloud with the given sensor pose. Every early return is counted
  // with its reason. Returns true when the scan was fed to SDFMap::inputPointCloud.
  bool integrateCloud(const sensor_msgs::PointCloud2ConstPtr& msg,
                      const geometry_msgs::PoseStamped& pose, bool fallback);
  void healthCallback(const ros::TimerEvent& /*event*/);
  void updateESDFCallback(const ros::TimerEvent& /*event*/);
  void visCallback(const ros::TimerEvent& /*event*/);
  // Coverage accounting: how much of the arena slab is mapped and how much is left.
  void coverageCallback(const ros::TimerEvent& /*event*/);

  void publishMapAll();
  void publishMapLocal();
  void publishESDF();
  void publishUpdateRange();
  void publishUnknown();
  void publishDepth();

  void proessDepthImage();

  SDFMap* map_;
  // may use ExactTime?
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, geometry_msgs::PoseStamped>
      SyncPolicyImagePose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImagePose>> SynchronizerImagePose;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2,
                                                          geometry_msgs::PoseStamped>
      SyncPolicyCloudPose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudPose>> SynchronizerCloudPose;

  ros::NodeHandle node_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sub_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub_;
  shared_ptr<message_filters::Subscriber<geometry_msgs::PoseStamped>> pose_sub_;
  SynchronizerImagePose sync_image_pose_;
  SynchronizerCloudPose sync_cloud_pose_;

  ros::Publisher map_local_pub_, map_local_inflate_pub_, esdf_pub_, map_all_pub_, unknown_pub_,
      update_range_pub_, depth_pub_;
  ros::Timer esdf_timer_, vis_timer_, coverage_timer_;
  // Coverage report. arena_area_m2_ is the arena's own known free area at the cruise slice,
  // measured off the mesh and passed in as a param, so "percent explored" is a fraction of what
  // is actually reachable rather than of the bounding box.
  ros::Publisher coverage_pub_;
  double arena_area_m2_;
  double coverage_interval_;
  int coverage_last_known_;
  // Publish the UNKNOWN voxels of the planning box on /sdf_map/unknown, built inside the
  // coverage sweep that already visits and classifies every one of them. Upstream's
  // publishUnknown() is commented out (and scans only the local bound, not the box), which
  // left /sdf_map/unknown advertised but permanently silent -- so anything reconstructing the
  // map from topics had no way to tell unknown space from free space.
  bool publish_unknown_;

  // params, depth projection
  double cx_, cy_, fx_, fy_;
  double depth_filter_maxdist_, depth_filter_mindist_;
  int depth_filter_margin_;
  double k_depth_scaling_factor_;
  int skip_pixel_;
  string frame_id_;
  // msg publication
  double esdf_slice_height_;
  double visualization_truncate_height_, visualization_truncate_low_;
  bool show_esdf_time_, show_occ_time_;
  bool show_all_map_;
  // 2026-11-02: period (s) of the decimated clearAndInflateLocalMap + ESDF update; 0 = original
  // behaviour (inflate every scan, ESDF from the 20 Hz timer). Set from sdf_map/inflate_esdf_rate_hz.
  double inflate_esdf_period_;
  ros::Time last_inflate_time_;

  // data
  // flags of map state
  bool local_updated_, esdf_need_update_;
  // input
  Eigen::Vector3d camera_pos_;
  Eigen::Quaterniond camera_q_;
  unique_ptr<cv::Mat> depth_image_;
  vector<Eigen::Vector3d> proj_points_;
  int proj_points_cnt;
  double fuse_time_, esdf_time_, max_fuse_time_, max_esdf_time_;
  int fuse_num_, esdf_num_;
  pcl::PointCloud<pcl::PointXYZ> point_cloud_;

  normal_distribution<double> rand_noise_;
  default_random_engine eng_;

  ros::Time map_start_time_;

  // ---- WS-1 2026-11-20: map health / freeze instrumentation ----------------------------------
  // /sdf_map/health (std_msgs/String, JSON) at health_interval_. Params (map_ros/...):
  //   freeze_timeout   3.0  s without an integrated scan => mapFrozen()
  //   fault_frozen_s  30.0  frozen this long ...
  //   fault_moved_m    3.0  ... while the pose moved this far => "fault": "map_frozen"
  //   sync_fallback_s  1.0  clouds arriving but no synced pair for this long => pair manually
  //                         with the nearest buffered pose (0 disables the fallback)
  //   fallback_max_gap 0.10 max |cloud stamp - pose stamp| (s) the fallback accepts
  //   health_interval  1.0
  ros::Publisher health_pub_;
  ros::Timer health_timer_;
  double health_interval_, freeze_timeout_, fault_frozen_s_, fault_moved_m_;
  double sync_fallback_s_, fallback_max_gap_;
  // Cumulative counters.
  long n_cloud_rx_, n_pose_rx_, n_synced_, n_fallback_, n_integrated_;
  long n_ret_out_of_map_, n_ret_empty_cloud_, n_ret_fallback_gap_, n_ret_fallback_no_pose_;
  long n_depth_out_of_map_;
  // A cloud the fallback already integrated, later paired by a recovering synchronizer, is not
  // integrated twice. Stamps of fallback-integrated clouds are kept for kFallbackStampKeepS
  // (longer than the 100-deep sync queue at 10 Hz) and at most kFallbackStampMax entries;
  // the set is cleared on a stamp/clock reset (time going backwards).
  void pruneFallbackStamps(const ros::Time& cloud_stamp);
  long n_ret_dup_after_fallback_;
  std::deque<ros::Time> fallback_stamps_;
  ros::Time last_fallback_time_;
  // Snapshot of the counters at the previous health tick, for per-interval rates.
  long h_cloud_rx_, h_pose_rx_, h_synced_, h_integrated_, h_fallback_;
  ros::Time h_last_tick_;
  ros::Time last_cloud_rx_, last_pose_rx_, last_synced_, last_update_time_;
  // Scan-to-pose stamp gap (cloud stamp - pose stamp) of the last pair, and the largest |gap|
  // since the previous health tick.
  double last_gap_, max_abs_gap_interval_;
  bool have_pose_;
  Eigen::Vector3d last_pose_pos_, pos_at_last_update_, last_out_of_map_pos_;
  std::deque<geometry_msgs::PoseStampedConstPtr> pose_buf_;
  bool frozen_reported_, fault_active_;

  // ---- 2026-11-21: CONTENT freeze (fix_2026-11-21/freeze/NOTES.md) ---------------------------
  // update_age_s / mapFrozen() measure integration. In the 12-21 Nov freezes integration ran at
  // 10 Hz while the box content (free/occ/unknown counts) did not change for 125-610 s, so the
  // health said "ok". The content signature is taken from the coverage sweep (coverageCallback);
  // the path length is accumulated from the pose stream since the last content change.
  // Params (map_ros/...):
  //   content_freeze_s  30.0  content unchanged this long ...
  //   content_moved_m    3.0  ... while the pose travelled this far => "content_frozen": true,
  //                           "fault": "map_content_frozen". 0 or less for either disables it.
  // Diagnostic per scan: points of the last integrated cloud and the fraction inside the map's
  // z range (a cloud shifted out of the map vertically integrates but changes nothing).
  double content_freeze_s_, content_moved_m_;
  long content_sig_[3];
  bool content_init_, content_have_pos_, content_reported_;
  ros::Time content_change_time_;
  double content_path_m_;
  Eigen::Vector3d content_last_pos_;
  long last_scan_pts_, last_scan_inmap_z_;
  double contentAge() const;
  bool contentFrozen() const;

  friend SDFMap;
};
}

#endif