// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <ros/ros.h>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Range.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <deque>
#include <livox_ros_driver2/CustomMsg.h>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
// Matched fraction (effective / downsampled points) of the last IEKF iteration, published per scan
// on /Fast_LIO/match_frac. Trial run 20261022_181206: it fell to 3-13% (usual 35-50%) for ~35 s
// before the slide that the mission tree's slip check caught; the tree re-localises on it.
double g_match_frac = 1.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
int lidar_type;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::Imu::ConstPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);
// NIDAR: fixed rotation from the IMU's own axes to FAST-LIO's body axes (mapping/imu_to_body_R,
// row-major). Identity unless the LiDAR+IMU housing is mounted tilted: a Mid-360 pitched on its
// mount reports its built-in IMU in the tilted housing frame, and FAST-LIO plants camera_init on
// the body at start-up, so without this the whole map (and z) would be built tilted. Rotating
// the samples is a change of basis only (same point, rigid mount), so it is exact.
M3D Imu_R_to_body(Eye3d);
bool imu_rot_en = false;
// NIDAR: multiplies the IMU's angular velocity into rad/s (mapping/imu_gyr_scale): 1 for rad/s,
// 0.0174533 for a driver that reports deg/s (HesaiLidar_ROS_2.0 passes the SDK's values through
// unconverted). Acceleration needs no scale: IMU_Processing rescales it by g / |mean| at init.
double imu_gyr_scale = 1.0;

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;

// 2026-11-22 non-finite state guard (nidar_analysis/dropouts_2026-11-22/NOTES.md). In runs
// 20261122_121913 (t=170.808) and 20261120_153024 (t=873.964) one update left x, y, attitude and
// velocity NaN; /Fast_LIO/odometry published that NaN once (z survived only because it is
// replaced by the rangefinder pin), then every later scan was undistorted with the NaN state and
// voxel-filtered to nothing ("No point, skip this scan!" to the end of the run). Nothing ever
// recovered it. The guard keeps the last finite posterior, refuses a non-finite one, and logs
// what went into the update so the trigger can be identified next time.
typedef esekfom::esekf<state_ikfom, 12, input_ikfom>::cov KfCov;
state_ikfom g_last_good_x;
KfCov       g_last_good_P;
bool        g_have_last_good = false;
int         g_nonfinite_count = 0;
inline bool state_finite(const state_ikfom &x)
{
    return x.pos.allFinite() && x.vel.allFinite() && x.rot.coeffs().allFinite() &&
           x.bg.allFinite() && x.ba.allFinite();
}
vect3 pos_lid;

nav_msgs::Path path;
nav_msgs::Odometry odomAftMapped;
geometry_msgs::Quaternion geoQuat;
geometry_msgs::PoseStamped msg_body_pose;

// Fixed-altitude 2D flight: published odometry Z is pinned to the TFmini-informed height instead
// of FAST-LIO's raw LiDAR-SLAM Z estimate, so FUEL's own map-building/tracking-divergence checks
// never see a drifting height. X/Y/yaw remain FAST-LIO's own untouched SLAM solve: only this one
// field is overridden, at the publish boundary (publish_odometry(), below), not inside the IKFoM
// filter. See PLANNING_DOCS/fixed_altitude_2d_flight_architecture_2026-09-03.md Sec 13.
//
// The pin is applied ONLY while a fresh, in-range TFmini sample backs it (g_range_valid plus the
// g_range_timeout age check in publish_odometry). If the rangefinder has never been seen or has
// gone stale, publish_odometry falls through to FAST-LIO's own Z rather than asserting a height.
//
// That fallback is not a nicety, it is the whole safety property. An earlier revision seeded this
// variable with a plain 1.4 default and pinned unconditionally, so when the sensor was absent
// entirely FAST-LIO reported a rock-steady 1.4 m while the vehicle sat on the ground. That value
// reached EKF2 through relay_odometry -> /mavros/vision_pose/pose, so PX4 believed it was already
// at its 1.5 m takeoff altitude, armed, logged "Takeoff detected" and never climbed. Degrading to
// a noisier but real Z is always safer than publishing a confident fabricated one.
double g_pinned_height_camera_init = 0.0;
bool   g_range_valid = false;
double g_last_range_time = 0.0;

// Age beyond which a TFmini sample stops being trusted, seconds. Deliberately matches the
// range_timeout default in config/flight_envelope_guard.yaml so both watchdogs trip together.
double g_range_timeout = 1.0;

// Usable measurement band of the rangefinder, metres. These are the TFmini Plus's own operating
// limits and are deliberately NOT read from the incoming message's min_range/max_range fields.
// libgazebo_ros_range.so populates those from the <ray><range> element (0.06 / 35 m), not from the
// plugin's <minRange>/<maxRange>, and 35 m is exactly the value the ray sensor reports when the
// beam hits NOTHING. A bounds test written against msg->max_range therefore compares 35.0 > 35.0,
// accepts the no-return sentinel, and pins the published altitude to ~35 m. That is what happened
// on 2026-09-04: after the vehicle touched down, FAST-LIO published z = 34.95 for the rest of the
// run, relay_odometry clamped it to its 10 m ceiling, and PX4 sat on the ground convinced it was
// 10 m up. Gate on the sensor's real band instead, so both the 35 m no-return and the 0 m
// underflow are rejected outright.
double g_range_min = 0.10;
double g_range_max = 12.0;

// Obstacle gate for the rangefinder (see rangeCb). A reading this much SHORTER than the current
// floor-referenced height is an object under the vehicle, not a descent. 0.20 m is above the
// TFmini's sample-to-sample noise and attitude-tilt effects at cruise, and below the smallest
// object we must ignore (a 0.5 m seated survivor). <= 0 disables the gate.
double g_range_obstacle_step  = 0.20;
// Longest an obstacle pass may last before the short reading is accepted as the floor, seconds.
// Was 10 s until 2026-10-29: of 321 passes in that day's 21 runs the longest real one was 3.7 s
// (p99 1.7 s), and all three that reached 10 s were the vehicle falling or sinking (runs
// 20261029_051238, _053845, _061008). The offset tracking below already shows a real descent; this
// bounds the error a misread edge can leave in the offset.
double g_range_obstacle_max_s = 2.0;
// While over an obstacle, a change this large between two consecutive readings is an edge of it,
// metres. Smaller changes are the vehicle's own vertical motion: 0.12 m per reading is 1.2 m/s at
// the simulated TFmini's 10 Hz, well above cruise climb and sink rates.
double g_range_edge_step      = 0.12;
// A short reading is only accepted as a floor change once the vehicle has MOVED this far
// horizontally since the pass began, metres: a real floor change is met by travelling, a hover over
// an object is never one. Run 20261029_120516 hovered over a survivor, re-anchored onto the head
// after 2 s, FAST-LIO z dropped 0.38 m and the flight crashed.
double g_range_reanchor_travel = 0.5;
// Hard cap on a pass whatever the travel (a hover that really is over a new floor), seconds.
double g_range_obstacle_hard_max_s = 20.0;
bool   g_range_rejecting      = false;
double g_range_reject_start   = 0.0;
double g_range_reject_x       = 0.0;   // FAST-LIO position when the pass began, m
double g_range_reject_y       = 0.0;
double g_range_obstacle_offset = 0.0;  // height of what is under the beam above the floor, m
double g_range_prev_h         = 0.0;   // previous in-band reading, as a camera_init height

// THE TWO CONSTANTS BELOW DEFINE THE ALTITUDE DATUM FOR THE WHOLE STACK. Get either wrong and
// every consumer of /Fast_LIO/odometry silently flies to the wrong height. Both are params, and
// both are generated from mission_config.yaml -- do not hardcode either again.
//
// Vertical offset from base_link DOWN to the TFmini's beam origin, metres. Must equal the
// tfmini_lidar mount pose in the vehicle SDF, and PX4's EKF2_RNG_POS_Z in the airframe file.
// Default is the X500 value; 0.05 was the iris's.
double g_tfmini_mount_offset = 0.0573;

// Per-scan localisation diagnostics. Six runs on 2026-09-08 all failed the same way: the pose
// held a stable ~0.4 m error for tens of seconds and then diverged to metres in about two,
// after which PX4 lost xy_valid and blind-landed mid-arena. Nothing observable from OUTSIDE
// FAST-LIO (yaw rate, speed, wall distance, altitude, "No Effective Points") separated the one
// successful run from the failures, so this logs the filter's own view of each scan. Pure
// observation: it computes and prints, and changes no estimate.
bool g_liodiag_en = true;

// Accelerometer-bias divergence guard. Measured 20260908_131910 with the diagnostics above:
// the least-constrained direction was vertical (weak ~ (0,0,-1)) for the entire flight, because
// a drone holding altitude in a walled arena sees mostly VERTICAL walls whose normals are
// horizontal -- they pin X and Y and leave Z nearly free, and the VLP-16's +-15 deg vertical FOV
// catches little floor or ceiling. With Z unobservable the filter cannot separate real vertical
// acceleration from accelerometer bias, so ba absorbed the difference and grew monotonically
// 0.0398 -> 0.4717 m/s^2 over 36 s. Velocity then ran away (0.5 -> 1.0 -> 3.0 -> 15.4 -> 31.3
// m/s) and the horizontal error followed it to 61.7 m, ending in an fd_roll crash.
//
// The rangefinder that could observe Z is pinned onto the PUBLISHED odometry only (see
// publish_odometry) and never reaches the filter state, so the pinned output looked healthy
// while the internal state rotted. Correcting that properly means adding a range measurement
// update to the ESEKF; this guard is the bounded stopgap: a real IMU bias is small and roughly
// constant, so a magnitude beyond ba_max is divergence rather than estimation, and clamping it
// keeps the runaway from reaching velocity. It bounds the CONSEQUENCE, not the cause.
// DISABLED 20260908 after measuring it. Clamping ba made things WORSE: in run 20260908_133033
// velocity sat at 0.3-0.7 m/s while ba grew freely, and began running away on the exact sample
// the clamp engaged (t=145.0, ba pinned at 0.300) -- 1.5 -> 6.4 -> 21.5 -> 126.5 m/s, against
// 31.3 m/s unclamped, and coverage fell 86.1% -> 68.4%. The bias growth is the filter's only
// outlet for vertical acceleration it cannot observe; closing it pushes the same error into
// velocity, which is far more damaging. Left here as a recorded negative result.
bool   g_ba_clamp_en  = false;

// Z observability aid. The diagnostics show the least-constrained direction is vertical
// (weak ~ (0,0,+-1)) for essentially every scan: a drone holding altitude in a walled arena sees
// mostly VERTICAL walls, whose normals are horizontal, so they pin X and Y and leave Z nearly
// free. The rangefinder that could observe Z was applied only to the PUBLISHED odometry (see
// publish_odometry), so the filter never saw it -- the output looked correct while the state
// drifted, and ba absorbed the unexplained vertical acceleration.
//
// This feeds the same reading into the STATE, as a gentle proportional correction rather than a
// hard set: it ADDS the missing information instead of removing the filter's outlet, which is
// the mistake the (now disabled) ba clamp made. Guarded by the same freshness test as the
// publish-time pin, and by a maximum correction so one bad reading cannot yank the state.
bool   g_zpin_state_en   = true;
double g_zpin_gain       = 0.30;   // fraction of the residual applied per scan
double g_zpin_max_corr   = 1.00;   // m; ignore residuals larger than this
// 2026-11-21 map-freeze fix. publish_odometry() replaces Z with the pinned rangefinder height,
// but /cloud_registered was transformed with the raw state Z. Once the state left the pin's
// +/- zpin_max_correction window nothing pulled it back (the pin just stopped acting): in the
// seven freeze runs of 12-21 Nov the state sank 16-37 m while the published odometry stayed at
// the true height, every registered point landed below FUEL's map floor, and FUEL's map stopped
// changing although it integrated 10 scans/s (fix_2026-11-21/freeze/NOTES.md).
//   publish/cloud_z_align    shift /cloud_registered by (pinned Z - state Z) whenever the
//                            odometry is pinned, so cloud and odometry share one vertical datum
//   mapping/zpin_reanchor_s  > 0: a residual beyond zpin_max_correction that persists this long
//                            re-anchors the state Z to the pin (and zeroes vz). 0 = off (as before)
bool   g_cloud_z_align   = true;
double g_zpin_reanchor_s = 0.0;
double g_zpin_far_since  = -1.0;   // lidar time the residual first exceeded max_corr (-1: not)

// Z as a MEASUREMENT (2026-10-08), replacing the post-update ZPIN nudge when enabled. ZPIN moves
// the state after the update, so the filter never learns from it: velocity and accelerometer
// bias are not corrected. Measured on every flight that day: ba jumps 0.03 -> ~0.2 m/s^2 during
// the takeoff climb and stays; outside the arena the far floor hides it, but inside the open-top
// arena (walls only, weak direction vertical) that bias integrated into vertical velocity, the
// state sank 0.7 m below the rangefinder, matches collapsed and velocity ran to 45 m/s ~35 s into
// exploration. As one more row in the update (target = the obstacle-gated rangefinder height
// above), the climb and every scan after it inform velocity and bias through the covariance.
// Published Z is unchanged: still the pinned rangefinder height (publish_odometry).
bool   g_zrow_en    = false;
double g_zrow_sigma = 0.05;        // m, 1-sigma: TFmini noise, floor texture, tilt
double g_zrow_gate  = 1.00;        // m; a residual larger than this is not fused (bad reading)
bool   g_zrow_now   = false;       // this scan carries the z row
double g_ba_max       = 0.30;   // m/s^2 (unused while disabled)

// World height of the camera_init origin, metres: FAST-LIO plants camera_init wherever base_link
// sits when it initialises, i.e. the spawn height (pad thickness + belly clearance). This is the
// SAME number flight_envelope_guard.py reads as spawn_world_z, and the same one the world->map
// static TF carries -- all three must agree or they describe different frames while claiming to
// share one. Default is the X500 value; 0.1 was the iris's (pad 0.03 + belly 0.07).
//
// This was hardcoded as a literal 0.1 until 2026-09-06, and the airframe migration moved the
// vehicle to 0.26 without it. Measured consequence, from the run that day: the published Z ran
// 0.15 m high, FUEL's start_pt landed ABOVE its own map ceiling (box_max_z 1.44) on 99.2% of
// replans, the kinodynamic search could not expand a single node from an out-of-box start, and
// 10314 of 10388 plan attempts failed -- which the vehicle showed as hovering in place for up to
// 125 s at a time between short bursts of motion. It also put PX4 in a fight with itself, since
// EKF2 fuses this Z as vision VPOS alongside the same rangefinder it is derived from.
double g_camera_init_world_z = 0.26;

void rangeCb(const sensor_msgs::Range::ConstPtr& msg)
{
    // Drop NaN/inf and out-of-band readings rather than pinning to them. See g_range_min/max above
    // for why this deliberately does not use msg->min_range / msg->max_range.
    if (!std::isfinite(msg->range) || msg->range < g_range_min || msg->range > g_range_max)
    {
        ROS_WARN_THROTTLE(2.0,
            "[FAST-LIO] ignoring out-of-band /tfmini/range %.2f m (valid %.2f-%.2f); "
            "Z stays unpinned until a usable reading returns",
            msg->range, g_range_min, g_range_max);
        return;
    }

    // TFmini measures sensor-to-floor distance. Convert to base_link altitude by adding the mount
    // offset, then to camera_init with the same rigid transform flight_envelope_guard.py uses
    // (zw = zc + spawn_world_z), inverted:
    //     zc = zw - spawn_world_z = (range + mount_offset) - camera_init_world_z
    const double h_new = msg->range + g_tfmini_mount_offset - g_camera_init_world_z;
    const double now = ros::Time::now().toSec();

    // Obstacle gate. The beam measures to whatever is under the vehicle, and the floor is the
    // LOWEST surface in the arena, so an object (survivor, debris, furniture) can only make the
    // reading SHORTER. A sudden shortening is therefore an obstacle, not a descent: accept it and
    // the altitude datum jumps up by the object's height, and the whole stack climbs to "get back"
    // to cruise. Run 20261001_161018: each pass over a 0.5 m survivor read 1.21-1.36 m instead of
    // ~1.65, EKF2 ratcheted 0.5 m high and never recovered, the vehicle cruised at 2.2 m, its
    // start point left FUEL's map box and coverage stalled at 52%.
    //
    // While over the object, keep FOLLOWING the range with the object's height added back
    // (g_range_obstacle_offset), instead of holding the height constant. Holding assumed the true
    // height barely moves during a pass; when the vehicle was already sinking it hid the descent
    // from PX4 for the whole hold and it flew into the floor (runs 20261029_053845, _062025). An
    // edge of the object is a JUMP between consecutive readings and goes into the offset; a smooth
    // change is the vehicle climbing or sinking and passes straight through. Longer readings are
    // the floor reappearing: the exit jump takes the offset back to ~0 and ends the pass. A pass
    // that persists past g_range_obstacle_max_s AND over which the vehicle has travelled
    // g_range_reanchor_travel horizontally is accepted as the floor and re-anchors; a hover keeps
    // following the object, up to g_range_obstacle_hard_max_s.
    if (g_range_valid && g_range_obstacle_step > 0.0)
    {
        if (!g_range_rejecting)
        {
            if (h_new < g_pinned_height_camera_init - g_range_obstacle_step)
            {
                g_range_rejecting = true;
                g_range_reject_start = now;
                g_range_reject_x = state_point.pos(0);
                g_range_reject_y = state_point.pos(1);
                g_range_obstacle_offset = g_pinned_height_camera_init - h_new;
                ROS_WARN("[FAST-LIO] range %.2f m is %.2f m shorter than the floor height %.2f; "
                         "treating as an obstacle under the vehicle, following the range above it",
                         msg->range, g_range_obstacle_offset, g_pinned_height_camera_init);
            }
        }
        else
        {
            const double jump = h_new - g_range_prev_h;
            if (std::fabs(jump) >= g_range_edge_step)
                g_range_obstacle_offset -= jump;
            if (g_range_obstacle_offset < g_range_edge_step)
            {
                ROS_WARN("[FAST-LIO] floor visible again after %.1f s (range %.2f m); resuming "
                         "rangefinder altitude", now - g_range_reject_start, msg->range);
                g_range_rejecting = false;
            }
            else if (now - g_range_reject_start >= g_range_obstacle_max_s)
            {
                const double travel = std::hypot(state_point.pos(0) - g_range_reject_x,
                                                 state_point.pos(1) - g_range_reject_y);
                if (travel >= g_range_reanchor_travel ||
                    now - g_range_reject_start >= g_range_obstacle_hard_max_s)
                {
                    ROS_ERROR("[FAST-LIO] range has read short for %.1f s; accepting it as a genuine "
                              "floor change and re-anchoring the altitude datum",
                              now - g_range_reject_start);
                    g_range_rejecting = false;
                }
                else
                {
                    ROS_WARN_THROTTLE(5.0,
                        "[FAST-LIO] holding over an object for %.1f s (travelled %.2f m < %.2f m); "
                        "hovering, so not re-anchoring the altitude datum",
                        now - g_range_reject_start, travel, g_range_reanchor_travel);
                }
            }
            if (!g_range_rejecting)
                g_range_obstacle_offset = 0.0;
        }
    }

    g_range_prev_h = h_new;
    g_pinned_height_camera_init = h_new + g_range_obstacle_offset;
    g_last_range_time = now;
    g_range_valid = true;
}

// ---- Optical-flow velocity aid (2026-10-08) ----------------------------------------------------
// Out in an open hall with one flat wall in view, the scans fix the distance to that wall but
// barely constrain position ALONG it: only the door jambs and what is seen through the door
// face that way (14 of ~460 matched points from 7 m out, measured). The filter then slid along
// the wall by up to 0.85 m, built that slide into the map, and kept it. A downward flow sensor
// measures horizontal velocity over the floor regardless of walls, so each scan also gets
//     pos(k) = pos(k-1, posterior) + R * v_flow * dt        (x and y rows)
// with variance (sigma_v * dt)^2. Where the scans are strong (towards a wall) they still
// dominate; where they are weak, flow holds the vehicle, so the map is built without the slide.
// The IESKF only takes Jacobians on the first 12 states, so the flow enters as this per-scan
// displacement on position; the prior's position/velocity correlation carries it into velocity.
// Input: geometry_msgs/TwistWithCovarianceStamped of the IMU body's velocity in body axes
// (nidar_slam flow_velocity.py, from PX4's OPTICAL_FLOW_RAD), stamped at mid-integration.
struct FlowSample { double t, vx, vy, var; };
bool   g_flow_en      = false;
double g_flow_sigma_min = 0.05;   // m/s: floor on the per-scan velocity sigma
// Degeneracy gate (2026-10-14). Flow everywhere, even down-weighted, fought the LiDAR where the
// LiDAR was strong: flow's errors are correlated (scale, lens height), so each scan's row is not
// new information, and its 1-2 % scale error integrated into 1-2 m drift in 2/5 runs. The slide
// flow is for is along a flat wall, where the matched points' normals give the LiDAR almost no
// grip. So, per scan: M = sum over matched points of n_xy n_xy^T (horizontal information of the
// point-to-plane rows, in LiDAR-point units); flow goes in only along an eigenvector of M whose
// eigenvalue is below degen_info_min. Elsewhere the LiDAR runs alone, as without flow.
bool   g_flow_degen_only = false;
double g_flow_degen_info_min = 10.0;
int    g_flow_dirs_last = 0;      // flow directions fused in the last h_share_model call

// ---- Flow consistency gate (2026-10-22) ----------------------------------------------------
// degen_only fuses flow only where the LiDAR has little information. Run 20261022_085611 slid
// 1.4 m in 3.5 s where it had plenty (smallest horizontal eigenvalue ~90 by ray-cast, against
// the gate's 10): the scans were matched confidently but WRONGLY (most likely to the far face
// of a thin wall), FAST-LIO's velocity missed the vehicle's turn by up to 0.87 m/s, and the flow
// -- which was right -- stayed out. So: compare FAST-LIO's posterior horizontal velocity with
// the flow's every scan (smoothed over fc_tau). When they disagree by more than fc_dv_on for
// fc_hold_s, distrust the LiDAR ALONG THE DISPUTED AXIS: h_share_model strips that component
// from every point row, so the existing degen_only rule sees the axis as weak and fuses flow
// along it, while the LiDAR keeps constraining the other horizontal axis, height and attitude.
// Release when the LiDAR's own preferred correction along the axis (fc_pull: one Gauss-Newton
// step from the point rows alone) has stayed under fc_release_m for fc_release_s -- the scans
// agree with the flow-held pose again -- or after fc_max_s, after which the gate rests for
// fc_cooldown_s and the mission's own slip / divergence checks take over.
bool   g_fc_en = false;
double g_fc_dv_on = 0.30, g_fc_hold_s = 0.3, g_fc_tau = 0.5;
double g_fc_release_m = 0.05, g_fc_release_s = 1.0, g_fc_max_s = 20.0, g_fc_cooldown_s = 10.0;
bool   g_fc_active = false;
Eigen::Vector2d g_fc_dir(1, 0), g_fc_err(0, 0);
double g_fc_over_since = -1, g_fc_start = 0, g_fc_agree_since = -1, g_fc_rest_until = -1;
double g_fc_pull = 0, g_fc_pull_info = 0;   // set by h_share_model while active
int    g_fc_trips = 0;
// Second trigger, for SLOW slips: the disagreement integrated over fc_window_s (a displacement,
// m). Recording run 20261022_132338 slid 0.6 m over 10 s with the velocity disagreement mostly
// 0.1-0.3 m/s -- under fc_dv_on throughout -- where geometry was weak (eig ~8-19, flow fused on
// a handful of scans). Healthy flow scale error is ~2 %, i.e. ~0.03 m over 3 s at 0.5 m/s.
double g_fc_window_s = 3.0, g_fc_disp_on = 0.25;   // disp_on <= 0 disables this trigger
std::deque<std::pair<double, Eigen::Vector2d>> g_fc_hist;   // (t, e * dt) per scan

// ---- Scan-to-map matching for an indoor arena (2026-10-22; off/unchanged by default) ----------
// Back-face rejection: the arena's walls are 0.2-0.3 m thick, so both faces of one wall sit in
// the same 0.5 m map voxels and a scan point on the face in view can be matched to a plane fitted
// on the far face, which pulls the pose by up to the wall thickness, always the same way for a
// given viewing side -- the "double-side issue" (Zhou, Koppel & Kaess, RA-L 2021), the leading
// suspect for the repeatable slides beside the wall stub at world (0.5, 2-4). Every map point
// stores the direction to the LiDAR that saw it (in its otherwise unused normal fields); a match
// is rejected when most of its 5 neighbours were seen from the other side of the fitted plane
// than the current LiDAR. A missing match is benign (the flow covers weak axes); a wrong one is
// not. match_max_sqdist: how far (squared) the 5th neighbour may be; upstream 5 m^2 (2.24 m) is
// a scale for outdoor scenes, not 2 m rooms.
bool   g_backface_reject = false;
int    g_backface_min_votes = 3;
double g_match_max_sqdist = 5.0;
int    g_backface_rejected = 0;   // last scan, for LIODIAG
int    g_flow_dirs_hist[3] = {0, 0, 0};
double g_flow_max_gap   = 0.30;   // s: a longer scan gap is not bridged
double g_flow_max_lag   = 0.20;   // s: newest sample must be at most this older than the scan end
std::deque<FlowSample> g_flow_buf;
std::mutex g_flow_mtx;
bool   g_flow_have_prev = false;  // posterior position and time of the previous scan
double g_flow_prev_t = 0.0;
V3D    g_flow_prev_pos(0, 0, 0);
bool   g_flow_rows = false;       // this scan carries flow rows
double g_flow_vx = 0, g_flow_vy = 0, g_flow_dt = 0, g_flow_sigma_d = 1.0;
int    g_flow_n = 0;

void flowCb(const geometry_msgs::TwistWithCovarianceStamped::ConstPtr &msg)
{
    const double var = std::max(msg->twist.covariance[0], msg->twist.covariance[7]);
    if (!std::isfinite(msg->twist.twist.linear.x) || !std::isfinite(msg->twist.twist.linear.y) ||
        !(var > 0.0))
        return;
    std::lock_guard<std::mutex> lk(g_flow_mtx);
    g_flow_buf.push_back({msg->header.stamp.toSec(), msg->twist.twist.linear.x,
                          msg->twist.twist.linear.y, var});
    while (!g_flow_buf.empty() && g_flow_buf.front().t < msg->header.stamp.toSec() - 2.0)
        g_flow_buf.pop_front();
}

// Decide, once per scan before the update, whether flow rows go in and with what velocity.
void prepare_flow_rows(double t_end)
{
    g_flow_rows = false;
    g_flow_n = 0;
    if (!g_flow_en || !g_flow_have_prev) return;
    const double dt = t_end - g_flow_prev_t;
    if (dt <= 0.0 || dt > g_flow_max_gap) return;
    double sw = 0, svx = 0, svy = 0, newest = -1e18;
    {
        std::lock_guard<std::mutex> lk(g_flow_mtx);
        // Samples covering this scan's interval; flow arrives later than the scan, so the ones
        // just before it stand in for the most recent part (velocity changes slowly).
        for (const auto &f : g_flow_buf)
        {
            if (f.t < g_flow_prev_t - g_flow_max_lag || f.t > t_end) continue;
            const double w = 1.0 / f.var;
            sw += w; svx += w * f.vx; svy += w * f.vy;
            newest = std::max(newest, f.t);
            g_flow_n++;
        }
    }
    if (g_flow_n == 0 || newest < t_end - g_flow_max_lag) return;
    g_flow_vx = svx / sw;
    g_flow_vy = svy / sw;
    g_flow_dt = dt;
    g_flow_sigma_d = std::max(std::sqrt(1.0 / sw), g_flow_sigma_min) * dt;
    g_flow_rows = true;
}

// Once per scan, after the update (posterior in s, previous posterior still in g_flow_prev_pos).
void flow_consistency_step(double t, const state_ikfom &s)
{
    if (!g_fc_en) return;
    if (!g_flow_rows)
    {
        // No flow this scan: nothing to hold the disputed axis with, so do not leave it free.
        if (g_fc_active)
        {
            g_fc_active = false;
            ROS_WARN("[FLOWGATE] released: no usable flow (LiDAR back on all axes)");
        }
        g_fc_over_since = -1;
        return;
    }
    const V3D vf = s.rot * V3D(g_flow_vx, g_flow_vy, 0.0);
    const Eigen::Vector2d vl((s.pos(0) - g_flow_prev_pos(0)) / g_flow_dt,
                             (s.pos(1) - g_flow_prev_pos(1)) / g_flow_dt);
    const Eigen::Vector2d e = vl - Eigen::Vector2d(vf(0), vf(1));
    g_fc_err += std::min(1.0, g_flow_dt / g_fc_tau) * (e - g_fc_err);
    g_fc_hist.emplace_back(t, e * g_flow_dt);
    while (!g_fc_hist.empty() && g_fc_hist.front().first < t - g_fc_window_s) g_fc_hist.pop_front();
    Eigen::Vector2d disp(0, 0);
    for (const auto &h : g_fc_hist) disp += h.second;
    if (!g_fc_active)
    {
        const bool slow = g_fc_disp_on > 0 && disp.norm() > g_fc_disp_on;
        if (t < g_fc_rest_until || (g_fc_err.norm() <= g_fc_dv_on && !slow))
        {
            g_fc_over_since = -1;
            return;
        }
        if (g_fc_over_since < 0) g_fc_over_since = t;
        if (!slow && t - g_fc_over_since < g_fc_hold_s) return;
        g_fc_active = true;
        g_fc_dir = slow ? disp.normalized() : g_fc_err.normalized();
        g_fc_start = t;
        g_fc_agree_since = -1;
        g_fc_pull = 0;
        g_fc_trips++;
        ROS_WARN("[FLOWGATE] t=%.2f FAST-LIO and flow disagree by %.2f m/s (%.2f m over %.1f s) "
                 "along (%.2f,%.2f): LiDAR distrusted on that axis, flow holds it (trip %d, %s)",
                 t, g_fc_err.norm(), disp.norm(), g_fc_window_s, g_fc_dir(0), g_fc_dir(1),
                 g_fc_trips, slow ? "slow" : "fast");
        g_fc_hist.clear();
        return;
    }
    const bool agree = std::fabs(g_fc_pull) < g_fc_release_m;
    if (agree) { if (g_fc_agree_since < 0) g_fc_agree_since = t; }
    else g_fc_agree_since = -1;
    ROS_INFO_THROTTLE(1.0, "[FLOWGATE] active %.1f s: LiDAR pull %.3f m (info %.1f) along "
                      "(%.2f,%.2f), flow v=(%.2f,%.2f)", t - g_fc_start, g_fc_pull,
                      g_fc_pull_info, g_fc_dir(0), g_fc_dir(1), vf(0), vf(1));
    const bool settled = g_fc_agree_since >= 0 && t - g_fc_agree_since >= g_fc_release_s;
    const bool timeout = t - g_fc_start > g_fc_max_s;
    if (settled || timeout)
    {
        g_fc_active = false;
        g_fc_over_since = -1;
        g_fc_err.setZero();
        g_fc_hist.clear();
        if (timeout) g_fc_rest_until = t + g_fc_cooldown_s;
        ROS_WARN("[FLOWGATE] t=%.2f released after %.1f s: %s", t, t - g_fc_start,
                 settled ? "scans agree with the flow-held pose again"
                         : "still disagreeing at fc_max_s; resting, mission checks take over");
    }
}

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg) 
{
    mtx_buffer.lock();
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    // lidar_type 5: the scan starts at its earliest point (preprocess.h scan_t0), not at whatever
    // the driver put in the header.
    const double t_scan = p_pre->lidar_type == XYZIRT_ABS ? p_pre->scan_t0 : msg->header.stamp.toSec();
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(t_scan);
    last_timestamp_lidar = t_scan;
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver2::CustomMsg::ConstPtr &msg) 
{
    mtx_buffer.lock();
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }
    last_timestamp_lidar = msg->header.stamp.toSec();
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

static long g_imu_nonfinite_count = 0;   // 2026-11-22: IMU samples dropped as non-finite

void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in) 
{
    publish_count ++;
    // 2026-11-22: drop a non-finite IMU sample (NaN/inf accel, gyro or stamp) before it reaches
    // the buffer: one such sample propagates NaN into the whole state (see the non-finite state
    // guard), so losing one 200 Hz sample is far cheaper.
    {
        const auto &a = msg_in->linear_acceleration, &w = msg_in->angular_velocity;
        if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
            !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z) ||
            !std::isfinite(msg_in->header.stamp.toSec()))
        {
            ++g_imu_nonfinite_count;
            ROS_ERROR_THROTTLE(1.0, "[FAST-LIO] NON-FINITE IMU sample dropped (stamp %.3f, acc %f %f %f, "
                               "gyr %f %f %f; %ld dropped so far)", msg_in->header.stamp.toSec(),
                               a.x, a.y, a.z, w.x, w.y, w.z, g_imu_nonfinite_count);
            return;
        }
    }
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    msg->header.stamp = ros::Time().fromSec(msg_in->header.stamp.toSec() - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        ros::Time().fromSec(timediff_lidar_wrt_imu + msg_in->header.stamp.toSec());
    }

    if (imu_gyr_scale != 1.0)
    {
        msg->angular_velocity.x *= imu_gyr_scale;
        msg->angular_velocity.y *= imu_gyr_scale;
        msg->angular_velocity.z *= imu_gyr_scale;
    }

    if (imu_rot_en)
    {
        const V3D acc = Imu_R_to_body * V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
        const V3D gyr = Imu_R_to_body * V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
        msg->linear_acceleration.x = acc(0); msg->linear_acceleration.y = acc(1); msg->linear_acceleration.z = acc(2);
        msg->angular_velocity.x = gyr(0); msg->angular_velocity.y = gyr(1); msg->angular_velocity.z = gyr(2);
    }

    double timestamp = msg->header.stamp.toSec();

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        ROS_WARN("imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();


        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            ROS_WARN("Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }
        if(lidar_type == MARSIM)
            lidar_end_time = meas.lidar_beg_time;

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = imu_buffer.front()->header.stamp.toSec();
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = imu_buffer.front()->header.stamp.toSec();
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        {
            // Direction to the LiDAR that saw this point (back-face rejection, see above).
            PointType &w = feats_down_world->points[i];
            V3D v = pos_lid - V3D(w.x, w.y, w.z);
            const double n = v.norm();
            if (g_backface_reject && n > 1e-3) v /= n; else v.setZero();
            w.normal_x = v(0); w.normal_y = v(1); w.normal_z = v(2);
        }
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const ros::Publisher & pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        // Same condition as publish_odometry(): while the odometry Z is the pinned rangefinder
        // height, the cloud must use that datum too (see g_cloud_z_align).
        double z_shift = 0.0;
        if (g_cloud_z_align && g_range_valid &&
            (ros::Time::now().toSec() - g_last_range_time) < g_range_timeout)
        {
            z_shift = g_pinned_height_camera_init - state_point.pos(2);
            if (std::fabs(z_shift) > g_zpin_max_corr)
                ROS_WARN_THROTTLE(2.0, "[FAST-LIO] state z %.2f is %.2f m from the pinned height "
                                  "%.2f: /cloud_registered shifted to the pinned datum.",
                                  state_point.pos(2), z_shift, g_pinned_height_camera_init);
        }

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
            laserCloudWorld->points[i].z += z_shift;
        }

        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull.publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const ros::Publisher & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body.publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(const ros::Publisher & pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudFullRes3.header.frame_id = "camera_init";
    pubLaserCloudEffect.publish(laserCloudFullRes3);
}

void publish_map(const ros::Publisher & pubLaserCloudMap)
{
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";
    pubLaserCloudMap.publish(laserCloudMap);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const ros::Publisher & pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);// ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    // Fixed-altitude 2D flight: see g_pinned_height_camera_init's declaration above. Pin the
    // published Z to the rangefinder only while a fresh sample backs it; otherwise leave
    // FAST-LIO's own estimate in place so a silent sensor degrades to real (if noisier) data
    // instead of a fabricated altitude.
    if (g_range_valid && (ros::Time::now().toSec() - g_last_range_time) < g_range_timeout)
    {
        odomAftMapped.pose.pose.position.z = g_pinned_height_camera_init;
    }
    else
    {
        ROS_WARN_THROTTLE(2.0,
            "[FAST-LIO] /tfmini/range %s -- publishing raw SLAM Z (%.2f) unpinned",
            g_range_valid ? "stale" : "never received",
            odomAftMapped.pose.pose.position.z);
    }
    // VELOCITY. The ESEKF estimates this every iteration (state_point.vel, in the camera_init
    // frame) but upstream never wrote it into the message, so twist was identically zero on
    // every sample ever published. FUEL reads exactly this field into FastExplorationFSM's
    // odom_vel_ and uses it for two things, both of which silently degraded:
    //
    //   1. start_vel_ for the kinodynamic replan whenever the FSM is in static_state_ (after a
    //      NO_FRONTIER or FAIL) or falls back on the >1 m tracking-error branch. Measured
    //      2026-09-06: 14% of replans took one of those branches, so 14% of trajectories were
    //      planned as if the vehicle were HOVERING while it was actually doing ~0.58 m/s. Each
    //      one commands a decelerate-to-zero followed by a re-accelerate -- visible as the
    //      vehicle stopping dead and then setting off again.
    //   2. ViewNode::computeCost's direction penalty, w_dir_ * angle(velocity, bearing to the
    //      candidate). With w_dir_ = 1.5 that is worth up to 4.71 s, but the whole term is
    //      guarded by `if (v1.norm() > 1e-3)`, so with a zero twist it never applied at all --
    //      and applied at full strength on the replans that used a trajectory-derived velocity
    //      instead. A cost term that switches on and off between cycles reorders the frontier
    //      tour, and the anti-thrash margin defending the committed target is only 1.0 s.
    //
    // Odometry.twist is defined in child_frame_id, which is "body" here, so the world-frame
    // state velocity is rotated into the body frame to match the message contract. FUEL rotates
    // it back using the pose orientation; see FastExplorationFSM::odometryCallback.
    {
        const Eigen::Quaterniond q_wb(geoQuat.w, geoQuat.x, geoQuat.y, geoQuat.z);
        const Eigen::Vector3d v_body = q_wb.conjugate() * Eigen::Vector3d(
            state_point.vel(0), state_point.vel(1), state_point.vel(2));
        odomAftMapped.twist.twist.linear.x = v_body(0);
        odomAftMapped.twist.twist.linear.y = v_body(1);
        odomAftMapped.twist.twist.linear.z = v_body(2);
    }
    pubOdomAftMapped.publish(odomAftMapped);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    static tf::TransformBroadcaster br;
    tf::Transform                   transform;
    tf::Quaternion                  q;
    transform.setOrigin(tf::Vector3(odomAftMapped.pose.pose.position.x, \
                                    odomAftMapped.pose.pose.position.y, \
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation( q );
    br.sendTransform( tf::StampedTransform( transform, odomAftMapped.header.stamp, "camera_init", "body" ) );
}

void publish_path(const ros::Publisher pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath.publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    if (ekfom_data.converge) g_backface_rejected = 0;   // counted per nearest search
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > g_match_max_sqdist ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            if (g_backface_reject)
            {
                // Which side of the fitted plane is the LiDAR on now, and which side were the
                // neighbours seen from? (normal_* = unit direction to the LiDAR at insertion.)
                const V3D o = s.pos + s.rot * s.offset_T_L_I;
                const double side_now = pabcd(0) * o(0) + pabcd(1) * o(1) + pabcd(2) * o(2) + pabcd(3);
                int back = 0;
                for (int j = 0; j < NUM_MATCH_POINTS; j++)
                {
                    const PointType &q = points_near[j];
                    const double vn = q.normal_x * q.normal_x + q.normal_y * q.normal_y + q.normal_z * q.normal_z;
                    if (vn < 0.25) continue;   // inserted before the viewpoint was recorded
                    const double side_seen = pabcd(0) * q.normal_x + pabcd(1) * q.normal_y + pabcd(2) * q.normal_z;
                    if (side_seen * side_now < 0) back++;
                }
                if (back >= g_backface_min_votes)
                {
                    #pragma omp atomic
                    g_backface_rejected++;
                    continue;
                }
            }
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    const int n_flow = g_flow_rows ? 2 : 0;
    const int n_z = (g_zrow_now && std::fabs(g_pinned_height_camera_init - s.pos(2)) < g_zrow_gate) ? 1 : 0;
    if (effct_feat_num < 1)
    {
        ROS_WARN("No Effective Points! \n");
        if (n_flow + n_z == 0)
        {
            ekfom_data.valid = false;
            return;
        }
        // Flow and the rangefinder alone still bound the drift of a scan the map cannot place.
    }

    res_mean_last = effct_feat_num > 0 ? total_residual / effct_feat_num : 0.0;
    g_match_frac = feats_down_size > 0 ? double(effct_feat_num) / feats_down_size : 0.0;

    /*** Localisation diagnostics (observation only -- nothing below feeds the filter) ***/
    if (g_liodiag_en)
    {
        // Geometric conditioning of this scan. Each accepted correspondence constrains motion
        // along its plane normal, so summing n*n^T over all of them gives the information
        // available in translation. A near-zero smallest eigenvalue means one direction is
        // unconstrained by geometry, which is what lets the pose slide without the residual
        // objecting -- the failure signature we cannot see from outside.
        Eigen::Matrix3d NtN = Eigen::Matrix3d::Zero();
        for (int i = 0; i < effct_feat_num; i++)
        {
            const PointType &n = corr_normvect->points[i];
            Eigen::Vector3d nv(n.x, n.y, n.z);
            NtN += nv * nv.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(NtN);
        const double e0 = es.eigenvalues()(0);   // smallest
        const double e2 = es.eigenvalues()(2);   // largest
        const double cond = (e0 > 1e-9) ? (e2 / e0) : -1.0;   // -1 == singular
        // Weakest-constrained direction, in world axes: which way the pose can slide freely.
        const Eigen::Vector3d weak = es.eigenvectors().col(0);
        ROS_INFO("[LIODIAG] t=%.3f n_down=%d n_eff=%d frac=%.3f res=%.4f eig_min=%.3e "
                 "eig_max=%.3e cond=%.1f weak=(%.2f,%.2f,%.2f) vel=%.3f bg=%.4f ba=%.4f "
                 "gate=%d pull=%.3f bf=%d",
                 lidar_end_time, feats_down_size, effct_feat_num,
                 feats_down_size > 0 ? double(effct_feat_num) / feats_down_size : 0.0,
                 res_mean_last, e0, e2, cond, weak(0), weak(1), weak(2),
                 s.vel.norm(), s.bg.norm(), s.ba.norm(), (int)g_fc_active, g_fc_pull, g_backface_rejected);
    }
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num + n_flow + n_z, 12); //23
    ekfom_data.h.resize(effct_feat_num + n_flow + n_z);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }

    /*** Flow consistency gate (see g_fc_en): while active, the point rows lose their component
         along the disputed horizontal axis. Measured first: fc_pull is where the scans alone
         would move the pose along that axis from this iterate. ***/
    if (g_fc_active && n_flow && effct_feat_num > 0)
    {
        double num = 0.0, den = 0.0;
        for (int i = 0; i < effct_feat_num; i++)
        {
            const double a = ekfom_data.h_x(i, 0) * g_fc_dir(0) + ekfom_data.h_x(i, 1) * g_fc_dir(1);
            num += a * ekfom_data.h(i);
            den += a * a;
            ekfom_data.h_x(i, 0) -= a * g_fc_dir(0);
            ekfom_data.h_x(i, 1) -= a * g_fc_dir(1);
        }
        g_fc_pull = den > 1e-6 ? num / den : 0.0;
        g_fc_pull_info = den;
    }

    /*** Optical flow: where the previous posterior plus this scan's flow displacement says the
         body is, on x and y. Scaled so the shared LASER_POINT_COV becomes (sigma_v * dt)^2. ***/
    g_flow_dirs_last = 0;
    if (n_flow)
    {
        const V3D v_state_body = s.rot.conjugate() * s.vel;
        const V3D v_body(g_flow_vx, g_flow_vy, v_state_body(2));   // flow has no vertical
        const V3D target = g_flow_prev_pos + (s.rot * v_body) * g_flow_dt;
        const double w = std::sqrt(LASER_POINT_COV) / g_flow_sigma_d;
        // Directions to fuse: x and y, or (degen_only) the LiDAR-weak eigenvectors of M.
        Eigen::Matrix2d dirs = Eigen::Matrix2d::Identity();
        bool use[2] = {true, true};
        if (g_flow_degen_only)
        {
            Eigen::Matrix2d M = Eigen::Matrix2d::Zero();
            for (int i = 0; i < effct_feat_num; i++)
            {
                const Eigen::Vector2d n(ekfom_data.h_x(i, 0), ekfom_data.h_x(i, 1));
                M += n * n.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(M);
            dirs = es.eigenvectors();
            for (int a = 0; a < 2; a++) use[a] = es.eigenvalues()(a) < g_flow_degen_info_min;
        }
        for (int a = 0; a < 2; a++)
        {
            if (!use[a]) continue;            // zero row: contributes nothing
            const Eigen::Vector2d e = dirs.col(a);
            ekfom_data.h_x(effct_feat_num + a, 0) = w * e(0);
            ekfom_data.h_x(effct_feat_num + a, 1) = w * e(1);
            ekfom_data.h(effct_feat_num + a) = w * (e(0) * (target(0) - s.pos(0)) + e(1) * (target(1) - s.pos(1)));
            g_flow_dirs_last++;
        }
    }
    /*** Rangefinder height (obstacle-gated, body z in camera_init): one z row. ***/
    if (n_z)
    {
        const double w = std::sqrt(LASER_POINT_COV) / g_zrow_sigma;
        ekfom_data.h_x(effct_feat_num + n_flow, 2) = w;
        ekfom_data.h(effct_feat_num + n_flow) = w * (g_pinned_height_camera_init - s.pos(2));
    }
    solve_time += omp_get_wtime() - solve_start_;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "laserMapping");
    ros::NodeHandle nh;

    nh.param<bool>("publish/path_en",path_en, true);
    nh.param<bool>("publish/scan_publish_en",scan_pub_en, true);
    nh.param<bool>("publish/dense_publish_en",dense_pub_en, true);
    nh.param<bool>("publish/scan_bodyframe_pub_en",scan_body_pub_en, true);
    nh.param<int>("max_iteration",NUM_MAX_ITERATIONS,4);
    nh.param<string>("map_file_path",map_file_path,"");
    nh.param<string>("common/lid_topic",lid_topic,"/livox/lidar");
    nh.param<string>("common/imu_topic", imu_topic,"/livox/imu");
    nh.param<bool>("common/time_sync_en", time_sync_en, false);
    nh.param<double>("common/time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
    nh.param<double>("filter_size_corner",filter_size_corner_min,0.5);
    nh.param<double>("filter_size_surf",filter_size_surf_min,0.5);
    nh.param<double>("filter_size_map",filter_size_map_min,0.5);
    nh.param<double>("cube_side_length",cube_len,200);
    nh.param<float>("mapping/det_range",DET_RANGE,300.f);
    nh.param<double>("mapping/fov_degree",fov_deg,180);
    nh.param<double>("mapping/gyr_cov",gyr_cov,0.1);
    nh.param<double>("mapping/acc_cov",acc_cov,0.1);
    nh.param<double>("mapping/b_gyr_cov",b_gyr_cov,0.0001);
    nh.param<double>("mapping/b_acc_cov",b_acc_cov,0.0001);
    nh.param<double>("preprocess/blind", p_pre->blind, 0.01);
    nh.param<int>("preprocess/lidar_type", lidar_type, AVIA);
    nh.param<int>("preprocess/scan_line", p_pre->N_SCANS, 16);
    nh.param<int>("preprocess/timestamp_unit", p_pre->time_unit, US);
    nh.param<int>("preprocess/scan_rate", p_pre->SCAN_RATE, 10);
    nh.param<int>("point_filter_num", p_pre->point_filter_num, 2);
    nh.param<bool>("feature_extract_enable", p_pre->feature_enabled, false);
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
    nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en, true);
    nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en, false);
    nh.param<int>("pcd_save/interval", pcd_save_interval, -1);
    nh.param<vector<double>>("mapping/extrinsic_T", extrinT, vector<double>());
    nh.param<vector<double>>("mapping/extrinsic_R", extrinR, vector<double>());
    vector<double> imuR;
    nh.param<vector<double>>("mapping/imu_to_body_R", imuR, vector<double>());
    if (imuR.size() == 9)
    {
        Imu_R_to_body << imuR[0], imuR[1], imuR[2], imuR[3], imuR[4], imuR[5], imuR[6], imuR[7], imuR[8];
        imu_rot_en = !Imu_R_to_body.isIdentity(1e-9);
        if (imu_rot_en) ROS_INFO_STREAM("[FAST-LIO] IMU samples rotated into the body frame by\n" << Imu_R_to_body);
    }
    nh.param<double>("mapping/imu_gyr_scale", imu_gyr_scale, 1.0);
    if (imu_gyr_scale != 1.0) ROS_INFO("[FAST-LIO] IMU angular velocity scaled by %g", imu_gyr_scale);
    nh.param<double>("mapping/tfmini_mount_offset", g_tfmini_mount_offset, 0.0573);
    nh.param<bool>("mapping/liodiag_enabled", g_liodiag_en, true);
    std::string flow_topic;
    nh.param<bool>("flow/enable", g_flow_en, false);
    nh.param<std::string>("flow/topic", flow_topic, std::string("/flow/velocity"));
    nh.param<double>("flow/sigma_min", g_flow_sigma_min, 0.05);
    nh.param<double>("flow/max_gap", g_flow_max_gap, 0.30);
    nh.param<double>("flow/max_lag", g_flow_max_lag, 0.20);
    nh.param<bool>("flow/degen_only", g_flow_degen_only, false);
    nh.param<double>("flow/degen_info_min", g_flow_degen_info_min, 10.0);
    nh.param<bool>("mapping/backface_reject", g_backface_reject, false);
    nh.param<int>("mapping/backface_min_votes", g_backface_min_votes, 3);
    nh.param<double>("mapping/match_max_sqdist", g_match_max_sqdist, 5.0);
    nh.param<bool>("flow/consistency_gate", g_fc_en, false);
    nh.param<double>("flow/fc_dv_on", g_fc_dv_on, 0.30);
    nh.param<double>("flow/fc_hold_s", g_fc_hold_s, 0.3);
    nh.param<double>("flow/fc_tau", g_fc_tau, 0.5);
    nh.param<double>("flow/fc_release_m", g_fc_release_m, 0.05);
    nh.param<double>("flow/fc_release_s", g_fc_release_s, 1.0);
    nh.param<double>("flow/fc_max_s", g_fc_max_s, 20.0);
    nh.param<double>("flow/fc_cooldown_s", g_fc_cooldown_s, 10.0);
    nh.param<double>("flow/fc_window_s", g_fc_window_s, 3.0);
    nh.param<double>("flow/fc_disp_on", g_fc_disp_on, 0.25);
    nh.param<bool>("mapping/ba_clamp_enabled", g_ba_clamp_en, false);
    nh.param<bool>("mapping/zpin_state_enabled", g_zpin_state_en, true);
    nh.param<bool>("mapping/zrow_enabled", g_zrow_en, false);
    nh.param<double>("mapping/zrow_sigma", g_zrow_sigma, 0.05);
    nh.param<double>("mapping/zrow_gate", g_zrow_gate, 1.00);
    nh.param<double>("mapping/zpin_gain", g_zpin_gain, 0.30);
    nh.param<double>("mapping/zpin_max_correction", g_zpin_max_corr, 1.00);
    nh.param<double>("mapping/zpin_reanchor_s", g_zpin_reanchor_s, 0.0);
    nh.param<bool>("publish/cloud_z_align", g_cloud_z_align, true);
    nh.param<double>("mapping/ba_max", g_ba_max, 0.30);
    nh.param<double>("mapping/camera_init_world_z", g_camera_init_world_z, 0.26);
    // Print the datum once at startup. It is invisible at runtime otherwise -- the published Z
    // looks perfectly plausible whatever these are set to, which is exactly how a 0.15 m error
    // survived a whole airframe migration.
    ROS_WARN("[FAST-LIO] altitude datum: z_camera_init = range + %.4f - %.4f  "
             "(tfmini mount offset, camera_init world height). These MUST match the vehicle SDF "
             "tfmini pose, PX4 EKF2_RNG_POS_Z, and guard spawn_world_z.",
             g_tfmini_mount_offset, g_camera_init_world_z);
    nh.param<double>("mapping/tfmini_range_timeout", g_range_timeout, 1.0);
    nh.param<double>("mapping/tfmini_range_min", g_range_min, 0.10);
    nh.param<double>("mapping/tfmini_range_max", g_range_max, 12.0);
    nh.param<double>("mapping/tfmini_obstacle_step", g_range_obstacle_step, 0.20);
    nh.param<double>("mapping/tfmini_obstacle_max_s", g_range_obstacle_max_s, 2.0);
    nh.param<double>("mapping/tfmini_edge_step", g_range_edge_step, 0.12);
    nh.param<double>("mapping/tfmini_reanchor_travel_m", g_range_reanchor_travel, 0.5);
    nh.param<double>("mapping/tfmini_obstacle_hard_max_s", g_range_obstacle_hard_max_s, 20.0);

    p_pre->lidar_type = lidar_type;
    cout<<"p_pre->lidar_type "<<p_pre->lidar_type<<endl;
    
    path.header.stamp    = ros::Time::now();
    path.header.frame_id ="camera_init";

    /*** variables definition ***/
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    
    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));

    Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    p_imu->lidar_type = lidar_type;
    double epsi[23] = {0.001};
    fill(epsi, epsi+23, 0.001);
    kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(),"w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
    fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    ros::Subscriber sub_pcl = p_pre->lidar_type == AVIA ? \
        nh.subscribe(lid_topic, 200000, livox_pcl_cbk) : \
        nh.subscribe(lid_topic, 200000, standard_pcl_cbk);
    ros::Subscriber sub_imu = nh.subscribe(imu_topic, 200000, imu_cbk);
    ros::Subscriber sub_range = nh.subscribe("/tfmini/range", 10, rangeCb);
    ros::Subscriber sub_flow;
    if (g_flow_en)
    {
        sub_flow = nh.subscribe(flow_topic, 50, flowCb);
        ROS_INFO("[FAST-LIO] optical-flow aid ON: %s, sigma floor %.3f m/s, gap <= %.2f s, "
                 "lag <= %.2f s", flow_topic.c_str(), g_flow_sigma_min, g_flow_max_gap,
                 g_flow_max_lag);
    }
    ros::Publisher pubLaserCloudFull = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered", 100000);
    ros::Publisher pubLaserCloudFull_body = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered_body", 100000);
    ros::Publisher pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_effected", 100000);
    ros::Publisher pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>
            ("/Laser_map", 100000);
    ros::Publisher pubOdomAftMapped = nh.advertise<nav_msgs::Odometry> 
            ("/Odometry", 100000);
    ros::Publisher pubMatchFrac = nh.advertise<std_msgs::Float32>("/Fast_LIO/match_frac", 10);
    ros::Publisher pubPath          = nh.advertise<nav_msgs::Path> 
            ("/path", 100000);
//------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);
    bool status = ros::ok();
    while (status)
    {
        if (flg_exit) break;
        ros::spinOnce();
        if(sync_packages(Measures)) 
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                continue;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                // Distinct text from the voxel-filter site below: the two used to be identical,
                // so a log could not say whether the scan arrived empty or was filtered empty.
                ROS_WARN("No point, skip this scan! (undistorted scan empty; raw %zu points)\n",
                         Measures.lidar ? Measures.lidar->points.size() : (size_t)0);
                continue;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                    ROS_WARN("Built tree with %d points. Sample points:", feats_down_size);
                    for (int i = 0; i < min(5, (int)feats_down_size); i++) {
                        ROS_WARN("Tree pt %d: [%f, %f, %f]", i, feats_down_world->points[i].x, feats_down_world->points[i].y, feats_down_world->points[i].z);
                    }
                }
                continue;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                ROS_WARN("No point, skip this scan! (%d after the voxel filter, %zu before; state %s)\n",
                         feats_down_size, feats_undistort->points.size(),
                         state_finite(state_point) ? "finite" : "NON-FINITE");
                if (!state_finite(state_point) && g_have_last_good)
                {
                    // A NaN state voxel-filters every scan to nothing; without this the skip
                    // above repeats for the rest of the flight (the 22 Nov / 20 Nov signature).
                    kf.change_x(g_last_good_x);
                    kf.change_P(g_last_good_P);
                    state_point = kf.get_x();
                    ROS_ERROR("[FAST-LIO] state was non-finite before the update; restored the last good one");
                }
                continue;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            prepare_flow_rows(lidar_end_time);
            g_zrow_now = g_zrow_en && g_range_valid &&
                         (ros::Time::now().toSec() - g_last_range_time) < g_range_timeout;
            const V3D pos_prior = state_point.pos;
            const state_ikfom x_pre_update = kf.get_x();   // after IMU propagation
            const KfCov       P_pre_update = kf.get_P();
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            if (!state_finite(state_point) || !kf.get_P().allFinite())
            {
                g_nonfinite_count++;
                const bool pre_ok = state_finite(x_pre_update) && P_pre_update.allFinite();
                ROS_ERROR("[FAST-LIO] NON-FINITE state after the update (scan %.3f, #%d): "
                          "pre-update %s, n_down=%d n_eff=%d flow_rows=%d dirs=%d flow_v=(%.3f,%.3f) "
                          "sigma_d=%.4g flow_dt=%.3f z_row=%d range_z=%.3f; restoring the %s state, "
                          "scan neither published nor mapped",
                          lidar_end_time, g_nonfinite_count, pre_ok ? "finite" : "ALREADY NON-FINITE (IMU propagation)",
                          feats_down_size, effct_feat_num, (int)g_flow_rows, g_flow_dirs_last,
                          g_flow_vx, g_flow_vy, g_flow_sigma_d, g_flow_dt, (int)g_zrow_now,
                          g_pinned_height_camera_init, pre_ok ? "pre-update" : "last good");
                if (pre_ok)
                {
                    state_ikfom x = x_pre_update; KfCov P = P_pre_update;
                    kf.change_x(x); kf.change_P(P);
                }
                else if (g_have_last_good)
                {
                    kf.change_x(g_last_good_x); kf.change_P(g_last_good_P);
                }
                state_point = kf.get_x();
                continue;
            }
            g_last_good_x = state_point;
            g_last_good_P = kf.get_P();
            g_have_last_good = true;
            if (g_flow_en)
            {
                // Innovation: how far flow wanted the prior moved, vs where the update put it.
                if (g_flow_rows)
                {
                    const V3D vb(g_flow_vx, g_flow_vy, (state_point.rot.conjugate() * state_point.vel)(2));
                    const V3D tgt = g_flow_prev_pos + (state_point.rot * vb) * g_flow_dt;
                    g_flow_dirs_hist[std::min(std::max(g_flow_dirs_last, 0), 2)]++;
                    ROS_INFO_THROTTLE(1.0, "[FLOW] n=%d v_body=(%.3f,%.3f) sigma_d=%.4f "
                                      "flow-prior=(%.3f,%.3f) flow-post=(%.3f,%.3f) n_eff=%d "
                                      "dirs=%d scans(0/1/2 dirs)=%d/%d/%d",
                                      g_flow_n, g_flow_vx, g_flow_vy, g_flow_sigma_d,
                                      tgt(0) - pos_prior(0), tgt(1) - pos_prior(1),
                                      tgt(0) - state_point.pos(0), tgt(1) - state_point.pos(1),
                                      effct_feat_num, g_flow_dirs_last, g_flow_dirs_hist[0],
                                      g_flow_dirs_hist[1], g_flow_dirs_hist[2]);
                }
                else
                {
                    ROS_INFO_THROTTLE(2.0, "[FLOW] no usable flow for this scan (have_prev %d)",
                                      (int)g_flow_have_prev);
                }
            }
            // 2026-11-22 fix C: with the z row on (zrow_enabled) the post-update nudge stays off,
            // but the re-anchor below still runs. The z row is fused only while |dz| < zrow_gate,
            // so a runaway that escapes the gate used to latch exactly like the old pin window
            // (arina_v3_tough runs 20261122_105418 / 121223: n_eff 36-200, weak axis vertical,
            // ba 0.33 -> 0.72, vel 1-1.9 m/s against ~0.4 true). Re-anchoring puts the state back
            // inside the gate so the z row can resume informing velocity and bias.
            const bool zpin_block = g_zrow_en ? (g_zpin_reanchor_s > 0.0) : g_zpin_state_en;
            if (zpin_block && g_range_valid &&
                (ros::Time::now().toSec() - g_last_range_time) < g_range_timeout)
            {
                const double dz = g_pinned_height_camera_init - state_point.pos(2);
                const double win = g_zrow_en ? g_zrow_gate : g_zpin_max_corr;
                if (std::fabs(dz) < win)
                {
                    if (!g_zrow_en)
                    {
                        state_point.pos(2) += g_zpin_gain * dz;
                        kf.change_x(state_point);
                        state_point = kf.get_x();
                    }
                    g_zpin_far_since = -1.0;
                }
                else if (g_zpin_reanchor_s > 0.0)
                {
                    // Without this the pin simply stops acting once the state is out of the
                    // window, and the divergence latches (see g_cloud_z_align).
                    if (g_zpin_far_since < 0.0 || lidar_end_time < g_zpin_far_since)
                        g_zpin_far_since = lidar_end_time;
                    else if (lidar_end_time - g_zpin_far_since >= g_zpin_reanchor_s)
                    {
                        ROS_WARN("[ZPIN] state z %.2f out of the pin window for %.1f s "
                                 "(dz %.2f): re-anchored to %.2f, vz %.2f -> 0.",
                                 state_point.pos(2), lidar_end_time - g_zpin_far_since, dz,
                                 g_pinned_height_camera_init, state_point.vel(2));
                        state_point.pos(2) = g_pinned_height_camera_init;
                        state_point.vel(2) = 0.0;
                        kf.change_x(state_point);
                        state_point = kf.get_x();
                        g_zpin_far_since = -1.0;
                    }
                }
                ROS_INFO_THROTTLE(2.0, "[ZPIN] range_z=%.3f state_z=%.3f dz=%.3f ba=%.4f",
                                  g_pinned_height_camera_init, state_point.pos(2), dz,
                                  state_point.ba.norm());
            }
            if (g_zrow_en)
            {
                ROS_INFO_THROTTLE(2.0, "[ZROW] %s range_z=%.3f state_z=%.3f dz=%.3f vz=%.3f ba=(%.3f,%.3f,%.3f)",
                                  g_zrow_now ? "fused" : "no-fresh-range",
                                  g_pinned_height_camera_init, state_point.pos(2),
                                  g_pinned_height_camera_init - state_point.pos(2), state_point.vel(2),
                                  state_point.ba(0), state_point.ba(1), state_point.ba(2));
            }
            flow_consistency_step(lidar_end_time, state_point);
            g_flow_prev_pos = state_point.pos;
            g_flow_prev_t = lidar_end_time;
            g_flow_have_prev = true;
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped);
            { std_msgs::Float32 mf; mf.data = g_match_frac; pubMatchFrac.publish(mf); }

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body);
            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }

        status = ros::ok();
        rate.sleep();
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
