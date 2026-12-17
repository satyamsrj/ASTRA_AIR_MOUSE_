#include "bspline/non_uniform_bspline.h"
#include "nav_msgs/Odometry.h"
#include "bspline/Bspline.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "std_msgs/Empty.h"
#include "visualization_msgs/Marker.h"
#include <ros/ros.h>
#include <limits>
#include <std_msgs/Bool.h>
#include <poly_traj/polynomial_traj.h>
#include <active_perception/perception_utils.h>

#include <plan_manage/backward.hpp>
namespace backward {
backward::SignalHandling sh;
}
using fast_planner::NonUniformBspline;
using fast_planner::Polynomial;
using fast_planner::PolynomialTraj;
using fast_planner::PerceptionUtils;

ros::Publisher cmd_vis_pub, pos_cmd_pub, traj_pub;
nav_msgs::Odometry odom;
quadrotor_msgs::PositionCommand cmd;

// Info of generated traj
vector<NonUniformBspline> traj_;
double traj_duration_;
ros::Time start_time_;
int traj_id_;
int pub_traj_id_;

shared_ptr<PerceptionUtils> percep_utils_;

// Info of replan
bool receive_traj_ = false;
// Set once FUEL declares exploration finished. traj_server otherwise keeps publishing the last
// trajectory's hold point forever, and /position_cmd is remapped onto the SAME
// /planning/pos_cmd the mission layer uses for the return leg -- so without this the two would
// both drive the guard at once and the vehicle would sit between two setpoints. Handing the
// topic over cleanly is what makes RETURN possible at all.
bool exploration_done_ = false;
bool mission_stop_ = false;
double replan_time_;
// Fixed-altitude 2D flight: hard Z pin, camera_init frame (world = z_cruise_ + 0.1). Initialized
// here as well as from the param server because cmd_timer is created before the params are read in
// main() -- cmdCallback's `if (!receive_traj_) return;` guard means it cannot actually publish that
// early today, but a 0.0 default would mean commanding Z=0 if that guard ever changed.
double z_cruise_ = 1.4;
// A bspline whose start_time is already this far in the past (planning stalled) would make
// cmdCallback's first tick fall into the t_cur >= traj_duration_ branch and command the spline's
// END point, i.e. a multi-metre jump flown at full PX4 speed. Such a spline is re-timed to now if
// it still starts at the vehicle (within max_retime_offset_, XY), otherwise rejected.
double max_start_lateness_ = 0.5;  // [s]
double max_retime_offset_ = 0.5;   // [m]
// True from the moment a new trajectory is accepted until cmdCallback has ticked inside it.
bool new_traj_ = false;

// ---- 2026-11-17 smooth A (PLANNING_DOCS/jerky_motion_diagnosis_2026-11-17.md causes 1, 5, 6) ----
// Hand-over bridge. replanCallback cuts traj_duration_ short of the spline's own length when a
// replan is announced. If the new trajectory is late, the old code then commanded the cut point
// with velocity and acceleration zeroed: a 0.6 -> 0 -> 0.6 m/s dip in ~0.2 s, 17-19 times a run.
// Now, ONLY when the trajectory was cut (a replan is pending), the command keeps going for
// bridge_time_ (<= 0.3 s) along the OLD spline past the cut (the motion the planner already
// collision-checked; past the spline's natural end, along its end velocity with a = 0), then
// brakes smoothly to a stop along the bridge-end velocity (cosine speed ramp, peak deceleration
// bridge_brake_acc_) and holds there. A trajectory that runs to its natural end, or a cut
// followed by the planner's NO_FRONTIER (FINISH) signal, keeps the original behaviour: hold the
// end point with v = a = 0.
double traj_full_duration_ = 0.0;  // natural length of the current spline [s]
double bridge_time_ = 0.3;         // [s], clamped to [0, 0.3]
double bridge_brake_acc_ = 1.5;    // [m/s^2] peak decel of the stop (0.6 m/s: 0.63 s, 0.19 m)
bool finish_hold_ = false;         // planner reported NO_FRONTIER: stop, do not bridge
bool finish_hold_latched_ = false;
Eigen::Vector3d finish_hold_pos_ = Eigen::Vector3d::Zero();
// Switch blend: when a new trajectory takes over mid-flight, the offset between the last
// command and the new spline (position, velocity, acceleration) fades out over blend_time_
// with a cosine weight, so the command has no step. Offsets above blend_max_offset_ (XY) are
// not blended (a reseed from odometry is meant to jump; the stale guard above bounds it).
double blend_time_ = 0.25;        // [s]
double blend_max_offset_ = 0.15;  // [m]
bool pending_blend_ = false, blend_active_ = false;
ros::Time blend_start_;
Eigen::Vector3d blend_dp_, blend_dv_, blend_da_;
// Last command actually sent (planning frame, before loop correction).
bool have_last_out_ = false;
Eigen::Vector3d last_out_pos_, last_out_vel_, last_out_acc_;
ros::Time last_out_time_;
// Yaw-rate cap. FUEL commanded up to 6.2 rad/s (PX4 MC_YAWRATE_MAX is 60 deg/s); 25 of 51
// speed dips were in turns above 0.5 rad/s. The published yaw is rate-limited from the LAST
// PUBLISHED yaw, so it stays continuous across trajectory switches and the bridge.
double max_yaw_rate_ = 0.8;  // [rad/s]
bool yaw_out_init_ = false;
double yaw_out_ = 0.0;
ros::Time yaw_out_time_;
// Hard XY speed cap on the velocity feed-forward (max_vel x factor). The B-spline optimiser
// treats max_vel as a soft cost: FUEL's own command exceeded 0.66 m/s 13.5 % of the time on
// 2026-11-16. Position is NOT re-timed (that would desynchronise the planner's replan seed).
double max_vel_cap_ = 0.66;  // [m/s]; <= 0 disables

double wrapAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// Old-trajectory state at time t, extended past its natural end at constant end velocity.
void oldTrajState(double t, Eigen::Vector3d& p, Eigen::Vector3d& v, Eigen::Vector3d& a) {
  if (t <= traj_full_duration_) {
    p = traj_[0].evaluateDeBoorT(t);
    v = traj_[1].evaluateDeBoorT(t);
    a = traj_[2].evaluateDeBoorT(t);
  } else {
    v = traj_[1].evaluateDeBoorT(traj_full_duration_);
    p = Eigen::Vector3d(traj_[0].evaluateDeBoorT(traj_full_duration_)) +
        v * (t - traj_full_duration_);
    a.setZero();
  }
}

// Bridge state tau seconds after the cut (traj_duration_). See bridge_time_ above.
void evalBridge(double tau, Eigen::Vector3d& pos, Eigen::Vector3d& vel, Eigen::Vector3d& acc) {
  const double tb = bridge_time_;
  if (tau <= tb) {
    oldTrajState(traj_duration_ + tau, pos, vel, acc);
    return;
  }
  Eigen::Vector3d pb, v0, ab;
  oldTrajState(traj_duration_ + tb, pb, v0, ab);
  acc.setZero();
  const double s0 = v0.norm();
  if (s0 < 1e-3 || bridge_brake_acc_ <= 0.0) {
    pos = pb;
    vel.setZero();
    return;
  }
  const Eigen::Vector3d u = v0 / s0;
  const double td = M_PI * s0 / (2.0 * bridge_brake_acc_);  // peak decel = bridge_brake_acc_
  const double tc = std::min(tau - tb, td);
  const double ph = M_PI * tc / td;
  pos = pb + u * (0.5 * s0 * (tc + td / M_PI * sin(ph)));
  vel = u * (0.5 * s0 * (1.0 + cos(ph)));
  if (tc < td) acc = -u * (s0 * M_PI / (2.0 * td) * sin(ph));
}

// Executed traj, commanded and real ones
vector<Eigen::Vector3d> traj_cmd_, traj_real_;
// Running length of the commanded path. traj_cmd_ is capped below (it only feeds the
// travel_traj marker), so the end-of-flight report must not re-integrate it.
double traj_cmd_len_ = 0.0;
// Last commanded position, for the path length and energy; the trail itself keeps fewer points.
Eigen::Vector3d last_cmd_pos_ = Eigen::Vector3d::Zero();

// Data for benchmark comparison
ros::Time start_time, end_time, last_time;
double energy;

// Loop correction
Eigen::Matrix3d R_loop;
Eigen::Vector3d T_loop;
bool isLoopCorrection = false;

double calcPathLength(const vector<Eigen::Vector3d>& path) {
  if (path.empty()) return 0;
  double len = 0.0;
  for (int i = 0; i < path.size() - 1; ++i) {
    len += (path[i + 1] - path[i]).norm();
  }
  return len;
}

void displayTrajWithColor(vector<Eigen::Vector3d> path, double resolution, Eigen::Vector4d color,
                          int id) {
  visualization_msgs::Marker mk;
  mk.header.frame_id = "world";
  mk.header.stamp = ros::Time::now();
  mk.type = visualization_msgs::Marker::SPHERE_LIST;
  mk.action = visualization_msgs::Marker::DELETE;
  mk.id = id;
  traj_pub.publish(mk);

  mk.action = visualization_msgs::Marker::ADD;
  mk.pose.orientation.x = 0.0;
  mk.pose.orientation.y = 0.0;
  mk.pose.orientation.z = 0.0;
  mk.pose.orientation.w = 1.0;
  mk.color.r = color(0);
  mk.color.g = color(1);
  mk.color.b = color(2);
  mk.color.a = color(3);
  mk.scale.x = resolution;
  mk.scale.y = resolution;
  mk.scale.z = resolution;
  geometry_msgs::Point pt;
  for (int i = 0; i < int(path.size()); i++) {
    pt.x = path[i](0);
    pt.y = path[i](1);
    pt.z = path[i](2);
    mk.points.push_back(pt);
  }
  traj_pub.publish(mk);
  ros::Duration(0.001).sleep();
}

void drawFOV(const vector<Eigen::Vector3d>& list1, const vector<Eigen::Vector3d>& list2) {
  visualization_msgs::Marker mk;
  mk.header.frame_id = "world";
  mk.header.stamp = ros::Time::now();
  mk.id = 0;
  mk.ns = "current_pose";
  mk.type = visualization_msgs::Marker::LINE_LIST;
  mk.pose.orientation.x = 0.0;
  mk.pose.orientation.y = 0.0;
  mk.pose.orientation.z = 0.0;
  mk.pose.orientation.w = 1.0;
  mk.color.r = 1.0;
  mk.color.g = 0.0;
  mk.color.b = 0.0;
  mk.color.a = 1.0;
  mk.scale.x = 0.04;
  mk.scale.y = 0.04;
  mk.scale.z = 0.04;

  // Clean old marker
  mk.action = visualization_msgs::Marker::DELETE;
  cmd_vis_pub.publish(mk);

  if (list1.size() == 0) return;

  // Pub new marker
  geometry_msgs::Point pt;
  for (int i = 0; i < int(list1.size()); ++i) {
    pt.x = list1[i](0);
    pt.y = list1[i](1);
    pt.z = list1[i](2);
    mk.points.push_back(pt);

    pt.x = list2[i](0);
    pt.y = list2[i](1);
    pt.z = list2[i](2);
    mk.points.push_back(pt);
  }
  mk.action = visualization_msgs::Marker::ADD;
  cmd_vis_pub.publish(mk);
}

void drawCmd(const Eigen::Vector3d& pos, const Eigen::Vector3d& vec, const int& id,
             const Eigen::Vector4d& color) {
  visualization_msgs::Marker mk_state;
  mk_state.header.frame_id = "world";
  mk_state.header.stamp = ros::Time::now();
  mk_state.id = id;
  mk_state.type = visualization_msgs::Marker::ARROW;
  mk_state.action = visualization_msgs::Marker::ADD;

  mk_state.pose.orientation.w = 1.0;
  mk_state.scale.x = 0.1;
  mk_state.scale.y = 0.2;
  mk_state.scale.z = 0.3;

  geometry_msgs::Point pt;
  pt.x = pos(0);
  pt.y = pos(1);
  pt.z = pos(2);
  mk_state.points.push_back(pt);

  pt.x = pos(0) + vec(0);
  pt.y = pos(1) + vec(1);
  pt.z = pos(2) + vec(2);
  mk_state.points.push_back(pt);

  mk_state.color.r = color(0);
  mk_state.color.g = color(1);
  mk_state.color.b = color(2);
  mk_state.color.a = color(3);

  cmd_vis_pub.publish(mk_state);
}

void replanCallback(std_msgs::Empty msg) {
  // Informed of new replan, end the current traj after some time
  const double time_out = 0.3;
  ros::Time time_now = ros::Time::now();
  double t_stop = (time_now - start_time_).toSec() + time_out + replan_time_;
  traj_duration_ = min(t_stop, traj_duration_);
}

void newCallback(std_msgs::Empty msg) {
  // Clear the executed traj data
  traj_cmd_.clear();
  traj_real_.clear();
  traj_cmd_len_ = 0.0;
}

void odomCallbck(const nav_msgs::Odometry& msg) {
  if (msg.child_frame_id == "X" || msg.child_frame_id == "O") return;
  odom = msg;
  traj_real_.push_back(
      Eigen::Vector3d(odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z));

  if (traj_real_.size() > 10000) traj_real_.erase(traj_real_.begin(), traj_real_.begin() + 1000);
}

void pgTVioCallback(geometry_msgs::Pose msg) {
  // World to odom
  Eigen::Quaterniond q =
      Eigen::Quaterniond(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
  R_loop = q.toRotationMatrix();
  T_loop << msg.position.x, msg.position.y, msg.position.z;

  // cout << "R_loop: " << R_loop << endl;
  // cout << "T_loop: " << T_loop << endl;
}

void visCallback(const ros::TimerEvent& e) {
  // 2026-11-02: rebuilding the Marker from every point is wasted work with nobody listening.
  if (traj_pub.getNumSubscribers() == 0) return;
  // Draw the executed traj (desired state)
  // displayTrajWithColor(traj_cmd_, 0.05, Eigen::Vector4d(1, 0, 0, 1), pub_traj_id_);
  // displayTrajWithColor(traj_cmd_, 0.05, Eigen::Vector4d(0, 1, 0, 1), pub_traj_id_);
  displayTrajWithColor(traj_cmd_, 0.05, Eigen::Vector4d(0, 0, 1, 1), pub_traj_id_);

  // displayTrajWithColor(traj_real_, 0.03, Eigen::Vector4d(0.925, 0.054, 0.964,
  // 1),
  //                      1);
}

void bsplineCallback(const bspline::BsplineConstPtr& msg) {
  // Received traj should have ascending traj_id
  if (msg->traj_id <= traj_id_) {
    ROS_ERROR("out of order bspline.");
    return;
  }

  // A malformed trajectory would make every 100 Hz evaluateDeBoorT in cmdCallback read past
  // the control points; keep flying the previous one instead (the FSM replans anyway).
  const size_t n_pos = msg->pos_pts.size(), n_yaw = msg->yaw_pts.size();
  if (msg->order < 1 || n_pos < size_t(msg->order) + 1 ||
      msg->knots.size() != n_pos + msg->order + 1 || n_yaw < 4 || !(msg->yaw_dt > 0.0)) {
    ROS_ERROR("[Traj server] malformed bspline %ld ignored: order %d, %zu points, %zu knots, "
              "%zu yaw points.", long(msg->traj_id), msg->order, n_pos, msg->knots.size(), n_yaw);
    return;
  }

  // Parse the msg
  Eigen::MatrixXd pos_pts(msg->pos_pts.size(), 3);
  Eigen::VectorXd knots(msg->knots.size());
  for (int i = 0; i < msg->knots.size(); ++i) {
    knots(i) = msg->knots[i];
  }
  for (int i = 0; i < msg->pos_pts.size(); ++i) {
    pos_pts(i, 0) = msg->pos_pts[i].x;
    pos_pts(i, 1) = msg->pos_pts[i].y;
    pos_pts(i, 2) = msg->pos_pts[i].z;
  }
  NonUniformBspline pos_traj(pos_pts, msg->order, 0.1);
  pos_traj.setKnot(knots);

  Eigen::MatrixXd yaw_pts(msg->yaw_pts.size(), 1);
  for (int i = 0; i < msg->yaw_pts.size(); ++i)
    yaw_pts(i, 0) = msg->yaw_pts[i];
  NonUniformBspline yaw_traj(yaw_pts, 3, msg->yaw_dt);

  // Stale trajectory guard: see max_start_lateness_. The yaw spline shares start_time_, so
  // re-timing here keeps yaw consistent with position.
  ros::Time new_start_time = msg->start_time;
  const double late = (ros::Time::now() - new_start_time).toSec();
  // 2026-11-17 smooth A: exploration_node now always stamps start_time = the instant its start
  // state was taken from the old trajectory, so a slow plan arrives "late" by design. If the
  // spline evaluated at its own timing lines up with the last command (within
  // blend_max_offset_, XY), keep that timing: re-timing it to now would replay it from a point
  // the command has already passed (a backward step of v * late). Otherwise the guard below.
  bool keep_timing = false;
  if (late > max_start_lateness_ && have_last_out_ && late < pos_traj.getTimeSum() - 0.1) {
    const double dt = std::min(std::max((ros::Time::now() - last_out_time_).toSec(), 0.0), 0.05);
    const Eigen::Vector3d ref = last_out_pos_ + last_out_vel_ * dt;
    const Eigen::Vector3d pl = pos_traj.evaluateDeBoorT(late);
    const double d = Eigen::Vector2d(pl(0) - ref(0), pl(1) - ref(1)).norm();
    if (d <= blend_max_offset_) {
      keep_timing = true;
      ROS_WARN("[Traj server] bspline %ld started %.2f s ago and lines up with the last command "
               "(%.2f m): kept its timing.", long(msg->traj_id), late, d);
    }
  }
  if (late > max_start_lateness_ && !keep_timing) {
    Eigen::Vector3d p0 = pos_traj.evaluateDeBoorT(0.0);
    // No odometry yet means the offset is unknown, which is treated as too far.
    double offset = std::numeric_limits<double>::infinity();
    if (!odom.header.stamp.isZero()) {
      offset = Eigen::Vector2d(p0(0) - odom.pose.pose.position.x, p0(1) - odom.pose.pose.position.y)
                   .norm();  // XY only: Z is pinned to z_cruise_ in cmdCallback
    }
    if (offset <= max_retime_offset_) {
      ROS_WARN("[Traj server] bspline %ld started %.2f s ago but begins %.2f m from the vehicle: "
               "re-timed to now.", long(msg->traj_id), late, offset);
      new_start_time = ros::Time::now();
    } else {
      ROS_WARN("[Traj server] late bspline %ld rejected: started %.2f s ago, begins %.2f m from the "
               "vehicle (limits %.2f s / %.2f m).", long(msg->traj_id), late, offset,
               max_start_lateness_, max_retime_offset_);
      return;
    }
  }

  start_time_ = new_start_time;
  traj_id_ = msg->traj_id;

  traj_.clear();
  traj_.push_back(pos_traj);
  traj_.push_back(traj_[0].getDerivative());
  traj_.push_back(traj_[1].getDerivative());
  traj_.push_back(yaw_traj);
  traj_.push_back(yaw_traj.getDerivative());
  traj_.push_back(traj_[2].getDerivative());
  traj_duration_ = traj_[0].getTimeSum();
  // 2026-11-17 smooth A: remember the natural length (a cut by replanCallback is what enables
  // the bridge), clear any NO_FRONTIER hold, and blend from the last command on the next tick.
  traj_full_duration_ = traj_duration_;
  finish_hold_ = false;
  finish_hold_latched_ = false;
  pending_blend_ = have_last_out_;
  blend_active_ = false;

  receive_traj_ = true;
  new_traj_ = true;

  // Record the start time of flight
  if (start_time.isZero()) {
    ROS_WARN("start flight");
    start_time = ros::Time::now();
  }
}

// 2026-11-17 smooth A: exploration_node reports NO_FRONTIER (entering FINISH) on
// /planning/finish_hold. The pending cut is then the genuine end of the flight, so keep the
// original stop (see finish_hold_). A later bspline (FINISH re-check found work) clears it.
void finishHoldCallback(const std_msgs::Empty& msg) {
  if (!finish_hold_) ROS_WARN("[Traj server] planner reported NO_FRONTIER: no hand-over bridge.");
  finish_hold_ = true;
}

void explorationCompletedCallback(const std_msgs::Bool::ConstPtr& msg) {
  if (!msg->data) {  // FSM re-armed a too-early finish: take the topic back (not after a mission stop)
    if (exploration_done_ && !mission_stop_) {
      exploration_done_ = false;
      ROS_WARN("[Traj server] exploration re-armed: resuming /planning/pos_cmd.");
    }
    return;
  }
  if (msg->data && !exploration_done_) {
    exploration_done_ = true;
    ROS_WARN("[Traj server] exploration complete: releasing /planning/pos_cmd to the mission "
             "layer for the return leg.");
  }
}

// The mission's stop request releases the topic too. /exploration_completed alone is not
// enough: it comes from exploration_node, and when that process dies the last setpoint here
// kept streaming at 100 Hz and out-voted the mission's return commands (2026-10-16 runs
// _163708 and _171429: the vehicle hovered through the whole return, then landed 13-17 m from
// the pad).
void stopExplorationCallback(const std_msgs::Bool::ConstPtr& msg) {
  if (msg->data) mission_stop_ = true;
  if (msg->data && !exploration_done_) {
    exploration_done_ = true;
    ROS_WARN("[Traj server] stop requested by the mission layer: releasing /planning/pos_cmd.");
  }
}

void cmdCallback(const ros::TimerEvent& e) {
  // No publishing before receive traj data
  if (!receive_traj_) return;
  // Yield the topic once exploration is over; see exploration_done_.
  if (exploration_done_) return;

  ros::Time time_now = ros::Time::now();
  double t_cur = (time_now - start_time_).toSec();
  Eigen::Vector3d pos, vel, acc, jer;
  double yaw, yawdot;

  // Second safety net: a freshly received trajectory that is already over must not be answered
  // with a jump to its end point. Hold the previous command until a trajectory we can actually
  // fly arrives.
  if (new_traj_) {
    if (t_cur >= traj_duration_) {
      ROS_WARN_THROTTLE(1, "[Traj server] new trajectory %d already expired (t_cur %.2f >= %.2f): "
                           "holding previous command.", traj_id_, t_cur, traj_duration_);
      cmd.header.stamp = time_now;
      pos_cmd_pub.publish(cmd);
      return;
    }
    if (t_cur >= 0.0) new_traj_ = false;
  }

  if (t_cur < traj_duration_ && t_cur >= 0.0) {
    // Current time within range of planned traj
    pos = traj_[0].evaluateDeBoorT(t_cur);
    vel = traj_[1].evaluateDeBoorT(t_cur);
    acc = traj_[2].evaluateDeBoorT(t_cur);
    yaw = traj_[3].evaluateDeBoorT(t_cur)[0];
    yawdot = traj_[4].evaluateDeBoorT(t_cur)[0];
    jer = traj_[5].evaluateDeBoorT(t_cur);
  } else if (t_cur >= traj_duration_) {
    // 2026-11-17 smooth A: a trajectory cut by replanCallback (traj_duration_ shorter than the
    // spline) means the next trajectory is late. Bridge instead of zeroing v and a mid-flight;
    // see bridge_time_. Natural end, or NO_FRONTIER: original behaviour below.
    const bool cut = traj_duration_ < traj_full_duration_ - 1e-3;
    if (cut && bridge_time_ > 0.0 && !finish_hold_) {
      const double tau = t_cur - traj_duration_;
      evalBridge(tau, pos, vel, acc);
      jer.setZero();
      // Yaw follows the old yaw spline through the bridge window, then holds.
      const double ty = std::min(traj_duration_ + std::min(tau, bridge_time_), traj_full_duration_);
      yaw = traj_[3].evaluateDeBoorT(ty)[0];
      yawdot = (tau < bridge_time_ && ty < traj_full_duration_) ? traj_[4].evaluateDeBoorT(ty)[0] : 0.0;
      ROS_WARN_THROTTLE(1.0, "[Traj server] trajectory %d ended %.2f s before the next one: "
                             "bridging at %.2f m/s.", traj_id_, t_cur - traj_duration_, vel.norm());
    } else if (cut && finish_hold_ && t_cur - traj_duration_ > 0.02) {
      // NO_FRONTIER arrived while bridging: stop where the command is now (no jump back to
      // the cut point), v = a = 0.
      if (!finish_hold_latched_) {
        if (have_last_out_)
          finish_hold_pos_ = last_out_pos_;
        else
          finish_hold_pos_ = traj_[0].evaluateDeBoorT(traj_duration_);
        finish_hold_latched_ = true;
      }
      pos = finish_hold_pos_;
      vel.setZero();
      acc.setZero();
      jer.setZero();
      yaw = traj_[3].evaluateDeBoorT(traj_duration_)[0];
      yawdot = 0.0;
    } else {
      // Current time exceed range of planned traj
      // keep publishing the final position and yaw
      pos = traj_[0].evaluateDeBoorT(traj_duration_);
      vel.setZero();
      acc.setZero();
      jer.setZero();  // 2026-11-17 smooth A: was left uninitialised (only fed the energy sum)
      yaw = traj_[3].evaluateDeBoorT(traj_duration_)[0];
      yawdot = 0.0;
    }

    // Report info of the whole flight
    double len = traj_cmd_len_;
    double flight_t = (end_time - start_time).toSec();
    ROS_WARN_THROTTLE(2, "flight time: %lf, path length: %lf, mean vel: %lf, energy is: % lf ", flight_t,
                      len, len / flight_t, energy);
  } else {
    // 2026-11-17 smooth A: t_cur < 0 (trajectory starts in the future) used to fall through
    // and publish uninitialised pos/vel/acc. Re-send the previous command instead.
    ROS_WARN_THROTTLE(1.0, "[Traj server]: invalid time (t_cur %.3f): holding previous command.",
                      t_cur);
    cmd.header.stamp = time_now;
    pos_cmd_pub.publish(cmd);
    return;
  }

  // 2026-11-17 smooth A: switch blend (see blend_time_). Offsets are measured on the first tick
  // inside the new trajectory against the last command extrapolated to now.
  if (pending_blend_) {
    pending_blend_ = false;
    blend_active_ = false;
    if (have_last_out_ && blend_time_ > 0.0) {
      const double dt = std::min(std::max((time_now - last_out_time_).toSec(), 0.0), 0.05);
      const Eigen::Vector3d dp = last_out_pos_ + last_out_vel_ * dt - pos;
      if (Eigen::Vector2d(dp(0), dp(1)).norm() <= blend_max_offset_) {
        blend_dp_ = dp;
        blend_dv_ = last_out_vel_ - vel;
        blend_da_ = last_out_acc_ - acc;
        blend_start_ = time_now;
        blend_active_ = true;
      } else {
        ROS_WARN("[Traj server] trajectory %d starts %.2f m from the last command: not blended.",
                 traj_id_, Eigen::Vector2d(dp(0), dp(1)).norm());
      }
    }
  }
  if (blend_active_) {
    const double tb = (time_now - blend_start_).toSec();
    if (tb >= blend_time_) {
      blend_active_ = false;
    } else {
      const double w = 0.5 * (1.0 + cos(M_PI * std::max(tb, 0.0) / blend_time_));
      pos += w * blend_dp_;
      vel += w * blend_dv_;
      acc += w * blend_da_;
    }
  }
  last_out_pos_ = pos;
  last_out_vel_ = vel;
  last_out_acc_ = acc;
  last_out_time_ = time_now;
  have_last_out_ = true;

  if (isLoopCorrection) {
    pos = R_loop.transpose() * (pos - T_loop);
    vel = R_loop.transpose() * vel;
    acc = R_loop.transpose() * acc;

    Eigen::Vector3d yaw_dir(cos(yaw), sin(yaw), 0);
    yaw_dir = R_loop.transpose() * yaw_dir;
    yaw = atan2(yaw_dir[1], yaw_dir[0]);
  }

  // 2026-11-17 smooth A: yaw-rate cap, continuous across switches (see max_yaw_rate_).
  if (max_yaw_rate_ > 0.0) {
    if (!yaw_out_init_) {
      yaw_out_ = wrapAngle(yaw);
      yaw_out_time_ = time_now;
      yaw_out_init_ = true;
    }
    const double dt = std::min(std::max((time_now - yaw_out_time_).toSec(), 0.0), 0.1);
    const double err = wrapAngle(yaw - yaw_out_);
    const double max_step = max_yaw_rate_ * dt;
    if (std::fabs(err) <= max_step) {
      yaw_out_ = wrapAngle(yaw);
      yawdot = std::min(std::max(yawdot, -max_yaw_rate_), max_yaw_rate_);
    } else {
      yaw_out_ = wrapAngle(yaw_out_ + (err > 0.0 ? max_step : -max_step));
      yawdot = err > 0.0 ? max_yaw_rate_ : -max_yaw_rate_;
    }
    yaw_out_time_ = time_now;
    yaw = yaw_out_;
  }

  // 2026-11-17 smooth A: hard XY cap on the velocity feed-forward (see max_vel_cap_).
  if (max_vel_cap_ > 0.0) {
    const double sxy = std::hypot(vel(0), vel(1));
    if (sxy > max_vel_cap_) {
      vel(0) *= max_vel_cap_ / sxy;
      vel(1) *= max_vel_cap_ / sxy;
    }
  }

  cmd.header.stamp = time_now;
  cmd.trajectory_id = traj_id_;
  cmd.position.x = pos(0);
  cmd.position.y = pos(1);
  cmd.position.z = pos(2);
  cmd.velocity.x = vel(0);
  cmd.velocity.y = vel(1);
  cmd.velocity.z = vel(2);
  cmd.acceleration.x = acc(0);
  cmd.acceleration.y = acc(1);
  cmd.acceleration.z = acc(2);
  cmd.yaw = yaw;
  cmd.yaw_dot = yawdot;

  // Fixed-altitude 2D flight: force Z regardless of what the 3D bspline solved for, so
  // /planning/pos_cmd structurally cannot carry a non-cruise Z. See
  // PLANNING_DOCS/fixed_altitude_2d_flight_architecture_2026-09-03.md Sec 12.1.
  cmd.position.z = z_cruise_;
  cmd.velocity.z = 0.0;
  cmd.acceleration.z = 0.0;

  pos_cmd_pub.publish(cmd);

  // Draw cmd
  // Eigen::Vector3d dir(cos(yaw), sin(yaw), 0.0);
  // drawCmd(pos, 2 * dir, 2, Eigen::Vector4d(1, 1, 0, 0.7));
  // drawCmd(pos, vel, 0, Eigen::Vector4d(0, 1, 0, 1));
  // drawCmd(pos, acc, 1, Eigen::Vector4d(0, 0, 1, 1));
  // drawCmd(pos, pos_err, 3, Eigen::Vector4d(1, 1, 0, 0.7));
  percep_utils_->setPose(pos, yaw);
  vector<Eigen::Vector3d> l1, l2;
  percep_utils_->getFOV(l1, l2);
  drawFOV(l1, l2);

  // Record info of the executed traj
  if (traj_cmd_.size() == 0) {
    // Add the first position
    traj_cmd_.push_back(pos);
    last_cmd_pos_ = pos;
  } else if ((pos - last_cmd_pos_).norm() > 1e-6) {
    // Add new different commanded position. The length and energy see every command; the trail
    // keeps a point per 2 cm of motion (12-30 a second at the 0.6 m/s cap instead of ~100).
    traj_cmd_len_ += (pos - last_cmd_pos_).norm();
    last_cmd_pos_ = pos;
    if ((pos - traj_cmd_.back()).norm() > 0.02) traj_cmd_.push_back(pos);
    double dt = (time_now - last_time).toSec();
    energy += jer.squaredNorm() * dt;
    end_time = ros::Time::now();
  }
  last_time = time_now;

  // 2026-11-02: /planning/new is never published, so nothing ever cleared traj_cmd_ and the 4 Hz
  // travel_traj marker grew with flight time (~100 points per second of motion). With the 2 cm
  // spacing above a 10-minute mission is ~7-18k points; past 20000 the oldest 1000 go (like
  // traj_real_) as a backstop. The report's path length is accumulated in traj_cmd_len_.
  if (traj_cmd_.size() > 20000) traj_cmd_.erase(traj_cmd_.begin(), traj_cmd_.begin() + 1000);
}

void test() {
  // Test B-spline
  // Generate the first B-spline's control points from a sin curve
  vector<Eigen::Vector3d> samples;
  const double dt1 = M_PI / 6.0;
  for (double theta = 0; theta <= 2 * M_PI; theta += dt1) {
    Eigen::Vector3d sample(theta, sin(theta), 1);
    samples.push_back(sample);
  }
  Eigen::MatrixXd points(samples.size(), 3);
  for (int i = 0; i < samples.size(); ++i)
    points.row(i) = samples[i].transpose();

  Eigen::VectorXd times(samples.size() - 1);
  times.setConstant(dt1);
  times[0] += dt1;
  times[times.rows() - 1] += dt1;
  Eigen::Vector3d zero(0, 0, 0);

  PolynomialTraj poly;
  PolynomialTraj::waypointsTraj(points, zero, zero, zero, zero, times, poly);

  const int degree = 5;
  double duration = poly.getTotalTime();
  vector<Eigen::Vector3d> traj_pts;
  for (double ts = 0; ts <= duration; ts += 0.01)
    traj_pts.push_back(poly.evaluate(ts, 0));
  // displayTrajWithColor(traj_pts, 0.05, Eigen::Vector4d(1, 0, 0, 1), 99);

  // Fit the polynomialw with B-spline
  const int seg_num = 30;
  double dt = duration / seg_num;
  vector<Eigen::Vector3d> point_set, boundary_der;
  for (double ts = 0; ts <= 1e-3 + duration; ts += dt)
    point_set.push_back(poly.evaluate(ts, 0));

  boundary_der.push_back(poly.evaluate(0, 1));
  boundary_der.push_back(poly.evaluate(duration, 1));
  boundary_der.push_back(poly.evaluate(0, 2));
  boundary_der.push_back(poly.evaluate(duration, 2));

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(dt, point_set, boundary_der, degree, ctrl_pts);
  NonUniformBspline fitted(ctrl_pts, degree, dt);

  traj_pts.clear();
  double duration2 = fitted.getTimeSum();
  for (double ts = 0; ts <= duration2; ts += 0.01)
    traj_pts.push_back(fitted.evaluateDeBoorT(ts));

  vector<Eigen::Vector3d> ctrl_pts_vec;
  for (int i = 0; i < ctrl_pts.rows(); ++i) {
    Eigen::Vector3d pr = ctrl_pts.row(i).transpose();
    ctrl_pts_vec.push_back(pr);
  }
  displayTrajWithColor(ctrl_pts_vec, 0.1, Eigen::Vector4d(1, 1, 0, 1), 98);
  displayTrajWithColor(traj_pts, 0.05, Eigen::Vector4d(1, 0, 0, 1), 99);

  auto vel = fitted.getDerivative();
  auto acc = vel.getDerivative();

  ros::Duration(0.1).sleep();

  // Pub the traj
  auto t1 = ros::Time::now();
  double tn = (ros::Time::now() - t1).toSec();
  while (tn < duration && ros::ok()) {
    // Eigen::Vector3d p = bspline.evaluateDeBoorT(tn);
    // Eigen::Vector3d v = vel.evaluateDeBoorT(tn);
    // Eigen::Vector3d a = acc.evaluateDeBoorT(tn);
    Eigen::Vector3d p = fitted.evaluateDeBoorT(tn);
    Eigen::Vector3d v = vel.evaluateDeBoorT(tn);
    Eigen::Vector3d a = acc.evaluateDeBoorT(tn);

    cmd.header.stamp = ros::Time::now();
    cmd.position.x = p(0);
    cmd.position.y = p(1);
    cmd.position.z = p(2);
    cmd.velocity.x = v(0);
    cmd.velocity.y = v(1);
    cmd.velocity.z = v(2);
    cmd.acceleration.x = a(0);
    cmd.acceleration.y = a(1);
    cmd.acceleration.z = a(2);
    pos_cmd_pub.publish(cmd);

    ros::Duration(0.02).sleep();
    tn = (ros::Time::now() - t1).toSec();
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "traj_server");
  ros::NodeHandle node;
  ros::NodeHandle nh("~");

  ros::Subscriber bspline_sub = node.subscribe("planning/bspline", 10, bsplineCallback);
  ros::Subscriber replan_sub = node.subscribe("planning/replan", 10, replanCallback);
  ros::Subscriber new_sub = node.subscribe("planning/new", 10, newCallback);
  ros::Subscriber odom_sub = node.subscribe("/odom_world", 50, odomCallbck);
  ros::Subscriber pg_T_vio_sub = node.subscribe("/loop_fusion/pg_T_vio", 10, pgTVioCallback);

  ros::Subscriber expl_done_sub =
      node.subscribe("/exploration_completed", 1, explorationCompletedCallback);
  ros::Subscriber stop_sub = node.subscribe("/mission/stop_exploration", 1, stopExplorationCallback);
  // 2026-11-17 smooth A: NO_FRONTIER from exploration_node (see finishHoldCallback).
  ros::Subscriber finish_sub = node.subscribe("/planning/finish_hold", 10, finishHoldCallback);

  cmd_vis_pub = node.advertise<visualization_msgs::Marker>("planning/position_cmd_vis", 10);
  pos_cmd_pub = node.advertise<quadrotor_msgs::PositionCommand>("/position_cmd", 50);
  traj_pub = node.advertise<visualization_msgs::Marker>("planning/travel_traj", 10);

  ros::Timer cmd_timer = node.createTimer(ros::Duration(0.01), cmdCallback);
  ros::Timer vis_timer = node.createTimer(ros::Duration(0.25), visCallback);

  nh.param("traj_server/pub_traj_id", pub_traj_id_, -1);
  // 2026-11-17 smooth A: this private lookup resolved to /traj_server/fsm/replan_time, which
  // nothing sets, so the cut in replanCallback used 0.1 s while exploration_node plans from
  // 0.2 s ahead (algorithm.xml fsm/replan_time). Fall back to the planner's own value.
  if (nh.getParam("fsm/replan_time", replan_time_)) {
    ROS_INFO("[Traj server] replan_time %.3f s (private param).", replan_time_);
  } else if (node.getParam("/exploration_node/fsm/replan_time", replan_time_)) {
    ROS_INFO("[Traj server] replan_time %.3f s (from /exploration_node/fsm/replan_time).",
             replan_time_);
  } else {
    replan_time_ = 0.2;
    ROS_WARN("[Traj server] fsm/replan_time not found; using %.3f s.", replan_time_);
  }
  // 2026-11-17 smooth A: bridge, blend, yaw-rate and speed caps (see their globals).
  nh.param("traj_server/bridge_time", bridge_time_, 0.3);
  bridge_time_ = std::min(std::max(bridge_time_, 0.0), 0.3);
  nh.param("traj_server/bridge_brake_acc", bridge_brake_acc_, 1.0);
  nh.param("traj_server/blend_time", blend_time_, 0.25);
  nh.param("traj_server/blend_max_offset", blend_max_offset_, 0.15);
  nh.param("traj_server/max_yaw_rate", max_yaw_rate_, 0.8);
  {
    double max_vel = 0.6, factor = 1.1;
    if (!nh.getParam("traj_server/max_vel", max_vel))
      node.param("/exploration_node/manager/max_vel", max_vel, 0.6);
    nh.param("traj_server/max_vel_factor", factor, 1.1);
    max_vel_cap_ = (max_vel > 0.0 && factor > 0.0) ? max_vel * factor : -1.0;
  }
  ROS_INFO("[Traj server] smooth A: bridge %.2f s, brake %.2f m/s^2, blend %.2f s / %.2f m, "
           "yaw rate cap %.2f rad/s, speed cap %.2f m/s.", bridge_time_, bridge_brake_acc_,
           blend_time_, blend_max_offset_, max_yaw_rate_, max_vel_cap_);
  nh.param("loop_correction/isLoopCorrection", isLoopCorrection, false);
  nh.param("traj_server/max_start_lateness", max_start_lateness_, 0.5);
  nh.param("traj_server/max_retime_offset", max_retime_offset_, 0.5);

  Eigen::Vector3d init_pos;
  nh.param("traj_server/init_x", init_pos[0], 0.0);
  nh.param("traj_server/init_y", init_pos[1], 0.0);
  nh.param("traj_server/init_z", init_pos[2], 0.0);
  nh.param("traj_server/z_cruise", z_cruise_, 1.4);
  init_pos[2] = z_cruise_;  // keep the very first published command already consistent

  ROS_WARN("[Traj server]: init...");
  ros::Duration(1.0).sleep();

  // Control parameter
  cmd.kx = { 5.7, 5.7, 6.2 };
  cmd.kv = { 3.4, 3.4, 4.0 };

  std::cout << start_time.toSec() << std::endl;
  std::cout << end_time.toSec() << std::endl;

  cmd.header.stamp = ros::Time::now();
  cmd.header.frame_id = "world";
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = traj_id_;
  cmd.position.x = init_pos[0];
  cmd.position.y = init_pos[1];
  cmd.position.z = init_pos[2];
  cmd.velocity.x = 0.0;
  cmd.velocity.y = 0.0;
  cmd.velocity.z = 0.0;
  cmd.acceleration.x = 0.0;
  cmd.acceleration.y = 0.0;
  cmd.acceleration.z = 0.0;
  cmd.yaw = 0.0;
  cmd.yaw_dot = 0.0;

  percep_utils_.reset(new PerceptionUtils(nh));

  // test();
  // Removed: an unconditional 1m climb-then-descend startup wiggle used to run here (upstream
  // FUEL bring-up/demo leftover), publishing straight to /planning/pos_cmd before any real
  // trajectory existed. It bypassed every altitude safeguard (frontier Z-band, virtual ceiling,
  // the guard's clamp) since none of them run on this path, and test_takeoff.sh starts this node
  // after the vehicle is already armed and in OFFBOARD, so it was a live, unconditional Z
  // excursion on every mission. flight_envelope_guard.py's timer_cb already streams a safe hold
  // setpoint whenever no fresh command has arrived, so nothing needs to replace this. See
  // PLANNING_DOCS/fixed_altitude_2d_flight_architecture_2026-09-03.md Sec 11.

  R_loop = Eigen::Quaterniond(1, 0, 0, 0).toRotationMatrix();
  T_loop = Eigen::Vector3d(0, 0, 0);

  ROS_WARN("[Traj server]: ready.");
  ros::spin();

  return 0;
}
