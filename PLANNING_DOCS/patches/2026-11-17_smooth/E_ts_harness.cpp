// 2026-11-17 smooth E offline check of the position-consistent speed cap in traj_server.cpp.
// Drives the REAL traj_server.cpp (cmdCallback, bsplineCallback, replanCallback) with simulated
// time, like A_harness.cpp. Needs a private rosmaster (PerceptionUtils reads params):
//   roscore -p 11399 &  ROS_MASTER_URI=http://localhost:11399 ./e_ts
#define main traj_server_main
#include "/home/developer/NIDAR/catkin_ws/src/fuel/fuel_planner/plan_manage/src/traj_server.cpp"
#undef main
#include <cstdio>
#include <functional>

static double T0 = 1000.0;
static ros::Time at(double t) { return ros::Time(T0 + t); }

// Uniform cubic B-spline through samples of f (x along the path), dt 0.05.
bspline::BsplinePtr curve(int id, double start, std::function<Eigen::Vector3d(double)> f,
                          double t0, double D) {
  const double dt = 0.05;
  int n = int(std::round(D / dt)) + 2;
  bspline::BsplinePtr m(new bspline::Bspline);
  m->order = 3; m->traj_id = id; m->start_time = at(start);
  for (int i = 0; i <= n; ++i) {
    Eigen::Vector3d c = f(t0 + (i - 1) * dt);
    geometry_msgs::Point q; q.x = c.x(); q.y = c.y(); q.z = c.z();
    m->pos_pts.push_back(q);
  }
  for (int k = 0; k < n + 5; ++k) m->knots.push_back((k - 3) * dt);
  m->yaw_dt = dt;
  for (int i = 0; i <= n; ++i) m->yaw_pts.push_back(0.0);
  return m;
}

// Speed profile: 0.85 m/s until 1.5 s, ramp to 0.3 m/s by 2.5 s, then 0.3 m/s. Path: x axis,
// with a 90 deg left turn of radius 1 m starting at s = 2.0 m (so lag and turn interact).
static double g_vhi = 0.85;  // spline speed of the fast phase (s1: median 0.70, p95 0.87 when capped)
static double sOf(double t) {
  const double a = (g_vhi - 0.3);  // ramp g_vhi -> 0.3 over 1 s
  if (t < 1.5) return g_vhi * t;
  if (t < 2.5) { double u = t - 1.5; return g_vhi * 1.5 + g_vhi * u - 0.5 * a * u * u; }
  return g_vhi * 1.5 + g_vhi - 0.5 * a + 0.3 * (t - 2.5);
}
static Eigen::Vector3d pathAt(double s) {
  if (s < 2.0) return Eigen::Vector3d(s, 0, 1.4);
  double a = s - 2.0;
  if (a < M_PI / 2) return Eigen::Vector3d(2.0 + sin(a), 1.0 - cos(a), 1.4);
  return Eigen::Vector3d(3.0, 1.0 + (a - M_PI / 2), 1.4);
}

struct Rec { double t, x, y, vx, vy, sx, sy; };

static void reset_state(bool cap_pos) {
  traj_id_ = 0; receive_traj_ = false; new_traj_ = false; exploration_done_ = false;
  have_last_out_ = false; pending_blend_ = blend_active_ = false; yaw_out_init_ = false;
  finish_hold_ = finish_hold_latched_ = false; traj_.clear();
  odom.header.stamp = at(0);
  replan_time_ = 0.2; bridge_time_ = 0.3; bridge_brake_acc_ = 1.5; blend_time_ = 0.25;
  blend_max_offset_ = 0.15; max_yaw_rate_ = 0.8; max_vel_cap_ = 0.66;
  cap_position_ = cap_pos; cap_max_lag_ = 0.3; cap_catchup_tau_ = 0.5;
  cap_lag_.setZero(); cap_time_init_ = false;
}

// handover: replan at 1.0 s, new trajectory (same profile from tr+0.2) arrives 1.2 s.
static std::vector<Rec> run(bool cap_pos, bool handover) {
  reset_state(cap_pos);
  std::vector<Rec> out;
  auto f = [](double t) { return pathAt(sOf(t)); };
  ros::Time::setNow(at(0));
  bsplineCallback(curve(1, 0.0, f, 0.0, 6.0));
  for (int k = 0; k <= 700; ++k) {
    double t = k * 0.01;
    ros::Time::setNow(at(t));
    if (handover && k == 100) replanCallback(std_msgs::Empty());
    if (handover && k == 120) bsplineCallback(curve(2, 1.2, f, 1.2, 4.8));
    cmdCallback(ros::TimerEvent());
    Eigen::Vector3d sp = pathAt(sOf(std::min(t, 6.0)));
    out.push_back({t, cmd.position.x, cmd.position.y, cmd.velocity.x, cmd.velocity.y, sp.x(), sp.y()});
  }
  return out;
}

static void report(const char* name, const std::vector<Rec>& r) {
  double max_v = 0, max_dv = 0, max_err = 0, max_pos_speed = 0, max_lag = 0, end_lag = 0;
  double surge = 0;  // PX4-style: v_ff + 0.95 * (p_cmd - p_followed), vehicle follows v_ff exactly
  double px = r[0].x, py = r[0].y;
  for (size_t i = 1; i < r.size(); ++i) {
    if (r[i].t < 0.1) { px = r[i].x; py = r[i].y; continue; }  // start-up tick from rest
    if (r[i].t > 5.5) break;  // the 6 s test spline ends at 0.3 m/s: natural-end stop, not E
    double sp = std::hypot(r[i].vx, r[i].vy);
    max_v = std::max(max_v, sp);
    max_dv = std::max(max_dv, std::hypot(r[i].vx - r[i-1].vx, r[i].vy - r[i-1].vy));
    double ex = r[i].x - r[i-1].x - 0.5 * (r[i].vx + r[i-1].vx) * 0.01;
    double ey = r[i].y - r[i-1].y - 0.5 * (r[i].vy + r[i-1].vy) * 0.01;
    max_err = std::max(max_err, std::hypot(ex, ey));
    max_pos_speed = std::max(max_pos_speed, std::hypot(r[i].x - r[i-1].x, r[i].y - r[i-1].y) / 0.01);
    double lag = std::hypot(r[i].sx - r[i].x, r[i].sy - r[i].y);
    max_lag = std::max(max_lag, lag);
    end_lag = lag;
    // a vehicle that flies the velocity feed-forward: accumulated position error
    px += r[i].vx * 0.01; py += r[i].vy * 0.01;
    double e = std::hypot(r[i].x - px, r[i].y - py);
    surge = std::max(surge, sp + 0.95 * e);
  }
  printf("%-34s max|v_ff| %.3f  max pos-speed %.3f  max|dv|/tick %.4f  pos/vel mismatch %.4f m/tick"
         "  PX4 v_ff+P*err max %.3f m/s  lag max %.3f end %.3f m\n",
         name, max_v, max_pos_speed, max_dv, max_err, surge, max_lag, end_lag);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "smoothE_ts_harness", ros::init_options::NoSigintHandler);
  ros::NodeHandle nh("~");
  percep_utils_.reset(new PerceptionUtils(nh));
  R_loop.setIdentity(); T_loop.setZero();
  cmd_vis_pub = nh.advertise<visualization_msgs::Marker>("e_cmd_vis", 10);
  pos_cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("e_pos_cmd", 50);
  traj_pub = nh.advertise<visualization_msgs::Marker>("e_traj", 10);
  for (double vhi : {0.72, 0.85}) {
    g_vhi = vhi;
    printf("-- spline %.2f m/s for 1.5 s, ramp to 0.30 m/s, 90 deg turn (R 1 m) from s = 2 m --\n", vhi);
    report("A (velocity cap only)", run(false, false));
    report("E (position-consistent cap)", run(true, false));
    report("A, hand-over 1.0/1.2 s", run(false, true));
    report("E, hand-over 1.0/1.2 s", run(true, true));
  }
  return 0;
}
