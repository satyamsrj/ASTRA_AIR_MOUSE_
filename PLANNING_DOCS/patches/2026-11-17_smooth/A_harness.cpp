// 2026-11-17 smooth A offline check: drives the REAL traj_server.cpp callbacks with simulated
// time (ros::Time::setNow) and synthetic bsplines, then measures command continuity.
#define main traj_server_main
#include "/home/developer/NIDAR/catkin_ws/src/fuel/fuel_planner/plan_manage/src/traj_server.cpp"
#undef main
#include <cstdio>
#include <functional>

static double T0 = 1000.0;  // absolute sim time of t = 0
static ros::Time at(double t) { return ros::Time(T0 + t); }

// Uniform cubic B-spline along a straight line: pos(t) = p0 + v t over [0, D].
bspline::BsplinePtr line(int id, double start, Eigen::Vector3d p0, Eigen::Vector3d v, double D,
                         std::function<double(double)> yawf) {
  const double dt = 0.1;
  int n = int(std::round(D / dt)) + 2;
  bspline::BsplinePtr m(new bspline::Bspline);
  m->order = 3;
  m->traj_id = id;
  m->start_time = at(start);
  for (int i = 0; i <= n; ++i) {
    geometry_msgs::Point q;
    Eigen::Vector3d c = p0 + v * (i - 1) * dt;
    q.x = c.x(); q.y = c.y(); q.z = c.z();
    m->pos_pts.push_back(q);
  }
  for (int k = 0; k < n + 5; ++k) m->knots.push_back((k - 3) * dt);
  m->yaw_dt = dt;
  for (int i = 0; i <= n; ++i) m->yaw_pts.push_back(yawf((i - 1) * dt));
  return m;
}

bspline::BsplinePtr curve(int id, double start, std::function<Eigen::Vector3d(double)> f, double t0,
                          double D) {
  const double dt = 0.1;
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

struct Rec { double t, x, y, vx, vy, ax, ay, yaw, yd; };

void reset_state() {
  traj_id_ = 0; receive_traj_ = false; new_traj_ = false; exploration_done_ = false;
  have_last_out_ = false; pending_blend_ = blend_active_ = false; yaw_out_init_ = false;
  finish_hold_ = finish_hold_latched_ = false; traj_.clear();
  odom.header.stamp = at(0); odom.pose.pose.position.x = 0; odom.pose.pose.position.y = 0;
}

void set_mode(bool smooth) {
  if (smooth) {
    replan_time_ = 0.2; bridge_time_ = 0.3; bridge_brake_acc_ = 1.5; blend_time_ = 0.25;
    blend_max_offset_ = 0.15; max_yaw_rate_ = 0.8; max_vel_cap_ = 0.66;
  } else {  // emulates the pre-change server: 0.1 s replan_time, no bridge/blend/caps
    replan_time_ = 0.1; bridge_time_ = 0.0; blend_time_ = 0.0; max_yaw_rate_ = 0.0; max_vel_cap_ = -1;
  }
}

// One hand-over: traj 1 along +x at speed s; replan announced at tr; new traj (same line, from
// traj-1 state at tr+0.2) arrives at t_arr (< 0: never). FSM start_time: smooth -> tr+0.2,
// old -> max(t_arr, tr+0.2).
std::vector<Rec> run(bool smooth, double s, double tr, double t_arr, bool finish = false,
                     std::function<double(double)> yaw1 = [](double) { return 0.0; },
                     std::function<double(double)> yaw2 = [](double) { return 0.0; }) {
  reset_state(); set_mode(smooth);
  std::vector<Rec> out;
  Eigen::Vector3d v(s, 0, 0), p0(0, 0, 1.4);
  ros::Time::setNow(at(0));
  bsplineCallback(line(1, 0.0, p0, v, 4.0, yaw1));
  bool replanned = false, arrived = false;
  for (int k = 0; k <= 400; ++k) {
    double t = k * 0.01;
    ros::Time::setNow(at(t));
    if (!replanned && t >= tr - 1e-9) { replanCallback(std_msgs::Empty()); replanned = true;
      if (finish) finishHoldCallback(std_msgs::Empty()); }
    if (!arrived && t_arr >= 0 && t >= t_arr - 1e-9) {
      double ts = smooth ? tr + 0.2 : std::max(t_arr, tr + 0.2);
      odom.pose.pose.position.x = cmd.position.x;  // vehicle near the command
      bsplineCallback(line(2, ts, p0 + v * (tr + 0.2), v, 3.0,
                           [&](double tt) { return yaw2(tt); }));
      arrived = true;
    }
    cmdCallback(ros::TimerEvent());
    out.push_back({t, cmd.position.x, cmd.position.y, cmd.velocity.x, cmd.velocity.y,
                   cmd.acceleration.x, cmd.acceleration.y, cmd.yaw, cmd.yaw_dot});
  }
  return out;
}

void report(const char* name, const std::vector<Rec>& r, double t_lo, double t_hi) {
  double min_v = 1e9, max_dv = 0, max_dp_err = 0, max_yd = 0, max_dyaw = 0, max_v = 0;
  for (size_t i = 1; i < r.size(); ++i) {
    if (r[i].t < t_lo || r[i].t > t_hi) continue;
    double sp = std::hypot(r[i].vx, r[i].vy);
    min_v = std::min(min_v, sp); max_v = std::max(max_v, sp);
    max_dv = std::max(max_dv, std::hypot(r[i].vx - r[i-1].vx, r[i].vy - r[i-1].vy));
    // position step not explained by the commanded velocity
    double ex = r[i].x - r[i-1].x - 0.5 * (r[i].vx + r[i-1].vx) * 0.01;
    double ey = r[i].y - r[i-1].y - 0.5 * (r[i].vy + r[i-1].vy) * 0.01;
    max_dp_err = std::max(max_dp_err, std::hypot(ex, ey));
    double dy = std::fabs(wrapAngle(r[i].yaw - r[i-1].yaw));
    max_dyaw = std::max(max_dyaw, dy / 0.01); max_yd = std::max(max_yd, std::fabs(r[i].yd));
  }
  printf("%-44s min|v| %.3f max|v| %.3f max|dv|/tick %.3f  pos-step %.3f m  yaw rate %.2f (yaw_dot %.2f) rad/s\n",
         name, min_v, max_v, max_dv, max_dp_err, max_dyaw, max_yd);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "smoothA_harness", ros::init_options::NoSigintHandler);
  ros::NodeHandle nh("~");
  percep_utils_.reset(new PerceptionUtils(nh));
  ros::Time::setNow(at(0));
  R_loop.setIdentity(); T_loop.setZero();
  const double tr = 1.0;  // replan announced
  struct C { const char* n; double arr; };
  C cases[] = {{"on time (arrive tr+0.20)", 1.20}, {"late 0.45 (arrive tr+0.45)", 1.45},
               {"late 0.65 (bridge)", 1.65}, {"late 0.95 (bridge+brake)", 1.95},
               {"never (plan fails)", -1}};
  for (auto& c : cases) {
    for (int sm = 0; sm < 2; ++sm) {
      char nm[96]; snprintf(nm, sizeof nm, "%s %s", sm ? "NEW" : "OLD", c.n);
      auto r = run(sm, 0.6, tr, c.arr);
      report(nm, r, 0.9, 3.5);
      if (c.arr < 0 && sm) printf("    final cmd: x %.3f v %.3f (cut point x %.3f)\n", r.back().x, r.back().vx, 0.6 * 1.5);
    }
  }
  // NO_FRONTIER: original stop behaviour must be kept.
  for (int sm = 0; sm < 2; ++sm) {
    auto r = run(sm, 0.6, tr, -1, true);
    char nm[96]; snprintf(nm, sizeof nm, "%s NO_FRONTIER at replan", sm ? "NEW" : "OLD");
    report(nm, r, 0.9, 3.5);
    printf("    final cmd: x %.3f v %.3f\n", r.back().x, r.back().vx);
  }
  // Yaw: traj 1 swings 0 -> 3 rad at 6 rad/s from t=0.5; traj 2 holds 3.0 rad.
  auto yaw1 = [](double t) { return t < 0.5 ? 0.0 : std::min(3.0, 6.0 * (t - 0.5)); };
  for (int sm = 0; sm < 2; ++sm) {
    auto r = run(sm, 0.6, tr, 1.20, false, yaw1, [](double) { return 3.0; });
    char nm[96]; snprintf(nm, sizeof nm, "%s yaw swing 6 rad/s + switch", sm ? "NEW" : "OLD");
    report(nm, r, 0.0, 4.0);
    printf("    yaw at t=1.0 %.3f, t=2.0 %.3f, t=4.0 %.3f\n", r[100].yaw, r[200].yaw, r[400].yaw);
  }
  // Speed cap: 0.8 m/s spline.
  for (int sm = 0; sm < 2; ++sm) {
    auto r = run(sm, 0.8, tr, 1.20);
    char nm[96]; snprintf(nm, sizeof nm, "%s 0.8 m/s spline (cap 0.66)", sm ? "NEW" : "OLD");
    report(nm, r, 0.3, 3.0);
  }
  // Arc (R 1 m, 0.6 m/s): late arrival and never; bridge must stay on the planned arc.
  auto arc = [](double t) { return Eigen::Vector3d(cos(0.6 * t), sin(0.6 * t), 1.4); };
  struct A { const char* n; double arr; };
  A acs[] = {{"arc late 0.65", 1.65}, {"arc late 0.95", 1.95}, {"arc never", -1}};
  for (auto& c : acs) for (int sm = 0; sm < 2; ++sm) {
    reset_state(); set_mode(sm);
    std::vector<Rec> r; double maxdev = 0;
    ros::Time::setNow(at(0));
    bsplineCallback(curve(1, 0.0, arc, 0.0, 4.0));
    bool rp = false, ar = false;
    for (int k = 0; k <= 400; ++k) {
      double t = k * 0.01; ros::Time::setNow(at(t));
      if (!rp && t >= tr - 1e-9) { replanCallback(std_msgs::Empty()); rp = true; }
      if (!ar && c.arr >= 0 && t >= c.arr - 1e-9) {
        double ts = sm ? tr + 0.2 : std::max(c.arr, tr + 0.2);
        odom.pose.pose.position.x = cmd.position.x; odom.pose.pose.position.y = cmd.position.y;
        bsplineCallback(curve(2, ts, arc, tr + 0.2, 3.0)); ar = true;
      }
      cmdCallback(ros::TimerEvent());
      r.push_back({t, cmd.position.x, cmd.position.y, cmd.velocity.x, cmd.velocity.y,
                   cmd.acceleration.x, cmd.acceleration.y, cmd.yaw, cmd.yaw_dot});
      if (t > 1.0 && t < 2.0) maxdev = std::max(maxdev, std::fabs(std::hypot(cmd.position.x, cmd.position.y) - 1.0));
    }
    char nm[96]; snprintf(nm, sizeof nm, "%s %s", sm ? "NEW" : "OLD", c.n);
    report(nm, r, 0.9, 3.5);
    printf("    max off-arc 1.0-2.0 s: %.3f m; final (%.3f, %.3f) |v| %.3f\n", maxdev, r.back().x, r.back().y, std::hypot(r.back().vx, r.back().vy));
  }
  return 0;
}
