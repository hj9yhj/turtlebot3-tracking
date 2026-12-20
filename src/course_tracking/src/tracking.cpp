#include "tracking.hpp"
#include "osqp.h"
#include "workspace.h"
#include "cost.hpp"
#include <chrono>

namespace track {
// Path inputs are in the tangent frame. Place the requested initial robot at
// origin.
Path::Path(std::string route, double param, double amp, double offset,
           double yaw, Pose origin, double span, double entry, double exit) {
  if (!(fabs(offset) <= max_initial_offset_m))
    throw std::invalid_argument("initial offset must be within +/-0.50 m");
  uturn = route == "uturn";
  double L = span, k = 0;
  const bool bend = route == "turn" || uturn;
  const double sweep = uturn ? M_PI : M_PI / 2;
  if (bend)
    L = entry + exit + fabs(param) * sweep;
  else if (route == "sine")
    k = 2 * M_PI / param;
  else if (route == "line")
    L = param;
  else
    throw std::invalid_argument("unknown route");
  if (!std::isfinite(L + param + amp + offset + yaw) || fabs(param) < .2 ||
      L <= 0 || L > 20 || (bend && (entry < 0 || exit < 0)))
    throw std::invalid_argument("bad path parameters");
  double start = atan(amp * k), a = origin.h - yaw - start, c = cos(a),
         s = sin(a);
  int count = ceil(L / .003);
  for (int i = 0; i <= count; i++) {
    double u = L * i / count, x = u, y = 0, h = 0;
    if (bend && u > entry) {
      double r = fabs(param), q = std::min((u - entry) / r, sweep);
      double tail = std::max(0., u - L + exit);
      h = copysign(q, param);
      x = entry + r * sin(q);
      y = param * (1 - cos(q));
      if (uturn)
        x -= tail;
      else
        y += copysign(tail, param);
    } else if (route == "sine") {
      y = amp * sin(k * u);
      h = atan(amp * k * cos(k * u));
    }
    Pose p{origin.x + c * x - s * y + offset * sin(origin.h - yaw),
           origin.y + s * x + c * y - offset * cos(origin.h - yaw),
           wrap(h + a)};
    arc.push_back(i ? arc.back() +
                          hypot(p.x - points.back().x, p.y - points.back().y)
                    : 0);
    points.push_back(p);
  }
}
Pose Path::at(double s) const {
  if (s >= length()) {
    auto p = points.back();
    double d = s - length();
    return {p.x + d * cos(p.h), p.y + d * sin(p.h), p.h};
  }
  auto i =
      std::upper_bound(arc.begin(), arc.end(), std::max(s, 0.)) - arc.begin();
  double t = (s - arc[i - 1]) / (arc[i] - arc[i - 1]);
  auto p = points[i - 1], b = points[i];
  return {p.x + t * (b.x - p.x), p.y + t * (b.y - p.y),
          wrap(p.h + t * wrap(b.h - p.h))};
}
Projection Path::project(Pose p, double previous_s) const {
  double best = INFINITY, s = 0;
  size_t first = 1, end = arc.size();
  if (uturn && previous_s >= 0) {
    // A large initial offset can put the robot closer to the return leg.
    // Match locally along the path, starting at s=0. The largest commanded
    // step is 0.022 m. Allow extra travel for cornering and odometry jitter.
    constexpr double window = .15;
    first = std::lower_bound(arc.begin() + 1, arc.end(), previous_s - window)
            - arc.begin();
    end = std::upper_bound(arc.begin(), arc.end(), previous_s + window)
          - arc.begin();
  }
  for (size_t i = first; i < end; ++i) {
    auto a = points[i - 1], b = points[i];
    double dx = b.x - a.x, dy = b.y - a.y, x = p.x - a.x, y = p.y - a.y;
    double t = std::clamp((x * dx + y * dy) / (dx * dx + dy * dy), 0., 1.);
    x -= dx * t;
    y -= dy * t;
    if (x * x + y * y < best) {
      best = x * x + y * y;
      s = arc[i - 1] + t * (arc[i] - arc[i - 1]);
    }
  }
  auto b = at(s);
  return {s, (p.y - b.y) * cos(b.h) - (p.x - b.x) * sin(b.h), wrap(p.h - b.h)};
}
// One generated OSQP workspace per process. Its initial matrix is the
// original 0.15 m/s, 20 Hz case. Update it once when an episode changes.
static void configure_mpc(const Motion &motion) {
  static Motion current;
  osqp_cold_start(&solver);
  if (motion.period == current.period && motion.speed == current.speed)
    return;
  // P = 2 (Qy B'B + Qh H'H + R D'D), dense upper triangle in CSC order.
  // H[k,i] = T, B[k,i] = T * distance * (k-i), for k >= i.
  std::array<OSQPFloat, N * (N + 1) / 2> upper{};
  int index = 0;
  for (int j = 0; j < N; ++j) {
    for (int i = 0; i <= j; ++i) {
      double lateral = 0;
      for (int k = j; k < N; ++k)
        lateral += (k - i) * (k - j);
      double diff = i == j ? (j == N - 1 ? 1. : 2.) : (i == j - 1 ? -1. : 0.);
      upper[index++] = 2 * (motion.period * motion.period *
          (cost::lateral * motion.distance * motion.distance * lateral +
           cost::heading * (N - j)) + cost::change * diff);
    }
  }
  // OSQP rescales the new matrix using q. Clear the previous episode's
  // linear cost so that setup matches a fresh solver for the new period.
  std::array<OSQPFloat, N> zero{};
  if (osqp_update_data_vec(&solver, zero.data(), nullptr, nullptr) ||
      osqp_update_data_mat(&solver, upper.data(), nullptr, index, nullptr,
                           nullptr, 0))
    throw std::runtime_error("could not update MPC prediction matrix");
  current = motion;
}
Task::Task(Path p, std::string m, std::string weights, Motion config)
    : path(std::move(p)), mode(m), motion(config) {
  if (mode == "mpc")
    configure_mpc(motion);
  else if (mode == "bc")
    valid = load_model(&model, weights.c_str());
  else if (mode != "pid")
    throw std::invalid_argument("unknown controller");
}
// Condensed QP: propagate the zero-input trajectory, accumulate B'Qx and D'R d.
// The generated solver owns one warm-start workspace per process.
static void optimize(Step &a, double prev, bool fault, const Motion &motion) {
  const double ds = motion.distance, dt = motion.period;
  double q[N] = {}, lo[2 * N], hi[2 * N], e = a.p.e, h = a.p.psi;
  for (int i = 0; i < N; i++) {
    e += ds * h;
    h -= a.features[i + 3];
    for (int j = 0; j <= i; j++)
      q[j] += 2 * dt * (cost::lateral * e * ds * (i - j) + cost::heading * h);
    lo[i] = -.8;
    hi[i] = .8;
    lo[N + i] = -.1;
    hi[N + i] = .1;
  }
  q[0] -= 2 * cost::change * prev;
  lo[N] += prev;
  hi[N] += prev;
  if (fault || osqp_update_data_vec(&solver, q, lo, hi) ||
      osqp_solve(&solver)) {
    a.status = -1;
    a.reason = "solver_error";
    return;
  }
  a.status = solver.info->status_val;
  a.iterations = solver.info->iter;
  if (a.status != OSQP_SOLVED) {
    a.reason = "solver_status";
    return;
  }
  a.raw = solver.solution->x[0];
}
Step Task::tick(Pose x, double elapsed, double age, bool fault) {
  Step a;
  if (!std::isfinite(x.x + x.y + x.h + elapsed + age)) {
    a.reason = "nonfinite";
    return a;
  }
  a.p = path.project(x, progress);
  progress = a.p.s;
  auto end = path.points.back();
  if (age > .20 || age < -.10)
    a.reason = "stale_odom";
  else if (!valid)
    a.reason = "invalid_model";
  else if (fabs(a.p.e) > lateral_limit_m)
    a.reason = "off_track";
  else if (elapsed > 1.5 * path.length() / motion.speed + 5)
    a.reason = "timeout";
  else if (path.length() - a.p.s <= .10 &&
           hypot(end.x - x.x, end.y - x.y) <= .10)
    a.reason = "goal";
  if (a.reason != "running")
    return a;
  using Clock = std::chrono::steady_clock;
  auto start = Clock::now();
  if (mode == "pid") {
    auto target = path.at(a.p.s + .30);
    a.raw =
        pid_step(&pid, wrap(atan2(target.y - x.y, target.x - x.x) - x.h), prev,
                 motion.period);
  } else {
    a.features[0] = a.p.e;
    a.features[1] = a.p.psi;
    a.features[2] = prev;
    double last = path.at(a.p.s).h;
    for (int i = 1; i <= N; i++) {
      double h = path.at(a.p.s + i * motion.distance).h;
      a.features[2 + i] = wrap(h - last);
      last = h;
    }
    if (mode == "mpc")
      optimize(a, prev, fault, motion);
    else
      a.raw = predict(&model, a.features.data());
  }
  if (!std::isfinite(a.raw))
    a.reason = "nonfinite_command";
  if (a.reason == "running") {
    a.speed = motion.speed;
    a.w = limit(a.raw, prev);
    a.delta = a.w - prev;
    prev = a.w;
  }
  a.us =
      std::chrono::duration<double, std::micro>(Clock::now() - start).count();
  return a;
}
Log::Log(const std::string &file, const std::string &name) : f(file), id(name) {
  if (!f)
    throw std::runtime_error("cannot write " + file);
  f << "case,version,t,stamp,age,x,y,yaw,s,length,ref_x,ref_y,ref_yaw,goal_"
       "dist,ey,epsi,v,raw,w,dw,us,status,iterations,reason\n"
    << std::setprecision(12);
}
void Log::write(double t, Pose x, const Step &a, const Path &path, double stamp,
                double age) {
  auto r = path.at(a.p.s), end = path.points.back();
  f << id << ",2," << t << ',' << stamp << ',' << age << ',' << x.x << ','
    << x.y << ',' << x.h << ',' << a.p.s << ',' << path.length() << ',' << r.x
    << ',' << r.y << ',' << r.h << ',' << hypot(x.x - end.x, x.y - end.y) << ','
    << a.p.e << ',' << a.p.psi << ',' << a.speed << ',' << a.raw << ',' << a.w
    << ',' << a.delta << ',' << a.us << ',' << a.status << ',' << a.iterations
    << ',' << a.reason << '\n';
  if (a.reason != "running")
    f.flush();
}
} // namespace track
