#include "tracking.hpp"
#include "osqp.h"
#include "workspace.h"
#include "cost.hpp"
#include <chrono>

namespace track {
// Path inputs are in the tangent frame. Place the requested initial robot at
// origin.
Path::Path(std::string route, double param, double amp, double offset,
           double yaw, Pose origin) {
  double L = 4, k = 0;
  if (route == "turn")
    L = 2 + fabs(param) * M_PI / 2;
  else if (route == "sine")
    k = 2 * M_PI / param;
  else if (route == "line")
    L = param;
  else
    throw std::invalid_argument("unknown route");
  if (!std::isfinite(param + amp + offset + yaw) || fabs(param) < .2 ||
      L <= 0 || L > 20)
    throw std::invalid_argument("bad path parameters");
  double start = atan(amp * k), a = origin.h - yaw - start, c = cos(a),
         s = sin(a);
  int count = ceil(L / .003);
  for (int i = 0; i <= count; i++) {
    double u = L * i / count, x = u, y = 0, h = 0;
    if (route == "turn" && u > 1) {
      double r = fabs(param), q = std::min((u - 1) / r, M_PI / 2);
      h = copysign(q, param);
      x = 1 + r * sin(q);
      y = param * (1 - cos(q)) + copysign(std::max(0., u - L + 1), param);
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
Projection Path::project(Pose p) const {
  double best = INFINITY, s = 0;
  for (size_t i = 1; i < arc.size(); ++i) {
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
Task::Task(Path p, std::string m, std::string weights)
    : path(std::move(p)), mode(m) {
  if (mode == "mpc")
    osqp_cold_start(&solver);
  else if (mode == "bc")
    valid = load_model(&model, weights.c_str());
  else if (mode != "pid")
    throw std::invalid_argument("unknown controller");
}
// Condensed QP: propagate the zero-input trajectory, accumulate B'Qx and D'R d.
// The generated solver owns one warm-start workspace per process.
static void optimize(Step &a, double prev, bool fault) {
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
  a.p = path.project(x);
  auto end = path.points.back();
  if (age > .20 || age < -.10)
    a.reason = "stale_odom";
  else if (!valid)
    a.reason = "invalid_model";
  else if (fabs(a.p.e) > .50)
    a.reason = "off_track";
  else if (elapsed > 1.5 * path.length() / v + 5)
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
        pid_step(&pid, wrap(atan2(target.y - x.y, target.x - x.x) - x.h), prev);
  } else {
    a.features[0] = a.p.e;
    a.features[1] = a.p.psi;
    a.features[2] = prev;
    double last = path.at(a.p.s).h;
    for (int i = 1; i <= N; i++) {
      double h = path.at(a.p.s + i * ds).h;
      a.features[2 + i] = wrap(h - last);
      last = h;
    }
    if (mode == "mpc")
      optimize(a, prev, fault);
    else
      a.raw = predict(&model, a.features.data());
  }
  if (!std::isfinite(a.raw))
    a.reason = "nonfinite_command";
  if (a.reason == "running") {
    a.speed = v;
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
