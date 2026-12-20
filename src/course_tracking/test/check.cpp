#include "tracking.hpp"
#include <iostream>

using namespace track;
#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition))                                                          \
      throw std::runtime_error(#condition);                                    \
  } while (0)
void stop(const Step &a, std::string reason) {
  CHECK(a.reason == reason && a.speed == 0 && a.w == 0);
}
int main(int argc, char **argv) try {
  CHECK(argc == 3);
  std::string name = argv[1], file = argv[2];
  Path line("line", 4, 0, 0, 0);
  if (name == "geometry") {
    CHECK(fabs(wrap(2 * M_PI - .01) + .01) < 1e-9);
    CHECK(fabs(line.at(4.3).x - 4.3) < 1e-9);
    CHECK(line.project({4.1, 0, 0}).s == line.length());
    Path right("turn", -.6, 0, 0, 0);
    CHECK(fabs(right.points.back().x - 1.6) < 1e-8);
    CHECK(fabs(right.points.back().y + 1.6) < 1e-8);
    Path u("uturn", .7, 0, 0, 0);
    CHECK(fabs(u.length() - (2 + .7 * M_PI)) < 1e-5);
    CHECK(fabs(u.points.back().x) < 1e-8 && fabs(u.points.back().y - 1.4) < 1e-8);
    // Both straight legs are only 0.8 m apart. A 0.5 m left offset
    // is nearer to the return leg but must still start on the first leg.
    for (double exit_len : {.3, 3.}) {
      Path narrow("uturn", .4, 0, .5, 0, {}, 4., .3, exit_len);
      Task driver(narrow, "pid", "");
      auto start = driver.tick({}, 0);
      CHECK(start.reason == "running" && start.p.s < .001);
      CHECK(fabs(start.p.e - .5) < 1e-8 && fabs(start.p.psi) < 1e-8);
      for (double s = .02; s < narrow.length() - .11; s += .02) {
        auto step = driver.tick(narrow.at(s), s / v);
        CHECK(step.reason == "running" && fabs(step.p.s - s) < .001);
      }
      stop(driver.tick(narrow.points.back(), narrow.length() / v), "goal");
    }
    Path bend("turn", .6, 0, 0, 0, {}, 4., .5, 1.3);
    CHECK(fabs(bend.points.back().x - 1.1) < 1e-8);
    CHECK(fabs(bend.points.back().y - 1.9) < 1e-8);
    Path waves("sine", 2., .2, 0, 0, {}, 6.);
    CHECK(fabs(hypot(waves.points.back().x, waves.points.back().y) - 6.) < 1e-8);
    for (auto route : {"turn", "uturn", "sine", "line"}) {
      Pose p = {2, 3, 3.13};
      Path test(route, route == std::string("turn") ? 1 : 4, .3, .15, -.17, p);
      auto a = test.project(p);
      CHECK(fabs(a.e - .15) < 1e-5 && fabs(a.psi + .17) < .001);
      CHECK(fabs(test.project(test.points.back()).s - test.length()) < 1e-8);
    }
  } else if (name == "pid") {
    Task a(line, "pid", ""), b(line, "pid", "");
    double w = a.tick({0, .15, 0}, 0).w;
    CHECK(w < 0 && fabs(w + b.tick({0, -.15, 0}, 0).w) < 1e-8);
    CHECK(a.pid.i == 0);
    PID pid{1., 1., 0., 0., 0., 0., 0};
    pid_step(&pid, .01, 0., .1);
    CHECK(fabs(pid.i - .001) < 1e-10);
    CHECK(limit(.9, .78) == .8 && limit(-1, -.79) == -.8);
    CHECK(a.tick({0, .15, 0}, dt).w >= w - .10000001);
  } else if (name == "mpc") {
    for (int sign : {1, -1}) {
      Task a(Path("turn", sign, 0, 0, 0), "mpc", "");
      CHECK(fabs(a.tick({}, 0).w) < 1e-8);
      auto b = a.tick({.96, 0, 0}, 1);
      CHECK(b.status == 1 && b.iterations > 0 && b.w * sign > 0);
      CHECK(fabs(b.w) <= .1);
    }
    Task a(line, "mpc", "");
    CHECK(fabs(a.tick({0, .4, .4}, 0).w + .1) < 1e-5);
    Task reset(line, "mpc", "");
    CHECK(fabs(reset.tick({}, 0).w) < 1e-7);
    for (auto motion : {Motion(.05, 30), Motion(.22, 10), Motion(.18, 25),
                        Motion()}) {
      Path bend("turn", 1., 0., 0., 0.);
      Task test(bend, "mpc", "", motion);
      auto step = test.tick(bend.at(1.3), 0.);
      CHECK(step.status == 1 && step.speed == motion.speed && step.w > 0);
      CHECK(fabs(step.features[3] - motion.distance) < 1e-6);
    }
  } else if (name == "fault") {
    Task a(line, "mpc", "");
    stop(a.tick({}, 0, .21), "stale_odom");
    stop(a.tick({}, 0, 0, true), "solver_error");
    stop(a.tick({NAN, 0, 0}, 0), "nonfinite");
    for (int sign : {-1, 1}) {
      bool rejected = false;
      try {
        Path invalid("line", 4, 0, sign * .501, 0);
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      CHECK(rejected);
    }
    for (auto mode : {"pid", "mpc", "bc"}) {
      for (int sign : {-1, 1}) {
        Task start(Path("line", 4, 0, sign * .50, 0), mode, file);
        CHECK(start.tick({}, 0).reason == "running");
        CHECK(start.tick({0, -sign * .10, 0}, dt).reason == "running");
        CHECK(start.tick({0, sign * .05, 0}, 2 * dt).reason == "running");
        stop(start.tick({0, sign * .101, 0}, 3 * dt), "off_track");
        Task edge(line, mode, file);
        for (double error : {.5, .500000006478, .55, .5999999, .60}) {
          auto step = edge.tick({0, sign * error, 0}, 0);
          CHECK(step.reason == "running" && step.speed == v);
          CHECK(step.p.e == sign * error);
        }
        stop(edge.tick({0, sign * .6000001, 0}, 0), "off_track");
      }
    }
    stop(a.tick({}, 46), "timeout");
    Task slow(line, "pid", "", Motion(.05, 10));
    CHECK(slow.tick({}, 46).speed == .05);
    stop(slow.tick({}, 126), "timeout");
    stop(Task(line, "bc", "missing").tick({}, 0), "invalid_model");
    stop(Task(line, "bc", __FILE__).tick({}, 0), "invalid_model");
  } else if (name == "goal") {
    Task a(line, "pid", "");
    CHECK(a.tick({3.95, .09, 0}, 20).speed > 0);
    stop(a.tick({3.98, .03, 0}, 20), "goal");
  } else if (name == "closed_loop") {
    for (auto mode : {"pid", "bc", "mpc"}) {
      Task a(Path("sine", 4, .30, .15, 0), mode, file);
      Pose x;
      for (int i = 0;; ++i) {
        auto b = a.tick(x, i * dt);
        if (b.reason != "running") {
          stop(b, "goal");
          break;
        }
        CHECK(fabs(b.w) <= .8 && fabs(b.delta) < .1000001);
        CHECK((b.status == 1) == (mode == std::string("mpc")));
        x.x += ds * cos(x.h);
        x.y += ds * sin(x.h);
        x.h += dt * b.w;
      }
    }
  } else
    return 2;
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
