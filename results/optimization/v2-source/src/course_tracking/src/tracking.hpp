#pragma once
#include "control.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
namespace track {
constexpr int N = 40;
constexpr double dt = .05, v = .15, ds = v * dt;
inline double wrap(double a) { return std::remainder(a, 2 * M_PI); }
struct Pose {
  double x = 0, y = 0, h = 0;
};
struct Projection {
  double s = 0, e = 0, psi = 0;
};
struct Path {
  std::vector<Pose> points;
  std::vector<double> arc;
  Path(std::string route, double param, double amplitude, double offset,
       double yaw, Pose origin = {});
  double length() const { return arc.back(); }
  Pose at(double s) const;
  Projection project(Pose p) const;
};
struct Step {
  Projection p;
  double raw = 0, w = 0, speed = 0, us = 0, delta = 0;
  int iterations = 0, status = 0;
  std::string reason = "running";
  std::array<float, 43> features{};
};
struct Task {
  Path path;
  std::string mode;
  PID pid{2.2, .02, .12, 0, 0, 0, 0};
  Model model{};
  bool valid = true;
  double prev = 0;
  Task(Path path, std::string mode, std::string weights);
  Step tick(Pose x, double elapsed, double age = 0,
            bool inject_failure = false);
};
struct Log {
  std::ofstream f;
  Log(const std::string &file, const std::string &id);
  std::string id;
  void write(double t, Pose pose, const Step &a, const Path &path, double stamp,
             double age);
};
} // namespace track
