// Development only. Compare controllers on non-test geometries with actuation
// lag.
#include "tracking.hpp"
#include <iostream>
using namespace track;
int main(int argc, char **argv) {
  if (argc != 3)
    return 2;
  std::string route;
  double p, amp, e, h;
  int delay;
  while (std::cin >> route >> p >> amp >> e >> h >> delay) {
    Task task(Path(route, p, amp, e, h), argv[1], argv[2]);
    Pose x;
    double error = 0, variation = 0, peak = 0;
    std::vector<double> actions(delay, 0.);
    for (int i = 0;; ++i) {
      auto a = task.tick(x, i * dt);
      error += a.p.e * a.p.e;
      peak = std::max(peak, std::abs(a.p.e));
      if (a.reason != "running") {
        std::cout << a.reason << ' ' << 1000 * sqrt(error / (i + 1)) << ' '
                  << variation / std::max(i, 1) << ' ' << 1000 * peak << '\n';
        break;
      }
      variation += std::abs(a.delta);
      actions.push_back(a.w);
      double half = .5 * dt * actions[i];
      double distance = ds * (fabs(half) < 1e-9 ? 1 : sin(half) / half);
      x.x += distance * cos(x.h + half);
      x.y += distance * sin(x.h + half);
      x.h = wrap(x.h + 2 * half);
    }
  }
}
