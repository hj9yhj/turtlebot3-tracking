#include "tracking.hpp"
#include <iostream>
#include <memory>

using namespace track;

// A process may handle multiple episodes sequentially, each with fresh
// controller state.
int main(int argc, char **argv) try {
  if (argc < 3)
    throw std::invalid_argument("sim MODE MODEL [samples.bin] < cases.txt");
  std::string mode = argv[1];
  // Preview the same tangent-frame path that the ROS node will publish.
  if (mode == "preview") {
    if (argc != 10)
      throw std::invalid_argument("sim preview ROUTE PARAM AMP OFFSET YAW SPAN ENTRY EXIT");
    Path path(argv[2], std::stod(argv[3]), std::stod(argv[4]),
              std::stod(argv[5]), std::stod(argv[6]), {}, std::stod(argv[7]),
              std::stod(argv[8]), std::stod(argv[9]));
    std::cout << std::setprecision(12) << path.length() << '\n';
    size_t stride = std::max<size_t>(1, path.points.size() / 500);
    for (size_t i = 0; i + 1 < path.points.size(); i += stride)
      std::cout << path.points[i].x << ' ' << path.points[i].y << '\n';
    auto end = path.points.back();
    std::cout << end.x << ' ' << end.y << '\n';
    return 0;
  }
  if (mode == "predict") {
    Model model;
    if (!load_model(&model, argv[2]))
      return 2;
    float x[43];
    while (std::cin.read(reinterpret_cast<char *>(x), sizeof x)) {
      float y = predict(&model, x);
      std::cout.write(reinterpret_cast<char *>(&y), sizeof y);
    }
    return 0;
  }
  std::ofstream samples;
  if (argc > 3) {
    if (mode != "mpc")
      throw std::invalid_argument("only MPC generates labels");
    samples.exceptions(std::ios::badbit | std::ios::failbit);
    samples.open(argv[3], std::ios::binary);
  }
  std::string id, route, file;
  double param, amp, e, h, kp, ki, kd;
  while (std::cin >> id) {
    if (!(std::cin >> route >> param >> amp >> e >> h >> kp >> ki >> kd >>
          std::quoted(file)))
      throw std::invalid_argument("malformed episode");
    Task task(Path(route, param, amp, e, h), mode, argv[2]);
    task.pid = {kp, ki, kd, 0, 0, 0, 0};
    std::unique_ptr<Log> log;
    if (file != "-")
      log = std::make_unique<Log>(file, id);
    Pose x;
    double sum = 0;
    for (int i = 0;; i++) {
      double t = i * dt;
      Step a = task.tick(x, t);
      if (log)
        log->write(t, x, a, task.path, t, 0);
      sum += a.p.e * a.p.e;
      if (a.reason != "running") {
        std::cout << id << "," << i << "," << a.reason << ","
                  << sqrt(sum / (i + 1)) << std::endl;
        break;
      }
      if (samples.is_open()) {
        float label = a.w;
        samples.write(reinterpret_cast<char *>(a.features.data()),
                      43 * sizeof(float));
        samples.write(reinterpret_cast<char *>(&label), sizeof label);
      }
      // Exact circular motion for a constant twist over one control period.
      double half = .5 * dt * a.w;
      double distance = ds * (fabs(half) < 1e-9 ? 1 : sin(half) / half);
      x.x += distance * cos(x.h + half);
      x.y += distance * sin(x.h + half);
      x.h = wrap(x.h + 2 * half);
    }
  }
  return std::cin.eof() ? 0 : 2;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
