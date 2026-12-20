#include "tracking.hpp"
#include <csignal>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace track;
using namespace std::chrono_literals;
using Odom = nav_msgs::msg::Odometry;
using Curve = nav_msgs::msg::Path;
using Twist = geometry_msgs::msg::Twist;
using Wall = std::chrono::steady_clock;
static volatile std::sig_atomic_t stopping = 0;
static void interrupt(int) { stopping = 1; }

class Tracker : public rclcpp::Node {
  rclcpp::Publisher<Twist>::SharedPtr cmd;
  rclcpp::Publisher<Curve>::SharedPtr ref_pub, actual_pub;
  rclcpp::Subscription<Odom>::SharedPtr odom;
  rclcpp::TimerBase::SharedPtr timer, watchdog;
  Curve actual;
  std::unique_ptr<Task> task;
  std::unique_ptr<Log> log;
  std::string route, mode, weights, output;
  bool live = false;
  Pose pose;
  Motion motion;
  double param, amp, span, entry, exit_length, offset, angle, stamp = 0, start = 0;
  Wall::time_point last = Wall::now();
  int count = 0;
  bool received = false;
  std::string error;

  geometry_msgs::msg::PoseStamped point(Pose p) {
    geometry_msgs::msg::PoseStamped a;
    a.header.frame_id = "odom";
    a.header.stamp = now();
    a.pose.position.x = p.x;
    a.pose.position.y = p.y;
    a.pose.orientation.z = sin(p.h / 2);
    a.pose.orientation.w = cos(p.h / 2);
    return a;
  }
  void receive(const Odom &msg) {
    last = Wall::now();
    auto &p = msg.pose.pose;
    auto &q = p.orientation;
    stamp = rclcpp::Time(msg.header.stamp).seconds();
    double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(norm + p.position.x + p.position.y) ||
        fabs(norm - 1) > .01)
      error = "invalid_odom";
    if (msg.header.frame_id != "odom")
      error = "wrong_frame";
    pose = {
        p.position.x, p.position.y,
        atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
    received = true;
  }
  void update() {
    if (done)
      return;
    double t = now().seconds();
    if (!task) {
      if (error.empty() &&
          (!received || t == 0 || cmd->get_subscription_count() == 0))
        return;
      task = std::make_unique<Task>(
          Path(route, param, amp, offset, angle, error.empty() ? pose : Pose{},
               span, entry, exit_length),
          mode, weights, motion);
      start = t;
      Curve ref;
      ref.header.frame_id = "odom";
      ref.header.stamp = now();
      for (auto p : task->path.points)
        ref.poses.push_back(point(p));
      ref_pub->publish(ref);
      if (live) {
        // Hand the exact transformed reference to the demo, once per run.
        std::ofstream file(output + ".path");
        file << std::setprecision(12);
        for (const auto &p : task->path.points)
          file << p.x << ',' << p.y << '\n';
      }
    }
    if (count_publishers("/cmd_vel") > 1)
      error = "multiple_publishers";
    if (t < start)
      error = "clock_reset";
    Step a;
    if (error.empty())
      a = task->tick(pose, t - start, t - stamp);
    else
      a.reason = error;
    Twist u;
    u.linear.x = a.speed;
    u.angular.z = a.w;
    cmd->publish(u);
    log->write(t - start, pose, a, task->path, stamp, t - stamp);
    if (live)
      log->f.flush();
    if (received && error.empty()) {
      actual.poses.push_back(point(pose));
      actual.header = actual.poses.back().header;
      if (count++ % 4 == 0 || a.reason != "running")
        actual_pub->publish(actual);
    }
    if (a.reason != "running") {
      RCLCPP_INFO(get_logger(), "%s ended: %s (%.3f s)", mode.c_str(),
                  a.reason.c_str(), t - start);
      success = a.reason == "goal";
      done = true;
    }
  }

public:
  bool done = false, success = false;
  Tracker() : Node("tracker") {
    mode = declare_parameter("controller", "pid");
    route = declare_parameter("route", "line");
    motion = Motion(declare_parameter("speed", .15),
                    declare_parameter("frequency", 20.));
    offset = declare_parameter("offset", 0.);
    if (!(fabs(offset) <= max_initial_offset_m)) {
      RCLCPP_ERROR(get_logger(), "Initial offset must be within +/-%.2f m",
                   max_initial_offset_m);
      done = true;
    }
    angle = declare_parameter("yaw_deg", 0.) * M_PI / 180;
    weights = declare_parameter("weights", "");
    span = declare_parameter("span", 4.);
    entry = declare_parameter("entry", 1.);
    exit_length = declare_parameter("exit_length", 1.);
    amp = declare_parameter("amplitude", .30);
    double radius = declare_parameter("radius", 1.);
    double wavelength = declare_parameter("wavelength", 4.);
    param = route == "line" ? span : route == "sine" ? wavelength : radius;
    live = declare_parameter("live", false);
    output = declare_parameter("output", "run.csv");
    log = std::make_unique<Log>(output, declare_parameter("case_id", "single"));
    cmd = create_publisher<Twist>("/cmd_vel", 1);
    auto qos = rclcpp::QoS(1).transient_local();
    ref_pub = create_publisher<Curve>("/reference_path", qos);
    actual_pub = create_publisher<Curve>("/actual_path", qos);
    odom =
        create_subscription<Odom>("/odom", rclcpp::SensorDataQoS().keep_last(1),
                                  [this](const Odom &msg) { receive(msg); });
    timer = rclcpp::create_timer(this, get_clock(),
                                 rclcpp::Duration::from_seconds(motion.period),
                                 [this] { update(); });
    watchdog = create_wall_timer(100ms, [this] {
      if (stopping)
        error = "interrupted";
      else if (Wall::now() - last > (task ? 2s : 25s))
        error = "odom_watchdog";
      if (!error.empty())
        update();
    });
  }
  void stop() { cmd->publish(Twist{}); }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(),
               rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, interrupt);
  std::signal(SIGTERM, interrupt);
  auto node = std::make_shared<Tracker>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (!node->done && rclcpp::ok())
    executor.spin_once(100ms);
  for (int i = 0; i < 5 && rclcpp::ok(); i++) {
    node->stop();
    std::this_thread::sleep_for(40ms);
  }
  rclcpp::shutdown();
  return node->success ? 0 : 1;
}
