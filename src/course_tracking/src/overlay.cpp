// Gazebo Classic GUI only. ROS callbacks and OGRE updates share the render
// thread.
#include <QApplication>
#include <QKeyEvent>
#include <QTimer>
#include <gazebo/common/Events.hh>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/MainWindow.hh>
#include <gazebo/rendering/DynamicLines.hh>
#include <gazebo/rendering/LaserVisual.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gazebo {
using Curve = nav_msgs::msg::Path;

class PathOverlay final : public GUIPlugin {
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Subscription<Curve>::SharedPtr refSub, trackSub;
  Curve::ConstSharedPtr ref, track;
  rendering::DynamicLines *target = nullptr, *trail = nullptr;
  event::ConnectionPtr connection;

  static void draw(rendering::DynamicLines *&strip, rendering::VisualPtr world,
                   const Curve &curve, double width, double z,
                   const char *material) {
    const auto &points = curve.poses;
    if (curve.header.frame_id != "odom" || points.size() < 2)
      return;
    if (!strip) {
      strip = world->CreateDynamicLine(rendering::RENDERING_TRIANGLE_STRIP);
      strip->setMaterial(material);
      strip->setCastShadows(false);
    }
    strip->Clear();
    // Offset the two edges along the normal to the local tangent. Coordinates
    // already include the controller's initial offset and heading transform.
    for (size_t i = 0; i < points.size(); ++i) {
      const auto &p = points[i].pose.position;
      const auto &a = points[i ? i - 1 : i].pose.position;
      const auto &b = points[std::min(i + 1, points.size() - 1)].pose.position;
      double dx = b.x - a.x, dy = b.y - a.y;
      double len = std::hypot(dx, dy);
      if (len < 1e-9)
        continue;
      double s = .5 * width / len;
      strip->AddPoint(p.x - dy * s, p.y + dx * s, z);
      strip->AddPoint(p.x + dy * s, p.y - dx * s, z);
    }
    if (strip->GetPointCount() >= 4)
      strip->Update();
  }

  static void frameRoute(rendering::UserCameraPtr cam, const Curve &curve) {
    double x0 = 0, x1 = 0, y0 = 0, y1 = 0;
    for (auto &pose : curve.poses) {
      const auto &p = pose.pose.position;
      x0 = std::min(x0, p.x);
      x1 = std::max(x1, p.x);
      y0 = std::min(y0, p.y);
      y1 = std::max(y1, p.y);
    }
    double aspect =
        double(cam->ImageWidth()) / std::max(1u, cam->ImageHeight());
    double height = std::max(x1 - x0 + .85, (y1 - y0 + 1.1) * aspect) /
                    (2 * std::tan(cam->HFOV().Radian() / 2));
    cam->SetWorldPose({(x0 + x1) / 2, (y0 + y1) / 2 - .02 * height, height, 0,
                       M_PI_2 - .02, M_PI_2});
  }

  void render() {
    auto cam = gui::get_active_camera();
    if (!cam || !cam->GetScene())
      return;
    auto world = cam->GetScene()->WorldVisual();
    if (!world)
      return;
    executor->spin_some();
    if (ref) {
      frameRoute(cam, *ref);
      draw(target, world, *ref, .066, .005, "Gazebo/Orange");
      ref.reset();
    }
    if (track) {
      draw(trail, world, *track, .030, .009, "Gazebo/Turquoise");
      track.reset();
    }
    // Suppress only the GUI laser fan, leaving the simulated sensor active.
    auto scan = cam->GetScene()->GetVisual("burger::base_scan");
    if (scan)
      for (unsigned i = 0; i < scan->GetChildCount(); ++i) {
        auto child = scan->GetChild(i);
        if (dynamic_cast<rendering::LaserVisual *>(child.get()))
          child->SetVisible(false);
      }
  }

  // This filter is installed only inside a viewer opened by the demo.
  bool eventFilter(QObject *object, QEvent *event) override {
    if (event->type() == QEvent::KeyPress) {
      auto *key = static_cast<QKeyEvent *>(event);
      if (key->key() == Qt::Key_Q &&
          !(key->modifiers() & (Qt::ControlModifier | Qt::AltModifier |
                                Qt::MetaModifier))) {
        if (!key->isAutoRepeat())
          QTimer::singleShot(0, qApp, &QApplication::quit);
        return true;
      }
    }
    return GUIPlugin::eventFilter(object, event);
  }

public:
  void Load(sdf::ElementPtr) override {
    QString legend = "<b style='color:#ff972c'>━━ 目标路径</b>　"
                     "<b style='color:#22eeff'>━━ 实际轨迹</b>";
    const auto mode = qgetenv("TRACKING_DEMO_VIEW");
    if (mode == "PID" || mode == "MPC" || mode == "BC") {
      legend = "<b>" + QString::fromLatin1(mode) + "</b>　" + legend +
               "　<b>Q</b> 返回演示";
      qApp->installEventFilter(this);
      QTimer::singleShot(200, this, [] {
        if (auto *window = gui::get_main_window()) {
          window->showMaximized();
          window->raise();
          window->activateWindow();
        }
      });
    }
    auto *label = new QLabel(legend, this);
    label->setStyleSheet(
        "background-color:#172331; font-size:14px; padding:7px;");
    label->adjustSize();
    resize(label->size());
    move(12, 12);
    setAttribute(Qt::WA_TransparentForMouseEvents);
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    node = std::make_shared<rclcpp::Node>(
        "gazebo_paths", rclcpp::NodeOptions().context(context));
    rclcpp::ExecutorOptions opts;
    opts.context = context;
    executor =
        std::make_unique<rclcpp::executors::SingleThreadedExecutor>(opts);
    executor->add_node(node);
    auto qos = rclcpp::QoS(1).transient_local();
    refSub = node->create_subscription<Curve>(
        "/reference_path", qos, [this](Curve::ConstSharedPtr p) { ref = p; });
    trackSub = node->create_subscription<Curve>(
        "/actual_path", qos, [this](Curve::ConstSharedPtr p) { track = p; });
    connection = event::Events::ConnectPreRender([this] { render(); });
  }
};
GZ_REGISTER_GUI_PLUGIN(PathOverlay)
} // namespace gazebo
