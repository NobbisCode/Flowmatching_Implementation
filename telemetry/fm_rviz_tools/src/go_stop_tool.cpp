#include "go_stop_tool.hpp"

#include <chrono>

#include <QColor>
#include <QIcon>
#include <QPixmap>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/tool_manager.hpp>

namespace fm_rviz_tools
{

namespace
{
int64_t jetzt_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

QIcon farbe(const QColor & c)
{
  QPixmap p(16, 16);
  p.fill(c);
  return QIcon(p);
}
}  // namespace

GoStopTool::GoStopTool()
{
  shortcut_key_ = 'g';
}

GoStopTool::~GoStopTool() = default;

void GoStopTool::onInitialize()
{
  auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
  // wie das Dashboard: best effort, nur die neueste Nachricht
  auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
  sub_ = node->create_subscription<std_msgs::msg::Bool>(
    "/fm_enable", qos, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
      faehrt_ = m->data;
      zuletzt_ns_ = jetzt_ns();
    });
  pub_ = node->create_publisher<std_msgs::msg::Bool>("/fm_enable_request", rclcpp::QoS(5).reliable());
  // Anfangszustand nur setzen, nicht refreshTool() aufrufen: RViz trägt das Werkzeug erst nach onInitialize() in die
  // Werkzeugleiste ein, ein refreshTool() jetzt greift dort ins Leere (Absturz). Der Timer läuft erst danach.
  setName("Regler aus (kein Dashboard)");
  setIcon(farbe(QColor(150, 150, 150)));
  setDescription("Kein /fm_enable: telemetry/fm_dashboard.py läuft nicht. Der Regler steht.");
  angezeigt_ = static_cast<int>(Zustand::KeinDashboard);
  timer_ = new QTimer(this);
  connect(timer_, SIGNAL(timeout()), this, SLOT(zeigen()));
  timer_->start(100);
}

GoStopTool::Zustand GoStopTool::zustand() const
{
  if (jetzt_ns() - zuletzt_ns_ > 1000000000LL) {
    return Zustand::KeinDashboard;
  }
  return faehrt_ ? Zustand::Faehrt : Zustand::Steht;
}

void GoStopTool::zeigen()
{
  const Zustand z = zustand();
  if (static_cast<int>(z) == angezeigt_) {
    return;
  }
  // nur, wenn RViz das Werkzeug schon führt (sonst kein Eintrag in der Werkzeugleiste)
  auto * tm = context_->getToolManager();
  bool eingetragen = false;
  for (int i = 0; i < tm->numTools(); ++i) {
    eingetragen = eingetragen || tm->getTool(i) == this;
  }
  if (!eingetragen) {
    return;
  }
  angezeigt_ = static_cast<int>(z);
  switch (z) {
    case Zustand::Faehrt:
      setName("Regler an (STOP)");
      setIcon(farbe(QColor(25, 200, 50)));
      setDescription("Regler fährt. Klick (oder g) hält ihn an.");
      break;
    case Zustand::Steht:
      setName("Regler aus (GO)");
      setIcon(farbe(QColor(230, 25, 25)));
      setDescription("Regler steht. Klick (oder g) gibt ihn frei.");
      break;
    default:
      setName("Regler aus (kein Dashboard)");
      setIcon(farbe(QColor(150, 150, 150)));
      setDescription("Kein /fm_enable: telemetry/fm_dashboard.py läuft nicht. Der Regler steht.");
  }
  tm->refreshTool(this);
}

void GoStopTool::activate()
{
  // Wunsch: umschalten. Ohne Dashboard nur STOP senden (es kann sonst niemand freigeben).
  std_msgs::msg::Bool m;
  m.data = zustand() == Zustand::Steht;
  pub_->publish(m);
  // RViz setzt dieses Werkzeug gerade aktiv; danach gleich zurück zum Standardwerkzeug (Interact)
  QTimer::singleShot(0, this, SLOT(zurueck()));
}

void GoStopTool::zurueck()
{
  auto * tm = context_->getToolManager();
  tm->setCurrentTool(tm->getDefaultTool());
}

}  // namespace fm_rviz_tools

PLUGINLIB_EXPORT_CLASS(fm_rviz_tools::GoStopTool, rviz_common::Tool)
