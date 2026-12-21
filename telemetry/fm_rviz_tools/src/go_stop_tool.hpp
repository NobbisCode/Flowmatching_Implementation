// GO/STOP für den FM-Regler als Knopf in der RViz-Werkzeugleiste.
// Ein Klick sendet den Wunsch auf /fm_enable_request (std_msgs/Bool); den Herzschlag auf /fm_enable sendet das
// Dashboard (telemetry/fm_dashboard.py). Angezeigt wird, was das Dashboard tatsächlich sendet:
//   rot  "Regler aus (GO)"   = Regler steht, Klick gibt frei
//   grün "Regler an (STOP)"  = Regler fährt, Klick hält an
//   grau "Regler aus (kein Dashboard)" = seit 1 s kein /fm_enable
// Danach schaltet RViz sofort zurück auf das Standardwerkzeug (Interact).
#pragma once

#include <atomic>
#include <memory>

#include <QObject>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <std_msgs/msg/bool.hpp>

namespace fm_rviz_tools
{

class GoStopTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  GoStopTool();
  ~GoStopTool() override;
  void onInitialize() override;
  void activate() override;
  void deactivate() override {}

private Q_SLOTS:
  void zeigen();      // Name und Farbe an den Zustand anpassen (Qt-Thread)
  void zurueck();     // Standardwerkzeug wieder aktivieren

private:
  enum class Zustand { KeinDashboard, Steht, Faehrt };
  Zustand zustand() const;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  std::atomic<bool> faehrt_{false};
  std::atomic<int64_t> zuletzt_ns_{0};     // steady clock, letzte /fm_enable
  QTimer * timer_ = nullptr;
  int angezeigt_ = -1;
};

}  // namespace fm_rviz_tools
