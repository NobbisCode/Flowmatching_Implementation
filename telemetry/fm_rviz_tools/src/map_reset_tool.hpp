// "Karte neu" für RViz: nach einer Rückfrage geht std_msgs/Empty auf /fm_map_reset_request.
// Das Dashboard (telemetry/fm_dashboard.py) hält daraufhin den Regler an (STOP) und löscht das Ziel, der FM-Node auf
// dem Roboter (collector/fm_pfade_node.py) ruft 0,5 s später /slam_toolbox/reset auf: die Karte beginnt neu an der
// jetzigen Position. Danach schaltet RViz zurück auf das Standardwerkzeug (Interact).
#pragma once

#include <QObject>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <std_msgs/msg/empty.hpp>

namespace fm_rviz_tools
{

class MapResetTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  MapResetTool();
  void onInitialize() override;
  void activate() override;
  void deactivate() override {}

private Q_SLOTS:
  void fragen();      // Rückfrage, dann senden, dann zurück zum Standardwerkzeug

private:
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_;
};

}  // namespace fm_rviz_tools
