#include "map_reset_tool.hpp"

#include <QColor>
#include <QIcon>
#include <QMessageBox>
#include <QPixmap>
#include <QTimer>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/tool_manager.hpp>

namespace fm_rviz_tools
{

MapResetTool::MapResetTool()
{
  shortcut_key_ = 'k';
}

void MapResetTool::onInitialize()
{
  setName("Karte neu");
  QPixmap p(16, 16);
  p.fill(QColor(166, 221, 255));
  setIcon(QIcon(p));
  setDescription("Karte löschen und an der jetzigen Position neu aufbauen (Regler STOP, Ziel gelöscht).");
  auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
  pub_ = node->create_publisher<std_msgs::msg::Empty>("/fm_map_reset_request", rclcpp::QoS(5).reliable());
}

void MapResetTool::activate()
{
  // Rückfrage erst nach dem Umschalten des Werkzeugs (nicht mitten in RViz' setCurrentTool)
  QTimer::singleShot(0, this, SLOT(fragen()));
}

void MapResetTool::fragen()
{
  const auto antwort = QMessageBox::question(
    nullptr, "Karte neu",
    "Karte löschen und an der jetzigen Position neu aufbauen?\n\n"
    "Der Regler wird angehalten (STOP) und das Ziel gelöscht.",
    QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (antwort == QMessageBox::Yes) {
    pub_->publish(std_msgs::msg::Empty());
  }
  auto * tm = context_->getToolManager();
  tm->setCurrentTool(tm->getDefaultTool());
}

}  // namespace fm_rviz_tools

PLUGINLIB_EXPORT_CLASS(fm_rviz_tools::MapResetTool, rviz_common::Tool)
