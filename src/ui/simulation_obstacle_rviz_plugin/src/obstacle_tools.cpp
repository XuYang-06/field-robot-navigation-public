#include "obstacle_tools.hpp"

#include <cmath>
#include <QColor>
#include <QPainter>
#include <QPixmap>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace simulation_obstacle_rviz_plugin
{
namespace
{
QIcon makeIcon(const QColor & color, const QString & symbol)
{
  QPixmap pixmap(32, 32);
  pixmap.fill(Qt::transparent);
  QPainter painter(&pixmap);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.setPen(Qt::NoPen);
  painter.setBrush(color);
  painter.drawRoundedRect(2, 2, 28, 28, 5, 5);
  painter.setPen(Qt::white);
  QFont font = painter.font();
  font.setPixelSize(23);
  font.setBold(true);
  painter.setFont(font);
  painter.drawText(pixmap.rect(), Qt::AlignCenter, symbol);
  painter.end();
  return QIcon(pixmap);
}
}  // namespace

ObstaclePointTool::ObstaclePointTool(
  const char * name, const char * topic, char shortcut, bool add)
: name_(name), topic_(topic), add_(add)
{
  shortcut_key_ = shortcut;
  setIcon(makeIcon(add ? QColor(235, 135, 40) : QColor(195, 65, 65), add ? "+" : "−"));
  setCursor(QCursor(Qt::CrossCursor));
}

void ObstaclePointTool::onInitialize()
{
  setName(QString::fromStdString(name_));
  node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
  publisher_ = node_->create_publisher<geometry_msgs::msg::PointStamped>(topic_, rclcpp::QoS(10));
}

void ObstaclePointTool::activate()
{
  setStatus(add_ ? "Click ground to add an obstacle; use Interact to drag or right-click it."
                : "Click near a simulation obstacle to remove it.");
}

int ObstaclePointTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  if (!event.leftUp()) {
    return 0;
  }
  if (context_->getFixedFrame() != "map") {
    setStatus("Obstacle tools require Fixed Frame = map.");
    return 0;
  }
  // Project onto the map XY plane instead of requiring a point-cloud hit. This
  // lets the operator place an obstacle in open ground as well as on the PCD.
  const auto hit = projection_.getViewportPointProjectionOnXYPlane(
    event.panel->getRenderWindow(), event.x, event.y);
  if (!hit.first || !std::isfinite(hit.second.x) || !std::isfinite(hit.second.y)) {
    setStatus("Ground projection unavailable; use a top-down view and click again.");
    return 0;
  }
  geometry_msgs::msg::PointStamped point;
  point.header.frame_id = "map";
  point.header.stamp = node_->now();
  point.point.x = hit.second.x;
  point.point.y = hit.second.y;
  point.point.z = 0.0;  // The simulator determines ground height at this XY.
  publisher_->publish(point);
  setStatus(add_ ? "Obstacle added. Interact: drag or right-click for motion controls."
                : "Remove-nearest request sent.");
  return Render | Finished;
}

AddObstacleTool::AddObstacleTool()
: ObstaclePointTool("Add Obstacle", "/simulation/obstacles/add", 'o', true) {}

RemoveObstacleTool::RemoveObstacleTool()
: ObstaclePointTool("Remove Obstacle", "/simulation/obstacles/remove", 'd', false) {}

ClearObstaclesTool::ClearObstaclesTool()
{
  setIcon(makeIcon(QColor(150, 65, 100), "×"));
}

void ClearObstaclesTool::onInitialize()
{
  setName("Clear Obstacles");
  const auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
  publisher_ = node->create_publisher<std_msgs::msg::Empty>(
    "/simulation/obstacles/clear", rclcpp::QoS(10));
}

void ClearObstaclesTool::activate()
{
  publisher_->publish(std_msgs::msg::Empty());
  setStatus("All simulation obstacles cleared.");
}

int ClearObstaclesTool::processMouseEvent(rviz_common::ViewportMouseEvent &)
{
  // RViz returns to Interact on the next viewport event, without another click.
  return Render | Finished;
}

}  // namespace simulation_obstacle_rviz_plugin

PLUGINLIB_EXPORT_CLASS(simulation_obstacle_rviz_plugin::AddObstacleTool, rviz_common::Tool)
PLUGINLIB_EXPORT_CLASS(simulation_obstacle_rviz_plugin::RemoveObstacleTool, rviz_common::Tool)
PLUGINLIB_EXPORT_CLASS(simulation_obstacle_rviz_plugin::ClearObstaclesTool, rviz_common::Tool)
