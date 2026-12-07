#ifndef SIMULATION_OBSTACLE_RVIZ_PLUGIN__OBSTACLE_TOOLS_HPP_
#define SIMULATION_OBSTACLE_RVIZ_PLUGIN__OBSTACLE_TOOLS_HPP_

#include <string>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/empty.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>

namespace simulation_obstacle_rviz_plugin
{

// These tools only emit simulator-specific messages. They do not publish robot
// goals, motion commands, or real obstacle-map updates.
class ObstaclePointTool : public rviz_common::Tool
{
public:
  ObstaclePointTool(const char * name, const char * topic, char shortcut, bool add);
  void onInitialize() override;
  void activate() override;
  void deactivate() override {}
  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;

private:
  std::string name_;
  std::string topic_;
  bool add_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr publisher_;
  rviz_rendering::ViewportProjectionFinder projection_;
};

class AddObstacleTool : public ObstaclePointTool
{
public:
  AddObstacleTool();
};

class RemoveObstacleTool : public ObstaclePointTool
{
public:
  RemoveObstacleTool();
};

class ClearObstaclesTool : public rviz_common::Tool
{
public:
  ClearObstaclesTool();
  void onInitialize() override;
  void activate() override;
  void deactivate() override {}
  int processMouseEvent(rviz_common::ViewportMouseEvent &) override;

private:
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr publisher_;
};

}  // namespace simulation_obstacle_rviz_plugin
#endif
