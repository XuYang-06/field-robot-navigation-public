#include <iostream>
#include <QApplication>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/tool.hpp>

// Exercise the installed ament/pluginlib registration and construction, without
// opening a window or connecting to any simulation/robot DDS domain.
int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  pluginlib::ClassLoader<rviz_common::Tool> loader("rviz_common", "rviz_common::Tool");
  const char * names[] = {
    "simulation_obstacle_rviz_plugin/AddObstacle",
    "simulation_obstacle_rviz_plugin/RemoveObstacle",
    "simulation_obstacle_rviz_plugin/ClearObstacles"};
  for (const auto * name : names) {
    const auto instance = loader.createSharedInstance(name);
    if (instance->getIcon().isNull()) {
      std::cerr << "Missing toolbar icon: " << name << std::endl;
      return 1;
    }
    std::cout << "Loaded " << name << std::endl;
  }
  return 0;
}
