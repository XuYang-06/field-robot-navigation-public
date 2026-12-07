#include <pluginlib/class_loader.hpp>
#include <pluginlib/exceptions.hpp>

#include <iostream>
#include <string>
#include <vector>

#include "local_route_repair/local_route_repair_plugin.hpp"

int main()
{
  try {
    pluginlib::ClassLoader<local_route_repair::LocalRouteRepairPlugin> loader(
      "local_route_repair", "local_route_repair::LocalRouteRepairPlugin");
    const std::vector<std::string> classes = loader.getDeclaredClasses();
    if (classes.empty()) {
      std::cerr << "no local_route_repair plugins were declared\n";
      return 1;
    }
    for (const auto & class_name : classes) {
      auto plugin = loader.createSharedInstance(class_name);
      local_route_repair::RepairParameters parameters;
      plugin->configure(parameters);
      std::cout << "plugin=" << class_name << " api_version=" << plugin->apiVersion() << " OK\n";
    }
  } catch (const pluginlib::PluginlibException & exception) {
    std::cerr << "plugin probe failed: " << exception.what() << "\n";
    return 1;
  } catch (const std::exception & exception) {
    std::cerr << "plugin initialization failed: " << exception.what() << "\n";
    return 1;
  }
  return 0;
}
