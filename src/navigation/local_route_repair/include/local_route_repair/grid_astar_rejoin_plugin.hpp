#ifndef LOCAL_ROUTE_REPAIR__GRID_ASTAR_REJOIN_PLUGIN_HPP_
#define LOCAL_ROUTE_REPAIR__GRID_ASTAR_REJOIN_PLUGIN_HPP_

#include <cstdint>
#include <memory>

#include "local_route_repair/local_route_repair_plugin.hpp"

namespace local_route_repair
{

class GridAStarRejoinPlugin final : public LocalRouteRepairPlugin
{
public:
  GridAStarRejoinPlugin();
  ~GridAStarRejoinPlugin() override;

  std::uint32_t apiVersion() const noexcept override;
  void configure(const RepairParameters & parameters) override;
  void reset() override;
  RepairResult repair(const RepairRequest & request) override;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace local_route_repair

#endif  // LOCAL_ROUTE_REPAIR__GRID_ASTAR_REJOIN_PLUGIN_HPP_
