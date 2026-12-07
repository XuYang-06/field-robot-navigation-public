#ifndef LOCAL_ROUTE_REPAIR__LOCAL_ROUTE_REPAIR_PLUGIN_HPP_
#define LOCAL_ROUTE_REPAIR__LOCAL_ROUTE_REPAIR_PLUGIN_HPP_

#include "local_route_repair/types.hpp"

namespace local_route_repair
{

class LocalRouteRepairPlugin
{
public:
  virtual ~LocalRouteRepairPlugin() = default;

  virtual std::uint32_t apiVersion() const noexcept = 0;
  virtual void configure(const RepairParameters & parameters) = 0;
  virtual void reset() = 0;
  virtual RepairResult repair(const RepairRequest & request) = 0;
};

}  // namespace local_route_repair

#endif  // LOCAL_ROUTE_REPAIR__LOCAL_ROUTE_REPAIR_PLUGIN_HPP_
