#pragma once

#include <cstddef>
#include <stdexcept>

namespace point_lio
{

// Call only between scans, after the estimator has processed its first scan.
// Deliberately accepts only LiDAR queues: the IMU history and the estimator's
// integration timestamps must survive skipped LiDAR updates unchanged.
template <typename CloudQueue, typename TimeQueue>
std::size_t trim_lidar_backlog(
    CloudQueue &clouds, TimeQueue &times, std::size_t max_pending,
    bool estimator_initialized, bool scan_selected)
{
    if (max_pending == 0 || !estimator_initialized || scan_selected)
        return 0;
    if (clouds.size() != times.size())
        throw std::logic_error("LiDAR cloud and timestamp queues are inconsistent");

    std::size_t dropped = 0;
    while (clouds.size() > max_pending)
    {
        clouds.pop_front();
        times.pop_front();
        ++dropped;
    }
    return dropped;
}

}  // namespace point_lio
