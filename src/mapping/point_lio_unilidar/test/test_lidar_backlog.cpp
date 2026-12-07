#include "lidar_backlog.hpp"

#include <cmath>
#include <deque>
#include <iostream>
#include <stdexcept>
#include <string>

void require(bool condition, const std::string &message)
{
    if (!condition) throw std::runtime_error(message);
}

int main()
{
    std::deque<int> clouds{0, 1, 2, 3};
    std::deque<double> times{0.0, 0.1, 0.2, 0.3};
    require(point_lio::trim_lidar_backlog(clouds, times, 0, true, false) == 0 &&
            clouds.size() == 4, "default must retain the legacy queue");
    require(point_lio::trim_lidar_backlog(clouds, times, 2, false, false) == 0 &&
            clouds.size() == 4, "initialization must retain all scans");
    require(point_lio::trim_lidar_backlog(clouds, times, 2, true, true) == 0 &&
            clouds.front() == 0, "a selected scan must survive an IMU wait");
    require(point_lio::trim_lidar_backlog(clouds, times, 2, true, false) == 2,
            "overload must discard the oldest two scans");
    require(clouds.front() == 2 && times.front() == 0.2 &&
            clouds.back() == 3 && times.back() == 0.3,
            "clouds must retain their original timestamps");
    require(point_lio::trim_lidar_backlog(clouds, times, 2, true, false) == 0,
            "the exact limit must not discard a scan");
    clouds.clear(); times.clear();
    require(point_lio::trim_lidar_backlog(clouds, times, 2, true, false) == 0,
            "an empty queue must remain empty");
    clouds.push_back(1);
    bool rejected_mismatch = false;
    try { point_lio::trim_lidar_backlog(clouds, times, 2, true, false); }
    catch (const std::logic_error &) { rejected_mismatch = true; }
    require(rejected_mismatch, "mismatched timestamps must fail explicitly");

    // Producer is 10 Hz and the consumer takes 300 ms. Under sustained overload,
    // retained scans stay recent, while an independent 200 Hz IMU stream covers
    // the entire interval between successive retained LiDAR measurements.
    clouds.clear(); times.clear();
    std::deque<double> imu_times;
    std::size_t discarded = 0, integrated_imus = 0;
    double last_imu_time = 0.0, integrated_velocity = 0.0;
    double retained_scan_time = 0.0;
    for (int frame = 1; frame <= 30; ++frame)
    {
        clouds.push_back(frame);
        times.push_back(frame * 0.1);
        for (int sample = 1; sample <= 20; ++sample)
            imu_times.push_back(((frame - 1) * 20 + sample) * 0.005);
        if (frame % 3 != 0) continue;
        discarded += point_lio::trim_lidar_backlog(clouds, times, 2, true, false);
        retained_scan_time = times.front();
        require(std::abs(frame * 0.1 - retained_scan_time - 0.1) < 1e-9,
                "overload must not accumulate seconds of LiDAR latency");
        clouds.pop_front(); times.pop_front();
        while (!imu_times.empty() && imu_times.front() <= retained_scan_time + 1e-9)
        {
            const double t = imu_times.front(); imu_times.pop_front();
            require(std::abs(t - last_imu_time - 0.005) < 1e-9,
                    "LiDAR skips must not create gaps in retained IMU history");
            integrated_velocity += 2.0 * (t - last_imu_time);
            last_imu_time = t;
            ++integrated_imus;
        }
    }
    require(discarded == 19 && clouds.size() == 1,
            "sustained overload must remain bounded");
    require(integrated_imus == 580 && imu_times.size() == 20,
            "all 200 Hz IMUs through the retained 2.9 s scan must be integrated");
    require(std::abs(integrated_velocity - 5.8) < 1e-9,
            "skipped LiDAR updates must preserve the full IMU integration interval");
    std::cout << "LiDAR backlog and IMU retention tests passed\n";
}
