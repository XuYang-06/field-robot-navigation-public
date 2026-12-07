#pragma once

#include <Eigen/Core>

#include <limits>
#include <string>

namespace ndt_initial_localizer
{

struct RegistrationResult
{
  int candidate_id{-1};
  bool backend_converged{false};
  bool validation_passed{false};
  bool converged{false};
  Eigen::Matrix4f transformation{Eigen::Matrix4f::Identity()};

  double internal_fitness{std::numeric_limits<double>::infinity()};
  double external_rmse{std::numeric_limits<double>::infinity()};
  double trimmed_rmse{std::numeric_limits<double>::infinity()};
  double overlap_ratio{0.0};
  double target_coverage_ratio{0.0};
  double symmetric_overlap_ratio{0.0};
  double symmetric_rmse{std::numeric_limits<double>::infinity()};
  double correspondence_scale_ratio{0.0};
  std::string seed_backend{"unknown"};
  size_t local_target_points{0};

  // Candidate-specific map-consistent source core. The registration backend
  // only sees this core; full_source_overlap_ratio remains an independent
  // safety check against accepting a tiny, accidentally matching fragment.
  size_t full_source_points{0};
  size_t coarse_core_points{0};
  size_t matching_core_points{0};
  double coarse_core_ratio{0.0};
  double matching_core_ratio{0.0};
  double coarse_core_seed_rmse{std::numeric_limits<double>::infinity()};
  double matching_core_seed_rmse{std::numeric_limits<double>::infinity()};
  double full_source_overlap_ratio{0.0};

  int iterations{0};
  double execution_time_ms{0.0};

  size_t source_points{0};
  size_t roi_points{0};
  double xy_offset_from_initial{std::numeric_limits<double>::infinity()};
  double yaw_offset_from_initial_deg{std::numeric_limits<double>::infinity()};
  double z_offset{std::numeric_limits<double>::infinity()};
  double raw_z{0.0};
  double raw_roll_deg{0.0};
  double raw_pitch_deg{0.0};
  double raw_yaw_deg{0.0};
  double final_z{0.0};
  double final_roll_deg{0.0};
  double final_pitch_deg{0.0};
  double final_yaw_deg{0.0};
  bool ground_z_applied{false};
  size_t source_ground_points{0};
  size_t target_ground_points{0};
  size_t ground_correspondences{0};
  double source_ground_base_z{std::numeric_limits<double>::quiet_NaN()};
  double target_ground_base_z{std::numeric_limits<double>::quiet_NaN()};
  double ndt_z_before_ground{std::numeric_limits<double>::quiet_NaN()};
  double ground_z_adjustment{std::numeric_limits<double>::quiet_NaN()};
  double ground_z_residual_mad{std::numeric_limits<double>::infinity()};
  bool map_robot_ground_checked{false};
  bool map_robot_ground_supported{false};
  size_t map_robot_ground_nearby_points{0};
  size_t map_robot_ground_support_points{0};
  double map_robot_base_x{std::numeric_limits<double>::quiet_NaN()};
  double map_robot_base_y{std::numeric_limits<double>::quiet_NaN()};
  double map_robot_sensor_z{std::numeric_limits<double>::quiet_NaN()};
  double map_robot_ground_gap{std::numeric_limits<double>::quiet_NaN()};
  double map_robot_nearest_ground_gap{std::numeric_limits<double>::quiet_NaN()};
  double map_robot_ground_xy_spread{0.0};
  double non_ground_source_ratio{0.0};
  double non_ground_roi_ratio{0.0};
  double scale_diagnostic_ratio{1.0};
  double degeneracy_score{0.0};
  double selection_score{-std::numeric_limits<double>::infinity()};
  double grid_seed_score{-std::numeric_limits<double>::infinity()};
  double grid_forward_hit_ratio{0.0};
  double grid_reverse_hit_ratio{0.0};
  double grid_symmetric_hit_ratio{0.0};
  int consensus_support{1};
  double consensus_score{-std::numeric_limits<double>::infinity()};
  double yaw_search_offset_deg{0.0};

  std::string backend;
  std::string reject_reason;
  std::string degeneracy_reason;
};

}  // namespace ndt_initial_localizer
