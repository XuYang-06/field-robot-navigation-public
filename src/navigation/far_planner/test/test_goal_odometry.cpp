#include "far_planner/graph_planner.h"
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>

// The production executable owns these static definitions in far_planner.cpp.
// This fixture links the actual contour and utility implementations without
// constructing FARMaster, a ROS context, publishers, or DDS participants.
PointCloudPtr FARUtil::surround_obs_cloud_, FARUtil::surround_free_cloud_;
PointCloudPtr FARUtil::stack_new_cloud_, FARUtil::cur_new_cloud_;
PointCloudPtr FARUtil::cur_dyobs_cloud_, FARUtil::stack_dyobs_cloud_;
PointCloudPtr FARUtil::cur_scan_cloud_, FARUtil::local_terrain_obs_, FARUtil::local_terrain_free_;
PointKdTreePtr FARUtil::kdtree_new_cloud_, FARUtil::kdtree_filter_cloud_;
const float FARUtil::kEpsilon = 1e-7f;
const float FARUtil::kINF = std::numeric_limits<float>::max();
std::string FARUtil::worldFrameId = "map";
float FARUtil::kAngleNoise = .1f;
Point3D FARUtil::robot_pos(0, 0, 0), FARUtil::odom_pos(0, 0, 0);
Point3D FARUtil::map_origin(0, 0, 0), FARUtil::free_odom_p(0, 0, 0);
float FARUtil::robot_dim = .5f, FARUtil::vehicle_height = .5f;
float FARUtil::kLeafSize = .1f, FARUtil::kHeightVoxel = .1f, FARUtil::kNavClearDist = .25f;
float FARUtil::kCellLength = 1.f, FARUtil::kCellHeight = 1.f;
float FARUtil::kNewPIThred = .5f, FARUtil::kSensorRange = 20.f;
float FARUtil::kMarginDist = 2.f, FARUtil::kMarginHeight = 1.f;
float FARUtil::kTerrainRange = 20.f, FARUtil::kLocalPlanRange = 10.f;
float FARUtil::kFreeZ = .1f, FARUtil::kVizRatio = 1.f;
double FARUtil::systemStartTime = 0.;
float FARUtil::kObsDecayTime = 1.f, FARUtil::kNewDecayTime = 1.f;
float FARUtil::kNearDist = 1.f, FARUtil::kMatchDist = .5f, FARUtil::kProjectDist = .25f;
int FARUtil::kDyObsThred = 1, FARUtil::KNewPointC = 1, FARUtil::kObsInflate = 1;
float FARUtil::kTolerZ = 1.f, FARUtil::kAcceptAlign = .5f;
bool FARUtil::IsStaticEnv = false, FARUtil::IsDebug = false, FARUtil::IsMultiLayer = false;
TimeMeasure FARUtil::Timer;

CTNodeStack ContourGraph::polys_ctnodes_, ContourGraph::contour_graph_;
PolygonStack ContourGraph::contour_polygons_;
std::vector<PointPair> ContourGraph::global_contour_, ContourGraph::unmatched_contour_;
std::vector<PointPair> ContourGraph::inactive_contour_, ContourGraph::boundary_contour_;
std::vector<PointPair> ContourGraph::local_boundary_;
std::unordered_set<NavEdge, navedge_hash> ContourGraph::global_contour_set_;
std::unordered_set<NavEdge, navedge_hash> ContourGraph::boundary_contour_set_;

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

int main(int argc, char** argv) {
  // No sensor, chassis transport, or command publisher is constructed.
  setenv("ROS_DOMAIN_ID", "225", 1);
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  setenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp", 1);
  unsetenv("FASTRTPS_DEFAULT_PROFILES_FILE");
  unsetenv("FASTDDS_DEFAULT_PROFILES_FILE");
  unsetenv("CYCLONEDDS_URI");
  try {
    rclcpp::init(argc, argv);
    {
      auto node = std::make_shared<rclcpp::Node>("far_first_goal_odometry_regression");
      auto goal = std::make_shared<NavNode>();
      goal->position = Point3D(0.f, 0.f, .5f);
      auto odom = std::make_shared<NavNode>();
      odom->is_odom = true;
      odom->position = Point3D(-1.f, 0.f, .5f);
      GraphPlanner planner;
      require(!planner.ReEvaluateGoalPosition(goal, odom, true),
              "uninitialized terrain grid accepted goal evaluation");
      GraphPlannerParams parameters;
      parameters.converge_dist = .2f;
      parameters.adjust_radius = .5f;
      parameters.momentum_dist = .3f;
      parameters.is_autoswitch = false;
      parameters.free_thred = 3;
      parameters.votes_size = 3;
      parameters.momentum_thred = 3;
      planner.Init(node, parameters);
      planner.ResetPlannerInternalValues();
      require(!planner.ReEvaluateGoalPosition(nullptr, odom, true), "missing goal accepted");
      require(!planner.ReEvaluateGoalPosition(goal, nullptr, true), "missing odometry accepted");
      // No UpdateGraphTraverability/idle planning tick has ever run. This is
      // the production ordering that previously dereferenced a null odometry
      // pointer on an early first goal.
      require(planner.ReEvaluateGoalPosition(goal, odom, true), "first goal evaluation failed");
      require((goal->position - Point3D(0.f, 0.f, .5f)).norm() < 1e-6f,
              "clear supported goal unexpectedly moved");
      require(!planner.ReEvaluateGoalPosition(goal, nullptr, true),
              "cached odometry silently replaced a missing current sample");
      planner.ResetPlannerInternalValues();
      odom = std::make_shared<NavNode>();
      odom->is_odom = true;
      odom->position = Point3D(0.f, -1.f, .5f);
      require(planner.ReEvaluateGoalPosition(goal, odom, true), "first goal after reset failed");
    }
    rclcpp::shutdown();
    std::cout << "PASS: first goal before traversability, missing inputs and reset recovery; private domain 225\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
