#include "far_planner/contour_graph.h"

#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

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

std::vector<std::weak_ptr<CTNode>> weakNodes() {
  return {ContourGraph::contour_graph_.begin(), ContourGraph::contour_graph_.end()};
}

void requireExpired(const std::vector<std::weak_ptr<CTNode>>& nodes) {
  for (const auto& node : nodes) require(node.expired(), "retired contour node remains alive");
}

void requireCurrentRings() {
  require(ContourGraph::contour_graph_.size() == 9, "unexpected contour vertex count");
  for (const auto& node : ContourGraph::contour_graph_) {
    require(node->poly_ptr != nullptr, "current polygon lost");
    if (node->poly_ptr->is_pillar) continue;
    require(node->front && node->back, "current ring was disconnected");
    require(node->front->back == node && node->back->front == node,
            "current ring topology changed");
  }
}
}  // namespace

int main() {
  try {
    auto odom = std::make_shared<NavNode>();
    odom->is_odom = true;
    odom->position = Point3D(0, 0, 0);
    ContourGraphParams parameters;
    parameters.kPillarPerimeter = .5f;
    ContourGraph graph;
    graph.Init(nullptr, parameters);
    const std::vector<std::vector<Point3D>> contours = {
        {{2, 2, 0}, {4, 2, 0}, {4, 4, 0}, {2, 4, 0}},
        {{6, 2, 0}, {8, 2, 0}, {8, 4, 0}, {6, 4, 0}},
        {{10, 2, 0}, {10.05f, 2, 0}, {10, 2.05f, 0}}};
    graph.UpdateContourGraph(odom, contours);
    requireCurrentRings();

    // Exercise production UpdateContourGraph, including polygon allocation,
    // ring construction and convexity analysis, for every generation.
    constexpr int generations = 5000;
    for (int iteration = 0; iteration < generations; ++iteration) {
      const auto old_nodes = weakNodes();
      const std::weak_ptr<Polygon> old_polygon = ContourGraph::contour_graph_.front()->poly_ptr;
      // Also exercise the optional strong connectivity ownership field.
      ContourGraph::contour_graph_[0]->connect_nodes.push_back(ContourGraph::contour_graph_[4]);
      ContourGraph::contour_graph_[4]->connect_nodes.push_back(ContourGraph::contour_graph_[0]);
      graph.UpdateContourGraph(odom, contours);
      requireExpired(old_nodes);
      require(old_polygon.expired(), "retired polygon remains alive");
      requireCurrentRings();
    }

    // FAR temporarily retains old CTNode data in NavNode::ctnode between its
    // update and rematch calls. Only that individual node/polygon may survive;
    // the retired neighbours must not be retained by a strong ring.
    auto nav = std::make_shared<NavNode>();
    nav->id = 42;
    nav->position = ContourGraph::contour_graph_.front()->position;
    nav->surf_dirs = ContourGraph::contour_graph_.front()->surf_dirs;
    nav->free_direct = ContourGraph::contour_graph_.front()->free_direct;
    ContourGraph::MatchCTNodeWithNavNode(ContourGraph::contour_graph_.front(), nav);
    const auto old_nodes = weakNodes();
    const std::weak_ptr<Polygon> old_polygon = nav->ctnode->poly_ptr;
    graph.UpdateContourGraph(odom, contours);
    require(!old_nodes.front().expired(), "externally retained CTNode disappeared");
    require(nav->ctnode->position == nav->position, "retained CTNode data changed");
    require(!nav->ctnode->front && !nav->ctnode->back && nav->ctnode->connect_nodes.empty(),
            "retained CTNode still owns old neighbours");
    for (std::size_t index = 1; index < old_nodes.size(); ++index)
      require(old_nodes[index].expired(), "external reference retained an old neighbour");
    require(!old_polygon.expired(), "retained CTNode lost its polygon");

    CTNodeStack new_vertices;
    graph.MatchContourWithNavGraph({nav}, {nav}, new_vertices);
    requireExpired(old_nodes);
    require(old_polygon.expired(), "rematch failed to release the old polygon");
    require(nav->is_contour_match && nav->ctnode != nullptr, "ordinary contour rematch failed");
    require(nav->ctnode->front && nav->ctnode->back, "rematched node lacks current neighbours");

    new_vertices.clear();
    nav->ctnode.reset();
    const auto before_reset = weakNodes();
    graph.ResetCurrentContour();
    requireExpired(before_reset);
    require(ContourGraph::contour_graph_.empty(), "reset left current contours");
    graph.ResetCurrentContour();  // Empty cleanup remains idempotent.
    std::cout << "{\"passed\":true,\"update_generations\":" << generations
              << ",\"expired_nodes\":" << generations * 9
              << ",\"external_reference_and_rematch\":true,\"reset_release\":true}\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Contour lifetime regression: " << error.what() << '\n';
    return 1;
  }
}
