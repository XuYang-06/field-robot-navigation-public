#ifndef FAR_PLANNER_H
#define FAR_PLANNER_H

#include <cstdint>
#include <nav_msgs/msg/path.hpp>

#include "utility.h"
#include "dynamic_graph.h"
#include "contour_detector.h"
#include "contour_graph.h"
#include "graph_planner.h"
#include "map_handler.h"
#include "planner_visualizer.h"
#include "scan_handler.h"
#include "graph_msger.h"
#include "snapshot_freshness.hpp"
#include "route_diagnostics.hpp"


struct FARMasterParams {
    FARMasterParams() = default;
    float robot_dim; 
    float vehicle_height;
    float voxel_dim;
    float sensor_range;
    float terrain_range;
    float local_planner_range;
    float main_run_freq;
    float viz_ratio;
    double odom_sensor_offset_x{0.0};
    double odom_sensor_offset_y{0.0};
    bool  is_multi_layer;
    bool  is_viewpoint_extend;
    bool  is_visual_opencv;
    bool  is_static_env;
    bool  is_pub_boundary;
    bool  is_debug_output;
    bool  is_attempt_autoswitch;
    bool  input_voxel_filter_enabled;
    // Complete known terrain snapshots only, never partial sensor observations.
    bool  terrain_snapshot_mode{false};
    bool  terrain_snapshot_health_contract{false};
    double terrain_snapshot_max_age{0.5};
    bool  terrain_snapshot_tolerate_unhealthy{false};
    double native_path_retain_margin{0.0};
    // >0: clearance for the leg starting at the robot (matches the controller).
    double native_path_first_leg_clearance{0.0};
    // First leg may preserve each obstacle's own initial clearance inside its band.
    bool  native_path_escape{false};
    bool native_path_project_contours{false};
    double native_path_clearance{0.0};
    double native_path_projection_max{0.0};
    // Optional equivalent-distance penalty on a repair search's first edge.
    double native_path_initial_turn_cost{0.0};
    double native_path_initial_turn_cost_cap{1.0};
    std::string world_frame;
};

class FARMaster
{
public:
    FARMaster();
    ~FARMaster() = default;
    
    void Init(); // ROS initialization
    rclcpp::Node::SharedPtr GetNodeHandle() { return nh_; }

private:
    rclcpp::Node::SharedPtr nh_;

    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_graph_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_command_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr update_command_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_local_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr waypoint_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr read_command_sub_, save_command_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr boundary_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr runtime_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr planning_time_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr traverse_time_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reach_goal_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planner_status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_obs_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr surround_free_debug_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr surround_obs_debug_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_grid_debug_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr new_PCL_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_height_pub_;


    rclcpp::TimerBase::SharedPtr planning_event_;
    rclcpp::TimerBase::SharedPtr main_event_;

    std_msgs::msg::Float32 runtimer_, plan_timer_;

    Point3D robot_pos_, robot_heading_, nav_heading_;

    bool is_reset_env_, is_stop_update_, is_init_completed_;

    geometry_msgs::msg::PointStamped goal_waypoint_stamped_;

    bool is_cloud_init_, is_scan_init_, is_odom_init_, is_planner_running_;
    bool is_graph_init_;
    bool has_pending_goal_ = false;
    std::size_t no_path_retry_count_ = 0U;
    std::int64_t active_goal_stamp_ns_ = 0;
    far_planner::SnapshotFreshness snapshot_freshness_;
    std::uint64_t snapshot_callback_count_{0}, snapshot_accepted_count_{0};
    double snapshot_callback_time_{0.0};
    std::int64_t snapshot_incoming_stamp_ns_{0};
    std::uint32_t snapshot_incoming_height_{0}, snapshot_incoming_points_{0};
    bool snapshot_last_accepted_{false};

    geometry_msgs::msg::PointStamped pending_goal_;

    PointCloudPtr native_path_obstacles_;
    PointKdTreePtr native_path_obstacle_tree_;
    bool native_path_obstacle_tree_ready_{false};
    bool native_path_obstacle_snapshot_ready_{false};
    std::string native_path_rejection_;
    std::string native_path_retention_rejection_, native_path_candidate_rejection_;
    std::string native_graph_rejection_;
    far_planner::NativeDecisionLogLimiter native_decision_log_limiter_;
    double native_graph_initial_turn_cost_{0.0};
    double native_path_minimum_clearance_{0.0};
    PointStack native_verified_vertices_;
    Point3D native_verified_first_leg_origin_;
    NodePtrStack native_verified_graph_;
    NavNodePtr native_verified_goal_;
    std::int64_t native_verified_goal_stamp_ns_{0};
    bool native_path_retained_corner_{false};
    std::size_t native_path_consumed_corners_{0};
    bool native_path_graph_repaired_{false};
    std::size_t native_graph_edge_checks_{0};
    double native_graph_search_ms_{0.0};

    PointCloudPtr new_vertices_ptr_;
    PointCloudPtr temp_obs_ptr_;
    PointCloudPtr temp_free_ptr_;
    PointCloudPtr temp_cloud_ptr_;
    PointCloudPtr scan_grid_ptr_;
    PointCloudPtr local_terrain_ptr_;
    PointCloudPtr terrain_height_ptr_;

    /* veiwpoint extension clouds */
    PointCloudPtr  viewpoint_around_ptr_;
    PointKdTreePtr kdtree_viewpoint_obs_cloud_;

    NavNodePtr odom_node_ptr_ = NULL;
    NavNodePtr nav_node_ptr_  = NULL;
    NodePtrStack new_nodes_;
    NodePtrStack nav_graph_;
    NodePtrStack near_nav_graph_;
    NodePtrStack clear_nodes_;

    CTNodeStack new_ctnodes_;
    std::vector<PointStack> realworld_contour_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    /* module objects */
    ContourDetector contour_detector_;
    DynamicGraph graph_manager_;
    DPVisualizer planner_viz_;
    GraphPlanner graph_planner_;
    ContourGraph contour_graph_;
    MapHandler map_handler_;
    ScanHandler scan_handler_;
    GraphMsger graph_msger_;

    /* ROS Params */
    FARMasterParams     master_params_;
    ContourDetectParams cdetect_params_;
    DynamicGraphParams  graph_params_;
    GraphPlannerParams  gp_params_;
    ContourGraphParams  cg_params_;
    MapHandlerParams    map_params_;
    ScanHandlerParams   scan_params_;
    GraphMsgerParams    msger_parmas_;

    void LoadROSParams();

    void ResetEnvironmentAndGraph();

    void LocalBoundaryHandler(const std::vector<PointPair>& local_boundary);

    void MainLoopCallBack();

    void PlanningCallBack();

    // Native controller interface. The visualization Marker is deliberately
    // kept separate; an empty Path explicitly revokes the previous route.
    bool PublishGlobalPath(NodePtrStack& global_path, const NavNodePtr& goal_ptr);
    bool FindClearanceGraphRoute(NodePtrStack& graph_path, PointStack& vertices,
                                 const NavNodePtr& goal_ptr);
    void ReportNativeRouteDecision(bool accepted);
    void ClearGlobalPath();
    void ClearNativePathCache();
    bool SnapshotInputFresh();
    void InvalidateTerrainSnapshot();
    void UpdateNativePathObstacles(const sensor_msgs::msg::PointCloud2::SharedPtr& snapshot);
    // >0 temporarily replaces native_path_clearance (retained-route hysteresis).
    double native_clearance_override_{-1.0};
    bool NativeSegmentHasClearance(const Point3D& from, const Point3D& to,
                                  double& minimum_clearance, std::string* failure = nullptr);
    
    void ProcessCloud(const sensor_msgs::msg::PointCloud2::SharedPtr pc, const PointCloudPtr cloudOut);

    
    Point3D ExtendViewpointOnObsCloud(const NavNodePtr& nav_node_ptr, const PointCloudPtr& obsCloudIn, float& free_dist);

    Point3D ProjectNavWaypoint(const NavNodePtr& nav_node_ptr, const NavNodePtr& last_point_ptr);

        // Callback Functions
    void OdomCallBack(const nav_msgs::msg::Odometry::SharedPtr msg);
    void TerrainCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr pc);
    void TerrainLocalCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr pc);

    // Rest of your callback functions...

    inline void ResetGraphCallBack(const std_msgs::msg::Empty::SharedPtr msg) {
        if (master_params_.terrain_snapshot_health_contract) {
            snapshot_freshness_.reset(nh_->now().nanoseconds());
            native_path_obstacle_snapshot_ready_ = false;
            native_path_obstacle_tree_ready_ = false;
            native_path_obstacles_->clear();
        }
        ClearGlobalPath();
        ClearNativePathCache();
        has_pending_goal_ = false;
        is_reset_env_ = true;
    }

    inline void JoyCommandCallBack(const sensor_msgs::msg::Joy::SharedPtr msg) {
        if (msg->buttons.size() > 4 && msg->buttons[4] > 0.5) {
            if (master_params_.terrain_snapshot_health_contract) {
                snapshot_freshness_.reset(nh_->now().nanoseconds());
                native_path_obstacle_snapshot_ready_ = false;
                native_path_obstacle_tree_ready_ = false;
                native_path_obstacles_->clear();
            }
            ClearGlobalPath();
            ClearNativePathCache();
            has_pending_goal_ = false;
            is_reset_env_ = true;
        }
    } 

    inline void UpdateCommandCallBack(const std_msgs::msg::Bool::SharedPtr msg) {
        if (is_stop_update_ && msg->data) {
            if (FARUtil::IsDebug) RCLCPP_WARN(nh_->get_logger(), "FARMaster: Resume visibility graph update.");
            is_stop_update_ = !msg->data;
        }
        if (!is_stop_update_ && !msg->data) {
            if (FARUtil::IsDebug) RCLCPP_WARN(nh_->get_logger(), "FARMaster: Stop visibility graph update.");
            is_stop_update_ = !msg->data;
            if (master_params_.terrain_snapshot_health_contract) InvalidateTerrainSnapshot();
        }   
    }

    inline void FakeTerminalInit() {
        std::cout<<std::endl;
        if (master_params_.is_static_env) {
            std::cout<<"\033[1;33m **************** STATIC ENV PLANNING **************** \033[0m\n"<<std::endl;
        } else {
            std::cout<< "\033[1;33m **************** DYNAMIC ENV PLANNING **************** \033[0m\n" << std::endl;
        }
        std::cout<<"\n"<<std::endl;
        if (!PreconditionCheck()) return;
        printf("\033[A"), printf("\033[A"), printf("\033[2K");
        if (is_graph_init_) {
            std::cout<< "\033[1;32m V-Graph Initialized \033[0m\n" << std::endl;
            std::cout<<std::endl<<std::endl;
        } else {
            std::cout<< "\033[1;31m V-Graph Resetting...\033[0m\n" << std::endl;
        }
    }

    inline void ReadFileCommand(const std_msgs::msg::String::SharedPtr msg) {
        if (!FARUtil::IsDebug) { // Terminal Output
            printf("\033[2J"), printf("\033[0;0H"); // cleanup screen
            FakeTerminalInit();
        }
    }

    inline void SaveFileCommand(const std_msgs::msg::String::SharedPtr msg) {
        if (!FARUtil::IsDebug) { // Terminal Output
            printf("\033[2J"), printf("\033[0;0H"); // cleanup screen
            FakeTerminalInit();
        }
    }

    void ScanCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr scan_pc);
    void WaypointCallBack(const geometry_msgs::msg::PointStamped::SharedPtr route_goal);

    void ExtractDynamicObsFromScan(const PointCloudPtr scanCloudIn, 
                                   const PointCloudPtr obsCloudIn,
                                   const PointCloudPtr freeCloudIn, 
                                   const PointCloudPtr dyObsCloudOut);

    /* define inline functions */
    inline bool PreconditionCheck() {
        if (is_cloud_init_ && is_odom_init_ && SnapshotInputFresh()) {
            return true;
        }
        return false;
    }
    inline void ClearTempMemory() {
        new_vertices_ptr_->clear();
        new_nodes_.clear();
        nav_graph_.clear();
        clear_nodes_.clear();
        new_ctnodes_.clear();
        near_nav_graph_.clear();
        realworld_contour_.clear();
    }

    inline void ResetInternalValues() {
        odom_node_ptr_ = NULL;
        is_planner_running_ = false;  
        is_graph_init_      = false; 
        ClearTempMemory();
    }
};

#endif
