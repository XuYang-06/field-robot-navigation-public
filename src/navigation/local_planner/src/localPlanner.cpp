#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <chrono>
#include <limits>
#include <iostream>
#include <sstream>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/clock.hpp"
#include "builtin_interfaces/msg/time.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/path.hpp>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <sensor_msgs/msg/imu.h>

#include "tf2/transform_datatypes.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "rmw/types.h"
#include "rmw/qos_profiles.h"

using namespace std;

const double PI = 3.1415926;

#define PLOTPATHSET 1

string pathFolder;
double vehicleLength = 0.6;
double vehicleWidth = 0.6;
double sensorOffsetX = 0;
double sensorOffsetY = 0;
bool twoWayDrive = true;
double laserVoxelSize = 0.05;
double terrainVoxelSize = 0.2;
bool useTerrainAnalysis = false;
// terrainAnalysis 会丢弃地面样本不足的稀疏单元。实机直接使用 MID360 的机身
// 坐标点云作为近场安全层，避免全局注册延迟或航向变换影响即时碰撞判断。
bool useRawScanSafetyLayer = true;
string rawSafetyCloudTopic = "/utlidar/transformed_cloud";
double rawSafetyMinRange = 0.25;
double rawSafetyMinRelZ = -0.42;
double rawSafetyMaxRelZ = 0.25;
double rawSafetyTimeout = 0.5;
double rawSafetyObstacleHeight = 1.5;
// MID-360 偶发的多径/低置信度孤立回波会悬在空中。原始安全层此前把每个
// 单点都直接标成硬障碍，因此一个鬼影就可能封死多条候选路径。先要求点在
// 小邻域内具有空间支持，再进行体素化；细杆和桌腿通常仍有成簇回波。
double rawSafetyOutlierRadius = 0.12;
int rawSafetyMinNeighbors = 2;
bool checkObstacle = true;
bool checkRotObstacle = false;
double adjacentRange = 3.5;
double obstacleHeightThre = 0.2;
double groundHeightThre = 0.1;
double costHeightThre = 0.1;
double costScore = 0.02;
bool useCost = false;
const int laserCloudStackNum = 1;
int laserCloudCount = 0;
int pointPerPathThre = 2;
double minRelZ = -0.5;
double maxRelZ = 0.25;
double maxSpeed = 1.0;
double dirWeight = 0.02;
double dirThre = 90.0;
bool dirToVehicle = false;
// 左右绕障代价接近时，优先沿用上一帧的全局行驶方向，避免在对称障碍前抖动。
// 只有分数达到本帧最优分数的该比例，候选方向才允许参与连续性选择。
double pathHysteresisScoreRatio = 0.55;
// 滞回候选相对本帧最优路径最多允许增加的目标方向误差。防止阶段航点转到侧后方
// 后，规划器仍因上一帧连续性而长期保持旧的直行方向。
double pathHysteresisGoalErrorAllowance = 30.0;
bool selectedPathDirectionInited = false;
float selectedPathGlobalDirection = 0;
// 真机融合模式不再只用单个 /way_point 决定局部方向。完整活动路线包含局部
// A* 已选择的绕障侧，沿该线取近场方向可避免轨迹库重新改选另一侧。
bool useActivePathDirection = true;
string activePathTopic = "/active_tracking_path";
double activePathLookahead = 0.8;
double activePathTimeout = 0.5;
nav_msgs::msg::Path activeTrackingPath;
double lastActivePathTime = -1.0;
double pathScale = 1.0;
double minPathScale = 0.75;
double pathScaleStep = 0.25;
bool pathScaleBySpeed = true;
double minPathRange = 1.0;
double pathRangeStep = 0.5;
bool pathRangeBySpeed = true;
bool pathCropByGoal = true;
bool autonomyMode = false;
double autonomySpeed = 1.0;
double joyToSpeedDelay = 2.0;
double joyToCheckObstacleDelay = 5.0;
double goalCloseDis = 1.0;
double goalClearRange = 0.5;
double goalX = 0;
double goalY = 0;
// 自主模式启动后必须先收到规划器验证过的 /way_point。否则旧实现会把参数默认值
// (0, 0) 当成真实目标，并在全局规划尚未完成时提前发布运动路径。
bool goalReceived = false;

float joySpeed = 0;
float joySpeedRaw = 0;
float joyDir = 0;

const int pathNum = 343;
const int groupNum = 7;
float gridVoxelSize = 0.02;
float searchRadius = 0.55;
float gridVoxelOffsetX = 3.2;
float gridVoxelOffsetY = 4.5;
const int gridVoxelNumX = 161;
const int gridVoxelNumY = 451;
const int gridVoxelNum = gridVoxelNumX * gridVoxelNumY;

pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudStack[laserCloudStackNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr boundaryCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr addedObstacles(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZ>::Ptr startPaths[groupNum];
#if PLOTPATHSET == 1
pcl::PointCloud<pcl::PointXYZI>::Ptr paths[pathNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr freePaths(new pcl::PointCloud<pcl::PointXYZI>());
#endif

int pathList[pathNum] = {0};
float endDirPathList[pathNum] = {0};
int clearPathList[36 * pathNum] = {0};
float pathPenaltyList[36 * pathNum] = {0};
float clearPathPerGroupScore[36 * groupNum] = {0};
std::vector<int> correspondences[gridVoxelNum];

bool newLaserCloud = false;
bool newTerrainCloud = false;
double lastLaserCloudTime = -1.0;
int rawSafetyInputPointCount = 0;
int rawSafetySupportedPointCount = 0;

double odomTime = 0;
double joyTime = 0;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

pcl::VoxelGrid<pcl::PointXYZI> laserDwzFilter, terrainDwzFilter;
rclcpp::Node::SharedPtr nh;

void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom)
{
  odomTime = rclcpp::Time(odom->header.stamp).seconds();
  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geoQuat = odom->pose.pose.orientation;
  tf2::Matrix3x3(tf2::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w)).getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x - cos(yaw) * sensorOffsetX + sin(yaw) * sensorOffsetY;
  vehicleY = odom->pose.pose.position.y - sin(yaw) * sensorOffsetX - cos(yaw) * sensorOffsetY;
  vehicleZ = odom->pose.pose.position.z;
}

void laserCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr laserCloud2)
{
  // 未启用地形分析时保持上游原生模式：registered_scan 是 map 坐标点云，随后
  // 在主循环中根据 state_estimation 转换到 vehicle 坐标。
  if (!useTerrainAnalysis) {
    laserCloud->clear();
    pcl::fromROSMsg(*laserCloud2, *laserCloud);

    pcl::PointXYZI point;
    laserCloudCrop->clear();
    int laserCloudSize = laserCloud->points.size();
    for (int i = 0; i < laserCloudSize; i++) {
      point = laserCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        laserCloudCrop->push_back(point);
      }
    }

    laserCloudDwz->clear();
    laserDwzFilter.setInputCloud(laserCloudCrop);
    laserDwzFilter.filter(*laserCloudDwz);

    newLaserCloud = true;
  }
}

void rawSafetyCloudHandler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr rawSafetyCloud2)
{
  if (!useTerrainAnalysis || !useRawScanSafetyLayer) {
    return;
  }

  // 该话题是以 MID360 为原点、+X 指向狗头的 body 点云。局部候选轨迹以机身
  // 中心为原点，因此补上雷达相对机身中心的水平外参。这里不经过 map 和 NDT
  // 航向，可让当前帧的物理前方障碍直接进入当前帧碰撞检查。
  laserCloud->clear();
  pcl::fromROSMsg(*rawSafetyCloud2, *laserCloud);

  pcl::PointXYZI point;
  laserCloudCrop->clear();
  const int laserCloudSize = laserCloud->points.size();
  for (int i = 0; i < laserCloudSize; i++) {
    point = laserCloud->points[i];
    point.x += sensorOffsetX;
    point.y += sensorOffsetY;

    const float dis = sqrt(point.x * point.x + point.y * point.y);
    const bool inRawSafetyBand =
      dis >= rawSafetyMinRange && point.z > rawSafetyMinRelZ &&
      point.z < rawSafetyMaxRelZ;
    if (dis < adjacentRange && inRawSafetyBand) {
      // MID360 intensity 是反射率而不是障碍高度；强制设置硬障碍高度标签。
      point.intensity = rawSafetyObstacleHeight;
      laserCloudCrop->push_back(point);
    }
  }

  rawSafetyInputPointCount = static_cast<int>(laserCloudCrop->size());

  if (rawSafetyOutlierRadius > 0.0 && rawSafetyMinNeighbors > 0 &&
    !laserCloudCrop->empty())
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr supportedCloud(
      new pcl::PointCloud<pcl::PointXYZI>());
    pcl::RadiusOutlierRemoval<pcl::PointXYZI> outlierFilter;
    outlierFilter.setInputCloud(laserCloudCrop);
    outlierFilter.setRadiusSearch(rawSafetyOutlierRadius);
    outlierFilter.setMinNeighborsInRadius(rawSafetyMinNeighbors);
    outlierFilter.filter(*supportedCloud);
    *laserCloudCrop = *supportedCloud;
  }
  rawSafetySupportedPointCount = static_cast<int>(laserCloudCrop->size());

  laserCloudDwz->clear();
  laserDwzFilter.setInputCloud(laserCloudCrop);
  laserDwzFilter.filter(*laserCloudDwz);

  lastLaserCloudTime = nh->now().seconds();
  newLaserCloud = true;
}

void terrainCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr terrainCloud2)
{
  if (useTerrainAnalysis) {
    terrainCloud->clear();
    pcl::fromROSMsg(*terrainCloud2, *terrainCloud);

    pcl::PointXYZI point;
    terrainCloudCrop->clear();
    int terrainCloudSize = terrainCloud->points.size();
    for (int i = 0; i < terrainCloudSize; i++) {
      point = terrainCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange && (point.intensity > obstacleHeightThre || useCost)) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        terrainCloudCrop->push_back(point);
      }
    }

    terrainCloudDwz->clear();
    terrainDwzFilter.setInputCloud(terrainCloudCrop);
    terrainDwzFilter.filter(*terrainCloudDwz);

    newTerrainCloud = true;
  }
}

void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy)
{
  joyTime = nh->now().seconds();
  joySpeedRaw = sqrt(joy->axes[3] * joy->axes[3] + joy->axes[4] * joy->axes[4]);
  joySpeed = joySpeedRaw;
  if (joySpeed > 1.0) joySpeed = 1.0;
  if (joy->axes[4] == 0) joySpeed = 0;

  if (joySpeed > 0) {
    joyDir = atan2(joy->axes[3], joy->axes[4]) * 180 / PI;
    if (joy->axes[4] < 0) joyDir *= -1;
  }

  if (joy->axes[4] < 0 && !twoWayDrive) joySpeed = 0;

  if (joy->axes[2] > -0.1) {
    autonomyMode = false;
  } else {
    autonomyMode = true;
  }

  if (joy->axes[5] > -0.1) {
    checkObstacle = true;
  } else {
    checkObstacle = false;
  }
}

void goalHandler(const geometry_msgs::msg::PointStamped::ConstSharedPtr goal)
{
  goalX = goal->point.x;
  goalY = goal->point.y;
  goalReceived = true;

  // 启动时自主速度保持为零；只有有效航点到达后才恢复配置速度。
  if (autonomyMode && maxSpeed > 0) {
    joySpeed = autonomySpeed / maxSpeed;
    if (joySpeed < 0) joySpeed = 0;
    else if (joySpeed > 1.0) joySpeed = 1.0;
  }
}

void activePathHandler(const nav_msgs::msg::Path::ConstSharedPtr activePath)
{
  activeTrackingPath = *activePath;
  lastActivePathTime = nh->now().seconds();
}

bool activePathReferenceDirection(float & directionDeg)
{
  if (!useActivePathDirection || activeTrackingPath.poses.size() < 2U ||
      activePathLookahead <= 0) {
    return false;
  }
  if (!activeTrackingPath.header.frame_id.empty() &&
      activeTrackingPath.header.frame_id != "map") {
    return false;
  }

  // 先把机器狗投影到完整活动路线，而不是默认从 poses[0] 开始。全局适配器会
  // 随进度裁剪路线，局部修复也会周期更新；投影可避免首点落在机身后方时误导转向。
  size_t nearestSegment = 0U;
  double nearestRatio = 0.0;
  double minimumSquaredDistance = std::numeric_limits<double>::infinity();
  for (size_t index = 0U; index + 1U < activeTrackingPath.poses.size(); ++index) {
    const auto & first = activeTrackingPath.poses[index].pose.position;
    const auto & second = activeTrackingPath.poses[index + 1U].pose.position;
    const double segmentX = second.x - first.x;
    const double segmentY = second.y - first.y;
    const double squaredLength = segmentX * segmentX + segmentY * segmentY;
    double ratio = 0.0;
    if (squaredLength > 1.0e-8) {
      ratio = ((vehicleX - first.x) * segmentX +
        (vehicleY - first.y) * segmentY) / squaredLength;
      if (ratio < 0.0) ratio = 0.0;
      else if (ratio > 1.0) ratio = 1.0;
    }
    const double projectedX = first.x + ratio * segmentX;
    const double projectedY = first.y + ratio * segmentY;
    const double squaredDistance =
      (vehicleX - projectedX) * (vehicleX - projectedX) +
      (vehicleY - projectedY) * (vehicleY - projectedY);
    if (squaredDistance < minimumSquaredDistance) {
      minimumSquaredDistance = squaredDistance;
      nearestSegment = index;
      nearestRatio = ratio;
    }
  }

  const auto & segmentStart = activeTrackingPath.poses[nearestSegment].pose.position;
  const auto & segmentEnd = activeTrackingPath.poses[nearestSegment + 1U].pose.position;
  double currentX = segmentStart.x + nearestRatio * (segmentEnd.x - segmentStart.x);
  double currentY = segmentStart.y + nearestRatio * (segmentEnd.y - segmentStart.y);
  double remaining = activePathLookahead;
  double targetX = currentX;
  double targetY = currentY;

  for (size_t index = nearestSegment + 1U;
    index < activeTrackingPath.poses.size(); ++index)
  {
    const auto & next = activeTrackingPath.poses[index].pose.position;
    const double segmentLength = hypot(next.x - currentX, next.y - currentY);
    if (segmentLength > 1.0e-6 && segmentLength >= remaining) {
      const double ratio = remaining / segmentLength;
      targetX = currentX + ratio * (next.x - currentX);
      targetY = currentY + ratio * (next.y - currentY);
      remaining = 0.0;
      break;
    }
    if (segmentLength > 1.0e-6) remaining -= segmentLength;
    currentX = next.x;
    currentY = next.y;
    targetX = currentX;
    targetY = currentY;
  }

  const double relativeX =
    (targetX - vehicleX) * cos(vehicleYaw) + (targetY - vehicleY) * sin(vehicleYaw);
  const double relativeY =
    -(targetX - vehicleX) * sin(vehicleYaw) + (targetY - vehicleY) * cos(vehicleYaw);
  if (hypot(relativeX, relativeY) < 0.05) {
    return false;
  }
  directionDeg = atan2(relativeY, relativeX) * 180.0 / PI;
  return std::isfinite(directionDeg);
}

void speedHandler(const std_msgs::msg::Float32::ConstSharedPtr speed)
{
  double speedTime = nh->now().seconds();
  if (autonomyMode && goalReceived && speedTime - joyTime > joyToSpeedDelay && joySpeedRaw == 0) {
    joySpeed = speed->data / maxSpeed;

    if (joySpeed < 0) joySpeed = 0;
    else if (joySpeed > 1.0) joySpeed = 1.0;
  }
}

void boundaryHandler(const geometry_msgs::msg::PolygonStamped::ConstSharedPtr boundary)
{
  boundaryCloud->clear();
  pcl::PointXYZI point, point1, point2;
  int boundarySize = boundary->polygon.points.size();

  if (boundarySize >= 1) {
    point2.x = boundary->polygon.points[0].x;
    point2.y = boundary->polygon.points[0].y;
    point2.z = boundary->polygon.points[0].z;
  }

  for (int i = 0; i < boundarySize; i++) {
    point1 = point2;

    point2.x = boundary->polygon.points[i].x;
    point2.y = boundary->polygon.points[i].y;
    point2.z = boundary->polygon.points[i].z;

    if (point1.z == point2.z) {
      float disX = point1.x - point2.x;
      float disY = point1.y - point2.y;
      float dis = sqrt(disX * disX + disY * disY);

      int pointNum = int(dis / terrainVoxelSize) + 1;
      for (int pointID = 0; pointID < pointNum; pointID++) {
        point.x = float(pointID) / float(pointNum) * point1.x + (1.0 - float(pointID) / float(pointNum)) * point2.x;
        point.y = float(pointID) / float(pointNum) * point1.y + (1.0 - float(pointID) / float(pointNum)) * point2.y;
        point.z = 0;
        point.intensity = 100.0;

        for (int j = 0; j < pointPerPathThre; j++) {
          boundaryCloud->push_back(point);
        }
      }
    }
  }
}

void addedObstaclesHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr addedObstacles2)
{
  addedObstacles->clear();
  pcl::fromROSMsg(*addedObstacles2, *addedObstacles);

  int addedObstaclesSize = addedObstacles->points.size();
  for (int i = 0; i < addedObstaclesSize; i++) {
    addedObstacles->points[i].intensity = 200.0;
  }
}

void checkObstacleHandler(const std_msgs::msg::Bool::ConstSharedPtr checkObs)
{
  double checkObsTime = nh->now().seconds();
  if (autonomyMode && checkObsTime - joyTime > joyToCheckObstacleDelay) {
    checkObstacle = checkObs->data;
  }
}

int readPlyHeader(FILE *filePtr)
{
  char str[50];
  int val, pointNum;
  string strCur, strLast;
  while (strCur != "end_header") {
    val = fscanf(filePtr, "%s", str);
    if (val != 1) {
      RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
      exit(1);
    }

    strLast = strCur;
    strCur = string(str);

    if (strCur == "vertex" && strLast == "element") {
      val = fscanf(filePtr, "%d", &pointNum);
      if (val != 1) {
        RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
        exit(1);
      }
    }
  }

  return pointNum;
}

void readStartPaths()
{
  string fileName = pathFolder + "/startPaths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    RCLCPP_INFO(nh->get_logger(), "Cannot read input files, exit.");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZ point;
  int val1, val2, val3, val4, groupID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1) {
      RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
        exit(1);
    }

    if (groupID >= 0 && groupID < groupNum) {
      startPaths[groupID]->push_back(point);
    }
  }

  fclose(filePtr);
}

#if PLOTPATHSET == 1
void readPaths()
{
  string fileName = pathFolder + "/paths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    RCLCPP_INFO(nh->get_logger(), "Cannot read input files, exit.");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZI point;
  int pointSkipNum = 30;
  int pointSkipCount = 0;
  int val1, val2, val3, val4, val5, pathID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%f", &point.intensity);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
        exit(1);
    }

    if (pathID >= 0 && pathID < pathNum) {
      pointSkipCount++;
      if (pointSkipCount > pointSkipNum) {
        paths[pathID]->push_back(point);
        pointSkipCount = 0;
      }
    }
  }

  fclose(filePtr);
}
#endif

void readPathList()
{
  string fileName = pathFolder + "/pathList.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    RCLCPP_INFO(nh->get_logger(), "Cannot read input files, exit.");
    exit(1);
  }

  if (pathNum != readPlyHeader(filePtr)) {
    RCLCPP_INFO(nh->get_logger(), "Incorrect path number, exit.");
    exit(1);
  }

  int val1, val2, val3, val4, val5, pathID, groupID;
  float endX, endY, endZ;
  for (int i = 0; i < pathNum; i++) {
    val1 = fscanf(filePtr, "%f", &endX);
    val2 = fscanf(filePtr, "%f", &endY);
    val3 = fscanf(filePtr, "%f", &endZ);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
        exit(1);
    }

    if (pathID >= 0 && pathID < pathNum && groupID >= 0 && groupID < groupNum) {
      pathList[pathID] = groupID;
      endDirPathList[pathID] = 2.0 * atan2(endY, endX) * 180 / PI;
    }
  }

  fclose(filePtr);
}

void readCorrespondences()
{
  string fileName = pathFolder + "/correspondences.txt";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    RCLCPP_INFO(nh->get_logger(), "Cannot read input files, exit.");
    exit(1);
  }

  int val1, gridVoxelID, pathID;
  for (int i = 0; i < gridVoxelNum; i++) {
    val1 = fscanf(filePtr, "%d", &gridVoxelID);
    if (val1 != 1) {
      RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
        exit(1);
    }

    while (1) {
      val1 = fscanf(filePtr, "%d", &pathID);
      if (val1 != 1) {
        RCLCPP_INFO(nh->get_logger(), "Error reading input files, exit.");
          exit(1);
      }

      if (pathID != -1) {
        if (gridVoxelID >= 0 && gridVoxelID < gridVoxelNum && pathID >= 0 && pathID < pathNum) {
          correspondences[gridVoxelID].push_back(pathID);
        }
      } else {
        break;
      }
    }
  }

  fclose(filePtr);
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  nh = rclcpp::Node::make_shared("localPlanner");

  nh->declare_parameter<std::string>("pathFolder", pathFolder);
  nh->declare_parameter<double>("vehicleLength", vehicleLength);
  nh->declare_parameter<double>("vehicleWidth", vehicleWidth);
  nh->declare_parameter<double>("sensorOffsetX", sensorOffsetX);
  nh->declare_parameter<double>("sensorOffsetY", sensorOffsetY);
  nh->declare_parameter<bool>("twoWayDrive", twoWayDrive);
  nh->declare_parameter<double>("laserVoxelSize", laserVoxelSize);
  nh->declare_parameter<double>("terrainVoxelSize", terrainVoxelSize);
  nh->declare_parameter<bool>("useTerrainAnalysis", useTerrainAnalysis);
  nh->declare_parameter<bool>("useRawScanSafetyLayer", useRawScanSafetyLayer);
  nh->declare_parameter<std::string>("rawSafetyCloudTopic", rawSafetyCloudTopic);
  nh->declare_parameter<double>("rawSafetyMinRange", rawSafetyMinRange);
  nh->declare_parameter<double>("rawSafetyMinRelZ", rawSafetyMinRelZ);
  nh->declare_parameter<double>("rawSafetyMaxRelZ", rawSafetyMaxRelZ);
  nh->declare_parameter<double>("rawSafetyTimeout", rawSafetyTimeout);
  nh->declare_parameter<double>("rawSafetyObstacleHeight", rawSafetyObstacleHeight);
  nh->declare_parameter<double>("rawSafetyOutlierRadius", rawSafetyOutlierRadius);
  nh->declare_parameter<int>("rawSafetyMinNeighbors", rawSafetyMinNeighbors);
  nh->declare_parameter<bool>("checkObstacle", checkObstacle);
  nh->declare_parameter<bool>("checkRotObstacle", checkRotObstacle);
  nh->declare_parameter<double>("adjacentRange", adjacentRange);
  nh->declare_parameter<double>("obstacleHeightThre", obstacleHeightThre);
  nh->declare_parameter<double>("groundHeightThre", groundHeightThre);
  nh->declare_parameter<double>("costHeightThre", costHeightThre);
  nh->declare_parameter<double>("costScore", costScore);
  nh->declare_parameter<bool>("useCost", useCost);
  nh->declare_parameter<int>("pointPerPathThre", pointPerPathThre);
  nh->declare_parameter<double>("minRelZ", minRelZ);
  nh->declare_parameter<double>("maxRelZ", maxRelZ);
  nh->declare_parameter<double>("maxSpeed", maxSpeed);
  nh->declare_parameter<double>("dirWeight", dirWeight);
  nh->declare_parameter<double>("dirThre", dirThre);
  nh->declare_parameter<bool>("dirToVehicle", dirToVehicle);
  nh->declare_parameter<double>("pathHysteresisScoreRatio", pathHysteresisScoreRatio);
  nh->declare_parameter<double>(
    "pathHysteresisGoalErrorAllowance", pathHysteresisGoalErrorAllowance);
  nh->declare_parameter<bool>("useActivePathDirection", useActivePathDirection);
  nh->declare_parameter<std::string>("activePathTopic", activePathTopic);
  nh->declare_parameter<double>("activePathLookahead", activePathLookahead);
  nh->declare_parameter<double>("activePathTimeout", activePathTimeout);
  nh->declare_parameter<double>("pathScale", pathScale);
  nh->declare_parameter<double>("minPathScale", minPathScale);
  nh->declare_parameter<double>("pathScaleStep", pathScaleStep);
  nh->declare_parameter<bool>("pathScaleBySpeed", pathScaleBySpeed);
  nh->declare_parameter<double>("minPathRange", minPathRange);
  nh->declare_parameter<double>("pathRangeStep", pathRangeStep);
  nh->declare_parameter<bool>("pathRangeBySpeed", pathRangeBySpeed);
  nh->declare_parameter<bool>("pathCropByGoal", pathCropByGoal);
  nh->declare_parameter<bool>("autonomyMode", autonomyMode);
  nh->declare_parameter<double>("autonomySpeed", autonomySpeed);
  nh->declare_parameter<double>("joyToSpeedDelay", joyToSpeedDelay);
  nh->declare_parameter<double>("joyToCheckObstacleDelay", joyToCheckObstacleDelay);
  nh->declare_parameter<double>("goalCloseDis", goalCloseDis);
  nh->declare_parameter<double>("goalClearRange", goalClearRange);
  nh->declare_parameter<double>("goalX", goalX);
  nh->declare_parameter<double>("goalY", goalY);

  nh->get_parameter("pathFolder", pathFolder);
  nh->get_parameter("vehicleLength", vehicleLength);
  nh->get_parameter("vehicleWidth", vehicleWidth);
  nh->get_parameter("sensorOffsetX", sensorOffsetX);
  nh->get_parameter("sensorOffsetY", sensorOffsetY);
  nh->get_parameter("twoWayDrive", twoWayDrive);
  nh->get_parameter("laserVoxelSize", laserVoxelSize);
  nh->get_parameter("terrainVoxelSize", terrainVoxelSize);
  nh->get_parameter("useTerrainAnalysis", useTerrainAnalysis);
  nh->get_parameter("useRawScanSafetyLayer", useRawScanSafetyLayer);
  nh->get_parameter("rawSafetyCloudTopic", rawSafetyCloudTopic);
  nh->get_parameter("rawSafetyMinRange", rawSafetyMinRange);
  nh->get_parameter("rawSafetyMinRelZ", rawSafetyMinRelZ);
  nh->get_parameter("rawSafetyMaxRelZ", rawSafetyMaxRelZ);
  nh->get_parameter("rawSafetyTimeout", rawSafetyTimeout);
  nh->get_parameter("rawSafetyObstacleHeight", rawSafetyObstacleHeight);
  nh->get_parameter("rawSafetyOutlierRadius", rawSafetyOutlierRadius);
  nh->get_parameter("rawSafetyMinNeighbors", rawSafetyMinNeighbors);
  if (rawSafetyOutlierRadius < 0.0) rawSafetyOutlierRadius = 0.0;
  if (rawSafetyMinNeighbors < 0) rawSafetyMinNeighbors = 0;
  nh->get_parameter("checkObstacle", checkObstacle);
  nh->get_parameter("checkRotObstacle", checkRotObstacle);
  nh->get_parameter("adjacentRange", adjacentRange);
  nh->get_parameter("obstacleHeightThre", obstacleHeightThre);
  nh->get_parameter("groundHeightThre", groundHeightThre);
  nh->get_parameter("costHeightThre", costHeightThre);
  nh->get_parameter("costScore", costScore);
  nh->get_parameter("useCost", useCost);
  nh->get_parameter("pointPerPathThre", pointPerPathThre);
  nh->get_parameter("minRelZ", minRelZ);
  nh->get_parameter("maxRelZ", maxRelZ);
  nh->get_parameter("maxSpeed", maxSpeed);
  nh->get_parameter("dirWeight", dirWeight);
  nh->get_parameter("dirThre", dirThre);
  nh->get_parameter("dirToVehicle", dirToVehicle);
  nh->get_parameter("pathHysteresisScoreRatio", pathHysteresisScoreRatio);
  if (pathHysteresisScoreRatio < 0) pathHysteresisScoreRatio = 0;
  else if (pathHysteresisScoreRatio > 1) pathHysteresisScoreRatio = 1;
  nh->get_parameter(
    "pathHysteresisGoalErrorAllowance", pathHysteresisGoalErrorAllowance);
  if (pathHysteresisGoalErrorAllowance < 0) pathHysteresisGoalErrorAllowance = 0;
  else if (pathHysteresisGoalErrorAllowance > 180) {
    pathHysteresisGoalErrorAllowance = 180;
  }
  nh->get_parameter("useActivePathDirection", useActivePathDirection);
  nh->get_parameter("activePathTopic", activePathTopic);
  nh->get_parameter("activePathLookahead", activePathLookahead);
  nh->get_parameter("activePathTimeout", activePathTimeout);
  if (activePathLookahead < 0.05) activePathLookahead = 0.05;
  if (activePathTimeout < 0) activePathTimeout = 0;
  nh->get_parameter("pathScale", pathScale);
  nh->get_parameter("minPathScale", minPathScale);
  nh->get_parameter("pathScaleStep", pathScaleStep);
  nh->get_parameter("pathScaleBySpeed", pathScaleBySpeed);
  nh->get_parameter("minPathRange", minPathRange);
  nh->get_parameter("pathRangeStep", pathRangeStep);
  nh->get_parameter("pathRangeBySpeed", pathRangeBySpeed);
  nh->get_parameter("pathCropByGoal", pathCropByGoal);
  nh->get_parameter("autonomyMode", autonomyMode);
  nh->get_parameter("autonomySpeed", autonomySpeed);
  nh->get_parameter("joyToSpeedDelay", joyToSpeedDelay);
  nh->get_parameter("joyToCheckObstacleDelay", joyToCheckObstacleDelay);
  nh->get_parameter("goalCloseDis", goalCloseDis);
  nh->get_parameter("goalClearRange", goalClearRange);
  nh->get_parameter("goalX", goalX);
  nh->get_parameter("goalY", goalY);

  auto subOdometry = nh->create_subscription<nav_msgs::msg::Odometry>("/state_estimation", 5, odometryHandler);

  auto subLaserCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>("/registered_scan", 5, laserCloudHandler);

  auto subRawSafetyCloud =
    nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      rawSafetyCloudTopic, 5, rawSafetyCloudHandler);

  auto subTerrainCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>("/terrain_map", 5, terrainCloudHandler);

  auto subJoystick = nh->create_subscription<sensor_msgs::msg::Joy>("/joy", 5, joystickHandler);

  auto subGoal = nh->create_subscription<geometry_msgs::msg::PointStamped> ("/way_point", 5, goalHandler);

  auto subActivePath = nh->create_subscription<nav_msgs::msg::Path>(
    activePathTopic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
    activePathHandler);

  auto subSpeed = nh->create_subscription<std_msgs::msg::Float32>("/speed", 5, speedHandler);

  auto subBoundary = nh->create_subscription<geometry_msgs::msg::PolygonStamped>("/navigation_boundary", 5, boundaryHandler);

  auto subAddedObstacles = nh->create_subscription<sensor_msgs::msg::PointCloud2>("/added_obstacles", 5, addedObstaclesHandler);

  auto subCheckObstacle = nh->create_subscription<std_msgs::msg::Bool>("/check_obstacle", 5, checkObstacleHandler);

  auto pubPath = nh->create_publisher<nav_msgs::msg::Path>("/path", 5);
  const auto statusQos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  auto pubPlannerStatus =
    nh->create_publisher<std_msgs::msg::String>("/local_planner/status", statusQos);
  auto pubObstaclesUsed =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("/local_planner/obstacles_used", 2);
  auto pubRawSafetyObstacles =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/local_planner/raw_scan_safety_obstacles", 2);
  nav_msgs::msg::Path path;

  #if PLOTPATHSET == 1
  auto pubFreePaths = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/free_paths", 2);
  #endif

  //auto pubLaserCloud = nh->create_publisher<sensor_msgs::msg::PointCloud2> ("/stacked_scans", 2);

  RCLCPP_INFO(nh->get_logger(), "Reading path files.");

  // 自主模式必须等待第一个有效 /way_point，不能使用默认 goalX/goalY 起步。
  if (autonomyMode) joySpeed = 0;

  for (int i = 0; i < laserCloudStackNum; i++) {
    laserCloudStack[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  for (int i = 0; i < groupNum; i++) {
    startPaths[i].reset(new pcl::PointCloud<pcl::PointXYZ>());
  }
  #if PLOTPATHSET == 1
  for (int i = 0; i < pathNum; i++) {
    paths[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  #endif
  for (int i = 0; i < gridVoxelNum; i++) {
    correspondences[i].resize(0);
  }

  laserDwzFilter.setLeafSize(laserVoxelSize, laserVoxelSize, laserVoxelSize);
  terrainDwzFilter.setLeafSize(terrainVoxelSize, terrainVoxelSize, terrainVoxelSize);

  readStartPaths();
  #if PLOTPATHSET == 1
  readPaths();
  #endif
  readPathList();
  readCorrespondences();

  RCLCPP_INFO(nh->get_logger(), "Initialization complete.");

  rclcpp::Rate rate(100);
  bool status = rclcpp::ok();
  bool rawSafetyStaleStopPublished = false;
  double rawSafetyStaleStatusTime = -1.0;
  while (status) {
    rclcpp::spin_some(nh);

    // RViz 可以长时间保留最后一帧点云，因此“画面中还有点”不能证明 MID360
    // 仍在更新。自主导航期间若必需的原始安全扫描未到或已超时，主动发布零路径；
    // 不能退回仅依赖 terrain_map 的模式继续前进。
    const double loopTime = nh->now().seconds();
    const double watchdogRawScanAge =
      lastLaserCloudTime >= 0.0 ? loopTime - lastLaserCloudTime : -1.0;
    const double watchdogGoalDistance =
      sqrt((goalX - vehicleX) * (goalX - vehicleX) +
      (goalY - vehicleY) * (goalY - vehicleY));
    const bool rawSafetyRequired =
      autonomyMode && goalReceived && watchdogGoalDistance > 0.05 &&
      useTerrainAnalysis && useRawScanSafetyLayer;
    const bool rawSafetyStale =
      lastLaserCloudTime < 0.0 || watchdogRawScanAge > rawSafetyTimeout;
    if (rawSafetyRequired && rawSafetyStale) {
      if (!rawSafetyStaleStopPublished ||
          loopTime - rawSafetyStaleStatusTime >= 1.0) {
        path.poses.resize(1);
        path.poses[0].pose.position.x = 0;
        path.poses[0].pose.position.y = 0;
        path.poses[0].pose.position.z = 0;
        path.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
        path.header.frame_id = "vehicle";
        pubPath->publish(path);

        std_msgs::msg::String staleStatus;
        std::ostringstream staleStatusStream;
        staleStatusStream << "RAW_SCAN_STALE"
                          << " raw_scan_age=" << watchdogRawScanAge
                          << " timeout=" << rawSafetyTimeout
                          << " action=HOLD_POSITION";
        staleStatus.data = staleStatusStream.str();
        pubPlannerStatus->publish(staleStatus);
        rawSafetyStaleStatusTime = loopTime;
      }
      rawSafetyStaleStopPublished = true;
      status = rclcpp::ok();
      rate.sleep();
      continue;
    }
    rawSafetyStaleStopPublished = false;

    if (newLaserCloud || newTerrainCloud) {
      if (newLaserCloud) {
        newLaserCloud = false;

        laserCloudStack[laserCloudCount]->clear();
        *laserCloudStack[laserCloudCount] = *laserCloudDwz;
        laserCloudCount = (laserCloudCount + 1) % laserCloudStackNum;
      }

      if (newTerrainCloud) {
        newTerrainCloud = false;
      }

      plannerCloud->clear();
      int rawSafetyVoxelCount = 0;
      const double rawScanAge =
        lastLaserCloudTime >= 0.0 ? nh->now().seconds() - lastLaserCloudTime : -1.0;
      const bool rawSafetyFresh =
        lastLaserCloudTime >= 0.0 && rawScanAge <= rawSafetyTimeout;

      if (useTerrainAnalysis) {
        *plannerCloud += *terrainCloudDwz;
        if (useRawScanSafetyLayer && rawSafetyFresh) {
          for (int i = 0; i < laserCloudStackNum; i++) {
            rawSafetyVoxelCount += static_cast<int>(laserCloudStack[i]->size());
          }
        }
      } else {
        for (int i = 0; i < laserCloudStackNum; i++) {
          *plannerCloud += *laserCloudStack[i];
        }
      }

      // 单独发布原始扫描安全层，RViz 中可以直接确认稀疏障碍是否真正进入局部规划。
      pcl::PointCloud<pcl::PointXYZI> rawSafetyCloudDebug;
      if (useTerrainAnalysis && useRawScanSafetyLayer && rawSafetyFresh) {
        for (int i = 0; i < laserCloudStackNum; i++) {
          rawSafetyCloudDebug += *laserCloudStack[i];
        }
      }
      sensor_msgs::msg::PointCloud2 rawSafetyCloud2;
      pcl::toROSMsg(rawSafetyCloudDebug, rawSafetyCloud2);
      rawSafetyCloud2.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
      rawSafetyCloud2.header.frame_id = "vehicle";
      pubRawSafetyObstacles->publish(rawSafetyCloud2);

      // 地形点云可以先到，但在分层全局规划器确认目标可达并发布短前视点以前，
      // 不生成 /path。pathFollower 因而不会向真机发布非零运动请求。
      if (autonomyMode && !goalReceived) {
        status = rclcpp::ok();
        rate.sleep();
        continue;
      }

      float sinVehicleRoll = sin(vehicleRoll);
      float cosVehicleRoll = cos(vehicleRoll);
      float sinVehiclePitch = sin(vehiclePitch);
      float cosVehiclePitch = cos(vehiclePitch);
      float sinVehicleYaw = sin(vehicleYaw);
      float cosVehicleYaw = cos(vehicleYaw);

      pcl::PointXYZI point;
      plannerCloudCrop->clear();
      int plannerCloudSize = plannerCloud->points.size();
      for (int i = 0; i < plannerCloudSize; i++) {
        float pointX1 = plannerCloud->points[i].x - vehicleX;
        float pointY1 = plannerCloud->points[i].y - vehicleY;
        float pointZ1 = plannerCloud->points[i].z - vehicleZ;

        point.x = pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
        point.y = -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
        point.z = pointZ1;
        point.intensity = plannerCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange && ((point.z > minRelZ && point.z < maxRelZ) || useTerrainAnalysis)) {
          plannerCloudCrop->push_back(point);
        }
      }

      // 原始安全层已经是 vehicle 坐标，不能再次套用全局里程计变换。它与地形
      // 障碍在这里汇合，后续共同进入同一份轨迹-体素对应表。
      if (useTerrainAnalysis && useRawScanSafetyLayer && rawSafetyFresh) {
        for (int stackID = 0; stackID < laserCloudStackNum; stackID++) {
          const int rawSafetySize = laserCloudStack[stackID]->points.size();
          for (int i = 0; i < rawSafetySize; i++) {
            point = laserCloudStack[stackID]->points[i];
            const float dis = sqrt(point.x * point.x + point.y * point.y);
            if (dis < adjacentRange) {
              plannerCloudCrop->push_back(point);
            }
          }
        }
      }

      int boundaryCloudSize = boundaryCloud->points.size();
      for (int i = 0; i < boundaryCloudSize; i++) {
        point.x = ((boundaryCloud->points[i].x - vehicleX) * cosVehicleYaw 
                + (boundaryCloud->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(boundaryCloud->points[i].x - vehicleX) * sinVehicleYaw 
                + (boundaryCloud->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = boundaryCloud->points[i].z;
        point.intensity = boundaryCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      int addedObstaclesSize = addedObstacles->points.size();
      for (int i = 0; i < addedObstaclesSize; i++) {
        point.x = ((addedObstacles->points[i].x - vehicleX) * cosVehicleYaw 
                + (addedObstacles->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(addedObstacles->points[i].x - vehicleX) * sinVehicleYaw 
                + (addedObstacles->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = addedObstacles->points[i].z;
        point.intensity = addedObstacles->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      float pathRange = adjacentRange;
      if (pathRangeBySpeed) pathRange = adjacentRange * joySpeed;
      if (pathRange < minPathRange) pathRange = minPathRange;
      float relativeGoalDis = adjacentRange;
      bool activePathDirectionUsed = false;
      float activePathDirectionDeg = 0.0;
      const double activePathAge = lastActivePathTime >= 0.0 ?
        nh->now().seconds() - lastActivePathTime : -1.0;

      if (autonomyMode) {
        float relativeGoalX = ((goalX - vehicleX) * cosVehicleYaw + (goalY - vehicleY) * sinVehicleYaw);
        float relativeGoalY = (-(goalX - vehicleX) * sinVehicleYaw + (goalY - vehicleY) * cosVehicleYaw);

        relativeGoalDis = sqrt(relativeGoalX * relativeGoalX + relativeGoalY * relativeGoalY);
        joyDir = atan2(relativeGoalY, relativeGoalX) * 180 / PI;

        const bool activePathFresh = lastActivePathTime >= 0.0 &&
          (activePathTimeout <= 0.0 || activePathAge <= activePathTimeout);
        if (activePathFresh && activePathReferenceDirection(activePathDirectionDeg)) {
          joyDir = activePathDirectionDeg;
          activePathDirectionUsed = true;
        }

        if (!twoWayDrive) {
          if (joyDir > 90.0) joyDir = 90.0;
          else if (joyDir < -90.0) joyDir = -90.0;
        }
      }

      bool pathFound = false;
      float defPathScale = pathScale;
      if (pathScaleBySpeed) pathScale = defPathScale * joySpeed;
      if (pathScale < minPathScale) pathScale = minPathScale;
      const int plannerCloudCropSize = plannerCloudCrop->points.size();

      while (pathScale >= minPathScale && pathRange >= minPathRange) {
        for (int i = 0; i < 36 * pathNum; i++) {
          clearPathList[i] = 0;
          pathPenaltyList[i] = 0;
        }
        for (int i = 0; i < 36 * groupNum; i++) {
          clearPathPerGroupScore[i] = 0;
        }

        float minObsAngCW = -180.0;
        float minObsAngCCW = 180.0;
        float diameter = sqrt(vehicleLength / 2.0 * vehicleLength / 2.0 + vehicleWidth / 2.0 * vehicleWidth / 2.0);
        float angOffset = atan2(vehicleWidth, vehicleLength) * 180.0 / PI;
        for (int i = 0; i < plannerCloudCropSize; i++) {
          float x = plannerCloudCrop->points[i].x / pathScale;
          float y = plannerCloudCrop->points[i].y / pathScale;
          float h = plannerCloudCrop->points[i].intensity;
          float dis = sqrt(x * x + y * y);

          if (dis < pathRange / pathScale && (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal) && checkObstacle) {
            for (int rotDir = 0; rotDir < 36; rotDir++) {
              float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
              float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
              if (angDiff > 180.0) {
                angDiff = 360.0 - angDiff;
              }
              if ((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                  ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle)) {
                continue;
              }

              float x2 = cos(rotAng) * x + sin(rotAng) * y;
              float y2 = -sin(rotAng) * x + cos(rotAng) * y;

              float scaleY = x2 / gridVoxelOffsetX + searchRadius / gridVoxelOffsetY 
                             * (gridVoxelOffsetX - x2) / gridVoxelOffsetX;

              int indX = int((gridVoxelOffsetX + gridVoxelSize / 2 - x2) / gridVoxelSize);
              int indY = int((gridVoxelOffsetY + gridVoxelSize / 2 - y2 / scaleY) / gridVoxelSize);
              if (indX >= 0 && indX < gridVoxelNumX && indY >= 0 && indY < gridVoxelNumY) {
                int ind = gridVoxelNumY * indX + indY;
                int blockedPathByVoxelNum = correspondences[ind].size();
                for (int j = 0; j < blockedPathByVoxelNum; j++) {
                  if (h > obstacleHeightThre || !useTerrainAnalysis) {
                    clearPathList[pathNum * rotDir + correspondences[ind][j]]++;
                  } else {
                    if (pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] < h && h > groundHeightThre) {
                      pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] = h;
                    }
                  }
                }
              }
            }
          }

          if (dis < diameter / pathScale && (fabs(x) > vehicleLength / pathScale / 2.0 || fabs(y) > vehicleWidth / pathScale / 2.0) && 
              (h > obstacleHeightThre || !useTerrainAnalysis) && checkRotObstacle) {
            float angObs = atan2(y, x) * 180.0 / PI;
            if (angObs > 0) {
              if (minObsAngCCW > angObs - angOffset) minObsAngCCW = angObs - angOffset;
              if (minObsAngCW < angObs + angOffset - 180.0) minObsAngCW = angObs + angOffset - 180.0;
            } else {
              if (minObsAngCW < angObs + angOffset) minObsAngCW = angObs + angOffset;
              if (minObsAngCCW > 180.0 + angObs - angOffset) minObsAngCCW = 180.0 + angObs - angOffset;
            }
          }
        }

        if (minObsAngCW > 0) minObsAngCW = 0;
        if (minObsAngCCW < 0) minObsAngCCW = 0;

        for (int i = 0; i < 36 * pathNum; i++) {
          int rotDir = int(i / pathNum);
          float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
          if (angDiff > 180.0) {
            angDiff = 360.0 - angDiff;
          }
          if ((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
              ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle)) {
            continue;
          }

          if (clearPathList[i] < pointPerPathThre) {
            float penaltyScore = 1.0 - pathPenaltyList[i] / costHeightThre;
            if (penaltyScore < costScore) penaltyScore = costScore;

            float dirDiff = fabs(joyDir - endDirPathList[i % pathNum] - (10.0 * rotDir - 180.0));
            if (dirDiff > 360.0) {
              dirDiff -= 360.0;
            }
            if (dirDiff > 180.0) {
              dirDiff = 360.0 - dirDiff;
            }

            float rotDirW;
            if (rotDir < 18) rotDirW = fabs(fabs(rotDir - 9) + 1);
            else rotDirW = fabs(fabs(rotDir - 27) + 1);
            float groupDirW = 4  - fabs(pathList[i % pathNum] - 3);
            float score = (1 - sqrt(sqrt(dirWeight * dirDiff))) * rotDirW * rotDirW * rotDirW * rotDirW * penaltyScore;
            if (relativeGoalDis < goalCloseDis) score = (1 - sqrt(sqrt(dirWeight * dirDiff))) * groupDirW * groupDirW * penaltyScore;
            if (score > 0) {
              clearPathPerGroupScore[groupNum * rotDir + pathList[i % pathNum]] += score;
            }
          }
        }

        float maxScore = 0;
        int selectedGroupID = -1;
        auto groupDirectionAllowed = [&](const int groupID) {
          int rotDir = int(groupID / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
          float rotDeg = 10.0 * rotDir;
          if (rotDeg > 180.0) rotDeg -= 360.0;
          return (rotAng * 180.0 / PI > minObsAngCW &&
                  rotAng * 180.0 / PI < minObsAngCCW) ||
                 (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) ||
                 !checkRotObstacle;
        };
        for (int i = 0; i < 36 * groupNum; i++) {
          if (maxScore < clearPathPerGroupScore[i] && groupDirectionAllowed(i)) {
            maxScore = clearPathPerGroupScore[i];
            selectedGroupID = i;
          }
        }

        // 对称障碍前左右两组路径的分数会因点云毫厘级变化轮流成为第一，旧逻辑
        // 因而可在相邻帧从左绕跳到右绕。上一帧方向仍安全且接近最优时，选择与其
        // 全局朝向最接近的候选；明显更优的新路径仍可立即接管，不牺牲避障能力。
        if (selectedPathDirectionInited && selectedGroupID >= 0 && maxScore > 0) {
          const float preferredScore = maxScore * pathHysteresisScoreRatio;
          auto groupRelativeDirection = [&](const int groupID) {
            const int rotDir = int(groupID / groupNum);
            const float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
            const int pathGroup = groupID % groupNum;
            const pcl::PointXYZ & endpoint = startPaths[pathGroup]->points.back();
            return atan2(
              sin(rotAng) * endpoint.x + cos(rotAng) * endpoint.y,
              cos(rotAng) * endpoint.x - sin(rotAng) * endpoint.y) * 180.0 / PI;
          };
          auto angularDifference = [](float first, float second) {
            float difference = fabs(first - second);
            while (difference > 360.0) difference -= 360.0;
            if (difference > 180.0) difference = 360.0 - difference;
            return difference;
          };
          const int bestPathGroup = selectedGroupID % groupNum;
          const float bestGoalError = startPaths[bestPathGroup]->points.empty() ? 180.0 :
            angularDifference(groupRelativeDirection(selectedGroupID), joyDir);
          float minimumDirectionChange = 361.0;
          float preferredCandidateScore = -1;
          int preferredGroupID = selectedGroupID;
          for (int i = 0; i < 36 * groupNum; i++) {
            if (clearPathPerGroupScore[i] < preferredScore || !groupDirectionAllowed(i)) {
              continue;
            }

            const int pathGroup = i % groupNum;
            if (startPaths[pathGroup]->points.empty()) continue;
            const float relativeDirection = groupRelativeDirection(i);
            const float goalError = angularDifference(relativeDirection, joyDir);
            if (goalError > bestGoalError + pathHysteresisGoalErrorAllowance) continue;
            const float candidateDirection = vehicleYaw * 180.0 / PI + relativeDirection;
            const float directionChange =
              angularDifference(candidateDirection, selectedPathGlobalDirection);

            if (directionChange < minimumDirectionChange - 0.01 ||
                (fabs(directionChange - minimumDirectionChange) <= 0.01 &&
                 clearPathPerGroupScore[i] > preferredCandidateScore)) {
              minimumDirectionChange = directionChange;
              preferredCandidateScore = clearPathPerGroupScore[i];
              preferredGroupID = i;
            }
          }
          selectedGroupID = preferredGroupID;
        }

        if (selectedGroupID >= 0) {
          int rotDir = int(selectedGroupID / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;

          selectedGroupID = selectedGroupID % groupNum;
          int selectedPathLength = startPaths[selectedGroupID]->points.size();
          path.poses.resize(selectedPathLength);
          for (int i = 0; i < selectedPathLength; i++) {
            float x = startPaths[selectedGroupID]->points[i].x;
            float y = startPaths[selectedGroupID]->points[i].y;
            float z = startPaths[selectedGroupID]->points[i].z;
            float dis = sqrt(x * x + y * y);

            if (dis <= pathRange / pathScale && dis <= relativeGoalDis / pathScale) {
              path.poses[i].pose.position.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
              path.poses[i].pose.position.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
              path.poses[i].pose.position.z = pathScale * z;
            } else {
              path.poses.resize(i);
              break;
            }
          }

          path.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
          path.header.frame_id = "vehicle";
          if (path.poses.size() >= 2) {
            const geometry_msgs::msg::Point & endpoint = path.poses.back().pose.position;
            selectedPathGlobalDirection = vehicleYaw * 180.0 / PI +
              atan2(endpoint.y, endpoint.x) * 180.0 / PI;
            selectedPathDirectionInited = true;
          }
          pubPath->publish(path);

          #if PLOTPATHSET == 1
          freePaths->clear();
          for (int i = 0; i < 36 * pathNum; i++) {
            int rotDir = int(i / pathNum);
            float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
            float rotDeg = 10.0 * rotDir;
            if (rotDeg > 180.0) rotDeg -= 360.0;
            float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
            if (angDiff > 180.0) {
              angDiff = 360.0 - angDiff;
            }
            if ((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle) || 
                !((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) || 
                (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) || !checkRotObstacle)) {
              continue;
            }

            if (clearPathList[i] < pointPerPathThre) {
              int freePathLength = paths[i % pathNum]->points.size();
              for (int j = 0; j < freePathLength; j++) {
                point = paths[i % pathNum]->points[j];

                float x = point.x;
                float y = point.y;
                float z = point.z;

                float dis = sqrt(x * x + y * y);
                if (dis <= pathRange / pathScale && (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal)) {
                  point.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
                  point.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
                  point.z = pathScale * z;
                  point.intensity = 1.0;

                  freePaths->push_back(point);
                }
              }
            }
          }

          sensor_msgs::msg::PointCloud2 freePaths2;
          pcl::toROSMsg(*freePaths, freePaths2);
          freePaths2.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
          freePaths2.header.frame_id = "vehicle";
          pubFreePaths->publish(freePaths2);
          #endif
        }

        if (selectedGroupID < 0) {
          if (pathScale >= minPathScale + pathScaleStep) {
            pathScale -= pathScaleStep;
            pathRange = adjacentRange * pathScale / defPathScale;
          } else {
            pathRange -= pathRangeStep;
          }
        } else {
          pathFound = true;
          break;
        }
      }
      pathScale = defPathScale;

      if (!pathFound) {
        path.poses.resize(1);
        path.poses[0].pose.position.x = 0;
        path.poses[0].pose.position.y = 0;
        path.poses[0].pose.position.z = 0;

        path.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
        path.header.frame_id = "vehicle";
        pubPath->publish(path);

        #if PLOTPATHSET == 1
        freePaths->clear();
        sensor_msgs::msg::PointCloud2 freePaths2;
        pcl::toROSMsg(*freePaths, freePaths2);
        freePaths2.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
        freePaths2.header.frame_id = "vehicle";
        pubFreePaths->publish(freePaths2);
        #endif
      }

      // 让真机日志能直接区分“没有看见障碍”“障碍未阻断候选路径”和“所有
      // 候选均被阻断”。plannerCloudCropSize 是本帧参与碰撞检查的障碍体素数，
      // path_direction 是最终局部路径相对机身前方的方向。
      std_msgs::msg::String plannerStatus;
      std::ostringstream statusStream;
      if (relativeGoalDis <= 0.05 && path.poses.size() <= 1U) {
        statusStream << "HOLD_POSITION"
                     << " goal_distance=" << relativeGoalDis
                     << " obstacle_voxels=" << plannerCloudCropSize;
      } else if (pathFound && path.poses.size() > 1U) {
        const auto & endpoint = path.poses.back().pose.position;
        statusStream << "PATH_OK"
                     << " goal_distance=" << relativeGoalDis
                     << " goal_direction=" << joyDir
                     << " obstacle_voxels=" << plannerCloudCropSize
                     << " path_points=" << path.poses.size()
                     << " path_direction="
                     << atan2(endpoint.y, endpoint.x) * 180.0 / PI;
      } else {
        statusStream << "NO_PATH"
                     << " goal_distance=" << relativeGoalDis
                     << " goal_direction=" << joyDir
                     << " obstacle_voxels=" << plannerCloudCropSize;
      }
      statusStream << " terrain_voxels=" << terrainCloudDwz->size()
                   << " raw_safety_input=" << rawSafetyInputPointCount
                   << " raw_safety_supported=" << rawSafetySupportedPointCount
                   << " raw_safety_voxels=" << rawSafetyVoxelCount
                   << " raw_scan_age=" << rawScanAge
                   << " raw_safety_source=BODY"
                   << " direction_source="
                   << (activePathDirectionUsed ? "ACTIVE_PATH" : "WAYPOINT")
                   << " active_path_age=" << activePathAge
                   << " active_path_points=" << activeTrackingPath.poses.size()
                   << " active_path_direction=" << activePathDirectionDeg
                   << " obstacle_check=" << (checkObstacle ? 1 : 0);
      plannerStatus.data = statusStream.str();
      pubPlannerStatus->publish(plannerStatus);

      // 这是坐标变换、距离裁剪以及额外边界融合后的最终碰撞输入，不是装饰性点云。
      sensor_msgs::msg::PointCloud2 plannerCloud2;
      pcl::toROSMsg(*plannerCloudCrop, plannerCloud2);
      plannerCloud2.header.stamp = rclcpp::Time(static_cast<uint64_t>(odomTime * 1e9));
      plannerCloud2.header.frame_id = "vehicle";
      pubObstaclesUsed->publish(plannerCloud2);
    }

    status = rclcpp::ok();
    rate.sleep();
  }

  return 0;
}
