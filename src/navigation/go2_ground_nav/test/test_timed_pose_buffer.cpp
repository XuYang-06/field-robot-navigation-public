#include "go2_ground_nav/timed_pose_buffer.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using Pose = go2_ground_nav::DynamicObstaclePose;
using Point = go2_ground_nav::DynamicObstaclePoint;
using Buffer = go2_ground_nav::TimedPoseBuffer;

void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

bool close(double actual, double expected, double tolerance = 1e-10) {
  return std::abs(actual - expected) <= tolerance;
}

Pose orientation(double roll, double pitch, double yaw) {
  Pose pose;
  const double cr = std::cos(roll / 2.), sr = std::sin(roll / 2.);
  const double cp = std::cos(pitch / 2.), sp = std::sin(pitch / 2.);
  const double cy = std::cos(yaw / 2.), sy = std::sin(yaw / 2.);
  pose.qx = sr * cp * cy - cr * sp * sy;
  pose.qy = cr * sp * cy + sr * cp * sy;
  pose.qz = cr * cp * sy - sr * sp * cy;
  pose.qw = cr * cp * cy + sr * sp * sy;
  return pose;
}

double norm(const Pose& pose) {
  return std::sqrt(pose.qx * pose.qx + pose.qy * pose.qy +
                   pose.qz * pose.qz + pose.qw * pose.qw);
}

void requirePoint(const Pose& pose, const Point& point,
                  double x, double y, double z, const char* reason) {
  Point transformed;
  require(go2_ground_nav::transformDynamicObstaclePoint(point, pose, transformed),
          "interpolated pose could not transform a point");
  require(close(transformed.x, x) && close(transformed.y, y) && close(transformed.z, z), reason);
}

void requireMissing(const Buffer& buffer, double stamp, const char* reason) {
  Pose sentinel;
  sentinel.x = 123.; sentinel.y = -456.; sentinel.z = 789.;
  sentinel.qx = .25;
  Pose output = sentinel;
  require(!buffer.lookup(stamp, output), reason);
  require(output.x == sentinel.x && output.y == sentinel.y && output.z == sentinel.z &&
          output.qx == sentinel.qx && output.qw == sentinel.qw,
          "failed lookup changed the caller's output");
}
}  // namespace

int main() {
  try {
    const double pi = std::acos(-1.);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    Buffer buffer;
    Pose pose, result;
    requireMissing(buffer, 1., "empty buffer fabricated a pose");
    require(buffer.add(10., pose), "first valid pose rejected");
    pose.x = 2.; pose.y = -4.; pose.z = 6.;
    require(buffer.add(10.1, pose), "valid translation endpoint rejected");
    require(buffer.lookup(10.025, result) && close(result.x, .5) &&
            close(result.y, -1.) && close(result.z, 1.5),
            "translation interpolation used the latest pose instead of event time");
    require(buffer.lookup(10., result) && result.x == 0., "exact oldest pose lost");
    require(buffer.lookup(10.1, result) && result.x == 2., "exact newest pose lost");
    require(buffer.lookup(10. - .02, result) && result.x == 0., "old endpoint boundary rejected");
    requireMissing(buffer, 10. - .020001, "old endpoint tolerance exceeded");
    require(buffer.lookup(10.1 + .02, result) && result.x == 2., "new endpoint boundary rejected");
    requireMissing(buffer, 10.1 + .020001, "new endpoint tolerance exceeded");
    requireMissing(buffer, 9.5, "latest pose was applied to an old sensor frame");

    buffer.clear();
    requireMissing(buffer, 10., "clear retained historical poses");
    require(buffer.add(0., Pose{}), "zero finite timestamp rejected");
    require(buffer.lookup(.02, result), "single-pose endpoint boundary rejected");
    requireMissing(buffer, .020001, "single pose extrapolated beyond tolerance");
    requireMissing(buffer, -.001, "negative timestamp accepted");

    buffer.clear();
    pose = orientation(0., 0., 0.);
    require(buffer.add(20., pose), "yaw first endpoint rejected");
    pose = orientation(0., 0., pi / 2.);
    require(buffer.add(20.1, pose) && buffer.lookup(20.05, result), "yaw interpolation failed");
    requirePoint(result, Point{1., 0., 0.}, std::sqrt(.5), std::sqrt(.5), 0.,
                 "yaw interpolation is not a half-angle rotation");
    require(close(norm(result), 1.), "interpolated quaternion was not normalized");

    buffer.clear();
    require(buffer.add(21., orientation(0., 0., 170. * pi / 180.)) &&
            buffer.add(21.1, orientation(0., 0., -170. * pi / 180.)) &&
            buffer.lookup(21.05, result), "wrapped yaw interpolation failed");
    requirePoint(result, Point{1., 0., 0.}, -1., 0., 0., "yaw followed the long arc across zero");

    buffer.clear();
    require(buffer.add(22., Pose{}), "roll/pitch first endpoint rejected");
    pose = orientation(pi / 2., pi / 2., 0.);
    require(buffer.add(22.1, pose) && buffer.lookup(22.05, result),
            "combined roll/pitch interpolation failed");
    // R_y(90) R_x(90) has a 120-degree rotation around (1,1,-1).
    // Its halfway SLERP has a 60-degree rotation around that same axis.
    const double half_axis = 1. / (2. * std::sqrt(3.));
    require(close(result.qx, half_axis) && close(result.qy, half_axis) &&
            close(result.qz, -half_axis) && close(result.qw, std::sqrt(3.) / 2.),
            "combined rotation was replaced by yaw-only or Euler interpolation");
    requirePoint(result, Point{1., 0., 0.}, 2. / 3., -1. / 3., -2. / 3.,
                 "interpolated roll/pitch transform is incorrect");
    require(buffer.lookup(22.1, result), "combined orientation endpoint lost");
    requirePoint(result, Point{0., 1., 0.}, 1., 0., 0., "full roll/pitch endpoint transform failed");

    buffer.clear();
    pose = orientation(.3, -.4, .6);
    require(buffer.add(23., pose), "antipodal first pose rejected");
    Pose opposite = pose;
    opposite.qx *= -1.; opposite.qy *= -1.; opposite.qz *= -1.; opposite.qw *= -1.;
    require(buffer.add(23.1, opposite) && buffer.lookup(23.05, result),
            "q/-q interpolation collapsed to zero");
    require(close(std::abs(result.qx * pose.qx + result.qy * pose.qy +
                           result.qz * pose.qz + result.qw * pose.qw), 1.),
            "antipodal representations changed the physical rotation");
    require(close(norm(result), 1.), "antipodal interpolation was not normalized");

    buffer.clear();
    require(buffer.add(24., orientation(0., 0., .001)) &&
            buffer.add(24.1, orientation(0., 0., .0012)) &&
            buffer.lookup(24.05, result), "near-identical quaternion interpolation failed");
    require(close(norm(result), 1.), "near-collinear interpolation lost normalization");
    requirePoint(result, Point{1., 0., 0.}, std::cos(.0011), std::sin(.0011), 0.,
                 "near-collinear orientation interpolated incorrectly");

    buffer.clear();
    require(buffer.add(30., Pose{}) && buffer.add(30.151, Pose{}),
            "large-gap endpoints could not be recorded");
    requireMissing(buffer, 30.05, "large odometry gap was interpolated");
    requireMissing(buffer, 30.001, "large internal gap used a nearest endpoint fallback");
    require(buffer.lookup(30.151, result), "exact pose was rejected due to previous gap");
    for (double large_gap : {.2, .3}) {
      buffer.clear();
      require(buffer.add(30., Pose{}) && buffer.add(30. + large_gap, Pose{}),
              "large-gap endpoint recording failed");
      requireMissing(buffer, 30. + large_gap / 2., "large source gap was interpolated");
    }

    buffer.clear();
    const double epoch = 1792144000.;
    require(buffer.add(epoch, Pose{}) && buffer.add(epoch + .15, Pose{}) &&
            buffer.lookup(epoch + .075, result), "epoch rounding rejected exact .15 second gap");
    require(buffer.lookup(epoch - .02, result) && buffer.lookup(epoch + .15 + .02, result),
            "epoch rounding rejected an exact endpoint boundary");
    requireMissing(buffer, epoch + .15 + .02001, "epoch endpoint tolerance was too loose");
    buffer.clear();
    pose = Pose{}; pose.x = 1.;
    require(buffer.add(epoch, Pose{}) && buffer.add(epoch + .1009, pose) &&
            buffer.lookup(epoch + .1009 / 2., result) && close(result.x, .5, 2e-6),
            "healthy measured 100.9 ms odometry interval was rejected");

    buffer.clear();
    pose = Pose{};
    require(!buffer.add(nan, pose) && !buffer.add(inf, pose) && !buffer.add(-1., pose),
            "invalid timestamp was stored");
    require(buffer.add(40., pose), "valid pose after invalid stamps rejected");
    require(!buffer.add(40., pose) && !buffer.add(39., pose), "non-monotonic timestamp was stored");
    requireMissing(buffer, nan, "NaN lookup fabricated a pose");
    requireMissing(buffer, inf, "infinite lookup fabricated a pose");
    for (int field = 0; field < 7; ++field) {
      Pose bad;
      double* component = nullptr;
      switch (field) {
        case 0: component = &bad.x; break;
        case 1: component = &bad.y; break;
        case 2: component = &bad.z; break;
        case 3: component = &bad.qx; break;
        case 4: component = &bad.qy; break;
        case 5: component = &bad.qz; break;
        default: component = &bad.qw; break;
      }
      *component = field % 2 ? inf : nan;
      require(!buffer.add(41., bad), "non-finite pose component was stored");
    }
    Pose bad;
    bad.qw = 0.;
    require(!buffer.add(41., bad), "zero quaternion was stored");
    bad.qw = 2.;
    require(!buffer.add(41., bad), "malformed non-unit quaternion was stored");
    pose.qw = 1.0005;
    require(buffer.add(40.05, pose) && buffer.lookup(40.05, result) && close(norm(result), 1.),
            "small quaternion drift was not normalized or failed adds advanced the clock");
    require(buffer.lookup(40., result), "failed insertion destroyed prior history");

    buffer.clear();
    for (int i = 0; i <= 3; ++i) {
      pose = Pose{}; pose.x = i;
      require(buffer.add(static_cast<double>(i), pose), "history test insertion failed");
    }
    require(buffer.lookup(1., result) && result.x == 1., "inclusive two-second boundary evicted");
    requireMissing(buffer, .99, "lookup exceeded the two-second history via endpoint fallback");

    buffer.clear();
    for (int i = 0; i <= 2048; ++i) {
      pose = Pose{}; pose.x = i;
      require(buffer.add(i * .0001, pose), "capacity test insertion failed");
    }
    require(buffer.lookup(0., result) && result.x == 1.,
            "buffer exceeded 2048 entries instead of using the retained nearest endpoint");
    require(buffer.lookup(.00015, result) && close(result.x, 1.5),
            "capacity eviction broke interpolation in the retained window");

    buffer.clear();
    require(buffer.add(1., Pose{}), "clear did not reset monotonic timestamp history");
    std::cout << "timed pose buffer tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "timed pose buffer test failed: " << error.what() << '\n';
    return 1;
  }
}
