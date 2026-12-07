#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace mid360_native_adapter
{
using Matrix = std::array<double, 9>;
using Vector = std::array<double, 3>;

struct Options
{
  Matrix rotation{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
  Vector translation{{0, 0, 0}};
  std::array<double, 4> quaternion{{0, 0, 0, 1}};
  std::string frame = "body";
  double acceleration_scale = 9.81;  // Livox g -> SI; Point-LIO acc_norm remains 9.81.
  double time_scale_to_ms = 1e-6;
  bool absolute_time = true;
  bool identity_orientation = true;
  bool filter_tags = true;
  bool filter_box = true;
  Vector box_min{{-0.7, -0.35, -0.75}};
  Vector box_max{{0.2, 0.35, 0.25}};
};

inline Vector rotate(const Matrix & r, const Vector & v)
{
  return {{r[0]*v[0]+r[1]*v[1]+r[2]*v[2],
    r[3]*v[0]+r[4]*v[1]+r[5]*v[2], r[6]*v[0]+r[7]*v[1]+r[8]*v[2]}};
}

inline void set_rpy(Options & o, double roll, double pitch, double yaw)
{
  const double cr=std::cos(roll), sr=std::sin(roll);
  const double cp=std::cos(pitch), sp=std::sin(pitch);
  const double cy=std::cos(yaw), sy=std::sin(yaw);
  o.rotation = {{cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr,
    sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, -sp, cp*sr, cp*cr}};
  const double a=std::cos(roll/2), b=std::sin(roll/2);
  const double c=std::cos(pitch/2), d=std::sin(pitch/2);
  const double e=std::cos(yaw/2), f=std::sin(yaw/2);
  o.quaternion = {{b*c*e-a*d*f, a*d*e+b*c*f, a*c*f-b*d*e, a*c*e+b*d*f}};
}

inline bool finite(const Vector & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

inline std::array<double, 9> covariance(
  const std::array<double, 9> & input, const Matrix & r, double scale)
{
  if (input[0] < 0) {return input;}  // Preserve ROS's "measurement unavailable" sentinel.
  std::array<double, 9> result{};
  for (size_t i=0; i<3; ++i) {
    for (size_t j=0; j<3; ++j) {
      for (size_t k=0; k<3; ++k) {
        for (size_t l=0; l<3; ++l) {
          result[3*i+j] += r[3*i+k]*input[3*k+l]*r[3*j+l]*scale*scale;
        }
      }
    }
  }
  return result;
}

inline void convert_imu(
  const sensor_msgs::msg::Imu & input, sensor_msgs::msg::Imu & raw,
  sensor_msgs::msg::Imu & slam, const Options & o)
{
  const auto a = rotate(o.rotation, {{input.linear_acceleration.x,
    input.linear_acceleration.y, input.linear_acceleration.z}});
  const auto w = rotate(o.rotation, {{input.angular_velocity.x,
    input.angular_velocity.y, input.angular_velocity.z}});
  if (!finite(a) || !finite(w)) {throw std::runtime_error("non-finite IMU sample");}
  raw = input;
  raw.header.frame_id = o.frame;
  raw.linear_acceleration.x = a[0]*o.acceleration_scale;
  raw.linear_acceleration.y = a[1]*o.acceleration_scale;
  raw.linear_acceleration.z = a[2]*o.acceleration_scale;
  raw.angular_velocity.x=w[0]; raw.angular_velocity.y=w[1]; raw.angular_velocity.z=w[2];
  raw.linear_acceleration_covariance = covariance(
    input.linear_acceleration_covariance, o.rotation, o.acceleration_scale);
  raw.angular_velocity_covariance = covariance(input.angular_velocity_covariance, o.rotation, 1.0);
  const auto & q = input.orientation;
  const auto & s = o.quaternion;
  const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (std::isfinite(norm) && norm > 1e-12) {
    raw.orientation.x=s[3]*q.x+s[0]*q.w+s[1]*q.z-s[2]*q.y;
    raw.orientation.y=s[3]*q.y-s[0]*q.z+s[1]*q.w+s[2]*q.x;
    raw.orientation.z=s[3]*q.z+s[0]*q.y-s[1]*q.x+s[2]*q.w;
    raw.orientation.w=s[3]*q.w-s[0]*q.x-s[1]*q.y-s[2]*q.z;
  } else {
    raw.orientation.x=raw.orientation.y=raw.orientation.z=0;
    raw.orientation.w=1;
    raw.orientation_covariance[0]=-1;
  }
  slam=raw;
  if (o.identity_orientation) {
    slam.orientation.x=slam.orientation.y=slam.orientation.z=0;
    slam.orientation.w=1;
    slam.orientation_covariance.fill(0);
    slam.orientation_covariance[0]=-1;  // Identity is an interface convention, not a measurement.
  }
}

inline size_t field_size(uint8_t datatype)
{
  switch (datatype) {
    case 1: case 2: return 1;
    case 3: case 4: return 2;
    case 5: case 6: case 7: return 4;
    case 8: return 8;
    default: throw std::runtime_error("unsupported PointField datatype");
  }
}

template<typename T> inline T load(const uint8_t * p, bool big)
{
  uint16_t one=1;
  const bool host_big=*reinterpret_cast<uint8_t *>(&one)==0;
  std::array<uint8_t, sizeof(T)> bytes;
  std::copy(p, p+sizeof(T), bytes.begin());
  if (big != host_big) {std::reverse(bytes.begin(), bytes.end());}
  T v;
  std::memcpy(&v, bytes.data(), sizeof(T));
  return v;
}

inline double number(const uint8_t * p, const sensor_msgs::msg::PointField & f, bool big)
{
  p += f.offset;
  switch (f.datatype) {
    case 1: return load<int8_t>(p, big);
    case 2: return load<uint8_t>(p, big);
    case 3: return load<int16_t>(p, big);
    case 4: return load<uint16_t>(p, big);
    case 5: return load<int32_t>(p, big);
    case 6: return load<uint32_t>(p, big);
    case 7: return load<float>(p, big);
    case 8: return load<double>(p, big);
    default: throw std::runtime_error("unsupported numeric field");
  }
}

template<typename T> inline void store_le(uint8_t * dest, T value)
{
  uint16_t one=1;
  const bool host_big=*reinterpret_cast<uint8_t *>(&one)==0;
  std::array<uint8_t, sizeof(T)> bytes;
  std::memcpy(bytes.data(), &value, sizeof(T));
  if (host_big) {std::reverse(bytes.begin(), bytes.end());}
  std::copy(bytes.begin(), bytes.end(), dest);
}

inline void convert_cloud(
  const sensor_msgs::msg::PointCloud2 & input, sensor_msgs::msg::PointCloud2 & output,
  const Options & o)
{
  using Field=sensor_msgs::msg::PointField;
  const Field * x=nullptr, * y=nullptr, * z=nullptr, * intensity=nullptr;
  const Field * ring=nullptr, * time=nullptr, * tag=nullptr;
  for (const auto & f : input.fields) {
    if (f.count < 1 || uint64_t(f.offset)+field_size(f.datatype)*uint64_t(f.count) > input.point_step) {
      throw std::runtime_error("PointField outside point_step");
    }
    if (f.name=="x") {x=&f;}
    if (f.name=="y") {y=&f;}
    if (f.name=="z") {z=&f;}
    if (f.name=="intensity") {intensity=&f;}
    if (f.name=="line" || (f.name=="ring" && !ring)) {ring=&f;}
    if (f.name=="timestamp" || (f.name=="time" && !time)) {time=&f;}
    if (f.name=="tag") {tag=&f;}
  }
  if (!x || !y || !z) {throw std::runtime_error("cloud needs x/y/z");}
  if (uint64_t(input.width)*input.point_step > input.row_step ||
    uint64_t(input.row_step)*input.height > input.data.size())
  {
    throw std::runtime_error("truncated or invalid PointCloud2 rows");
  }
  output=sensor_msgs::msg::PointCloud2();
  output.header=input.header;
  output.header.frame_id=o.frame;
  output.height=1;
  output.point_step=24;
  const char * names[]={"x", "y", "z", "intensity", "ring", "time"};
  const uint32_t offsets[]={0, 4, 8, 12, 16, 20};
  for (size_t k=0; k<6; ++k) {
    Field f; f.name=names[k]; f.offset=offsets[k]; f.count=1;
    f.datatype=k==4 ? Field::UINT16 : Field::FLOAT32;
    output.fields.push_back(f);
  }
  const uint64_t count=uint64_t(input.width)*input.height;
  if (count > std::numeric_limits<uint32_t>::max()/24) {
    throw std::runtime_error("cloud exceeds output row_step capacity");
  }
  output.data.resize(static_cast<size_t>(count)*24, 0);
  const double t0=(count && time && o.absolute_time) ?
    number(input.data.data(), *time, input.is_bigendian) : 0.0;
  size_t n=0;
  for (uint32_t row=0; row<input.height; ++row) {
    for (uint32_t col=0; col<input.width; ++col) {
      const uint8_t * p=input.data.data()+size_t(row)*input.row_step+size_t(col)*input.point_step;
      const Vector v=rotate(o.rotation, {{number(p,*x,input.is_bigendian),
        number(p,*y,input.is_bigendian), number(p,*z,input.is_bigendian)}});
      Vector t{{v[0]+o.translation[0],v[1]+o.translation[1],v[2]+o.translation[2]}};
      if (!finite(t)) {continue;}
      bool inside=o.filter_box;
      for (size_t k=0; k<3; ++k) {inside=inside && t[k]>o.box_min[k] && t[k]<o.box_max[k];}
      if (inside) {continue;}
      if (tag && o.filter_tags) {
        const auto value=static_cast<uint32_t>(number(p,*tag,input.is_bigendian)) & 0x30;
        if (value!=0 && value!=0x10) {continue;}
      }
      uint8_t * dest=output.data.data()+24*n++;
      for (size_t k=0; k<3; ++k) {store_le<float>(dest+4*k, static_cast<float>(t[k]));}
      const double reflectivity=intensity ? number(p,*intensity,input.is_bigendian) : 0;
      store_le<float>(dest+12, std::isfinite(reflectivity) ? static_cast<float>(reflectivity) : 0);
      const double line=ring ? number(p,*ring,input.is_bigendian) : 0;
      store_le<uint16_t>(dest+16, std::isfinite(line) ?
        static_cast<uint16_t>(std::max(0.0,std::min(65535.0,line))) : 0);
      const double delta=time ? (number(p,*time,input.is_bigendian)-t0)*o.time_scale_to_ms : 0;
      store_le<float>(dest+20, std::isfinite(delta) ? static_cast<float>(std::max(0.0,delta)) : 0);
    }
  }
  output.width=static_cast<uint32_t>(n);
  output.row_step=output.width*24;
  output.data.resize(n*24);
  output.is_bigendian=false;
  output.is_dense=true;
}
}  // namespace mid360_native_adapter
