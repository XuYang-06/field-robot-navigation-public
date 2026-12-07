#include <gtest/gtest.h>
#include "mid360_native_adapter/conversion.hpp"

namespace native = mid360_native_adapter;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

static Cloud input_cloud()
{
  Cloud c;
  c.header.stamp.sec=123;
  c.header.stamp.nanosec=456;
  c.header.frame_id="livox_frame";
  c.height=1;c.width=3;c.point_step=32;c.row_step=96;c.data.resize(96,0);
  const char * names[]={"x","y","z","intensity","tag","line","timestamp"};
  const uint32_t offsets[]={0,4,8,12,16,17,24};
  const uint8_t types[]={7,7,7,7,2,2,8};
  for (size_t k=0;k<7;++k) {
    Field f;f.name=names[k];f.offset=offsets[k];f.datatype=types[k];f.count=1;c.fields.push_back(f);
  }
  for (size_t k=0;k<3;++k) {
    auto p=c.data.data()+32*k;
    native::store_le<float>(p,static_cast<float>(k+1));
    native::store_le<float>(p+4,2.0f);
    native::store_le<float>(p+8,-0.5f);
    native::store_le<float>(p+12,15.0f);
    p[17]=3;
    native::store_le<double>(p+24,1000000000000.0+k*1000000.0);
  }
  return c;
}

TEST(Imu, SiScaleRotationCovarianceAndStamp)
{
  native::Options o;native::set_rpy(o,0,0,3.141592653589793/2);
  sensor_msgs::msg::Imu in,raw,slam;
  in.header.stamp.sec=77;in.header.stamp.nanosec=88;
  in.linear_acceleration.x=1;in.angular_velocity.x=2;
  in.linear_acceleration_covariance[0]=.01;
  native::convert_imu(in,raw,slam,o);
  EXPECT_NEAR(slam.linear_acceleration.x,0,1e-12);
  EXPECT_NEAR(slam.linear_acceleration.y,9.81,1e-12);
  EXPECT_NEAR(slam.angular_velocity.y,2,1e-12);
  EXPECT_NEAR(slam.linear_acceleration_covariance[4],.01*9.81*9.81,1e-12);
  EXPECT_EQ(slam.header.stamp,in.header.stamp);
  EXPECT_EQ(raw.header.stamp,in.header.stamp);
  EXPECT_EQ(slam.orientation.w,1);
  EXPECT_EQ(slam.orientation_covariance[0],-1);
}

TEST(Imu, RejectNanAndPreserveUnknownCovariance)
{
  native::Options o;sensor_msgs::msg::Imu in,raw,slam;
  in.linear_acceleration_covariance[0]=-1;
  native::convert_imu(in,raw,slam,o);
  EXPECT_EQ(raw.linear_acceleration_covariance[0],-1);
  in.linear_acceleration.z=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(native::convert_imu(in,raw,slam,o),std::runtime_error);
}

TEST(Cloud, LayoutMillisecondTimeAndExtrinsics)
{
  auto in=input_cloud();Cloud out;native::Options o;o.translation={{.1,.2,.3}};
  native::convert_cloud(in,out,o);
  EXPECT_EQ(out.width,3u);EXPECT_EQ(out.point_step,24u);EXPECT_EQ(out.row_step,72u);
  EXPECT_EQ(out.header.stamp,in.header.stamp);EXPECT_EQ(out.header.frame_id,"body");
  EXPECT_FALSE(out.is_bigendian);
  EXPECT_NEAR(native::load<float>(out.data.data(),false),1.1,1e-6);
  EXPECT_NEAR(native::load<float>(out.data.data()+4,false),2.2,1e-6);
  EXPECT_NEAR(native::load<float>(out.data.data()+8,false),-.2,1e-6);
  EXPECT_FLOAT_EQ(native::load<float>(out.data.data()+24+20,false),1.0f);
  EXPECT_EQ(native::load<uint16_t>(out.data.data()+16,false),3u);
}

TEST(Cloud, TagsSelfBoxAndInvalidCoordinates)
{
  auto in=input_cloud();Cloud out;native::Options o;
  in.data[32+16]=0x20;
  native::store_le<float>(in.data.data()+64,std::numeric_limits<float>::quiet_NaN());
  native::convert_cloud(in,out,o);EXPECT_EQ(out.width,1u);
  native::store_le<float>(in.data.data(),0);
  native::store_le<float>(in.data.data()+4,0);
  native::store_le<float>(in.data.data()+8,0);
  native::convert_cloud(in,out,o);EXPECT_EQ(out.width,0u);
}

TEST(Cloud, RejectMalformedAndHandlePaddedRows)
{
  auto in=input_cloud();Cloud out;native::Options o;
  auto bad=in;bad.data.resize(10);
  EXPECT_THROW(native::convert_cloud(bad,out,o),std::runtime_error);
  bad=in;bad.fields[0].offset=100;
  EXPECT_THROW(native::convert_cloud(bad,out,o),std::runtime_error);
  // Three rows, one point each, padded to 40 bytes.
  in.height=3;in.width=1;in.row_step=40;
  auto packed=in.data;in.data.assign(120,0);
  for(size_t i=0;i<3;++i) {std::copy(packed.begin()+32*i,packed.begin()+32*(i+1),in.data.begin()+40*i);}
  native::convert_cloud(in,out,o);EXPECT_EQ(out.width,3u);
  EXPECT_FLOAT_EQ(native::load<float>(out.data.data()+2*24+20,false),2.0f);
}

TEST(Cloud, BigEndianFields)
{
  auto in=input_cloud();Cloud out;native::Options o;
  for(size_t i=0;i<3;++i) {
    for(const auto & f : in.fields) {
      auto start=in.data.begin()+32*i+f.offset;
      std::reverse(start,start+native::field_size(f.datatype));
    }
  }
  in.is_bigendian=true;
  native::convert_cloud(in,out,o);
  EXPECT_EQ(out.width,3u);
  EXPECT_FLOAT_EQ(native::load<float>(out.data.data(),false),1.0f);
  EXPECT_FLOAT_EQ(native::load<float>(out.data.data()+24+20,false),1.0f);
}
