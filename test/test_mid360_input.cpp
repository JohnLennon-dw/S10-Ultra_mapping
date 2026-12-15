#include "preprocess.h"
#include "fast_livo/sensor_bridge/mid360_pointcloud2.h"
#include <gtest/gtest.h>
#include <cstring>

namespace {
using F=sensor_msgs::msg::PointField;
template<class T> void put(std::vector<uint8_t>& b, size_t offset, T v)
{ std::memcpy(b.data()+offset,&v,sizeof(T)); }
sensor_msgs::msg::PointCloud2 cloud()
{
  sensor_msgs::msg::PointCloud2 m;
  m.header.stamp.sec=100; m.header.stamp.nanosec=100;
  m.width=3; m.height=1; m.point_step=26; m.row_step=78;
  m.data.resize(78);
  auto add=[&](const char *name,uint32_t off,uint8_t type) {
    F f; f.name=name; f.offset=off; f.datatype=type; f.count=1; m.fields.push_back(f);
  };
  add("x",0,F::FLOAT32); add("y",4,F::FLOAT32); add("z",8,F::FLOAT32);
  add("intensity",12,F::FLOAT32); add("tag",16,F::UINT8); add("line",17,F::UINT8);
  add("timestamp",18,F::FLOAT64);
  const double ts[]={100000000000.0,100090000000.0,100040000000.0};
  for(size_t j=0;j<3;++j) {
    put(m.data,j*26,1.f+float(j)); put(m.data,j*26+12,42.f);
    put(m.data,j*26+16,uint8_t(0)); put(m.data,j*26+17,uint8_t(j));
    put(m.data,j*26+18,ts[j]);
  }
  return m;
}
}
TEST(Mid360Input, PreservesOffsetsAndSortsRetainedPoints)
{
  auto m=cloud(); auto msg=std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  std::string error;
  ASSERT_TRUE(fast_livo::sensor_bridge::ConvertMid360PointCloud2(m,*msg,error)) << error;
  ASSERT_EQ(msg->point_num,3u);
  EXPECT_EQ(msg->header.stamp.nanosec,0u);
  EXPECT_EQ(msg->points[1].offset_time,90000000u);
  EXPECT_EQ(msg->points[2].offset_time,40000000u);
  EXPECT_EQ(msg->points[0].reflectivity,42u);
  auto prep=std::make_unique<Preprocess>();
  prep->N_SCANS=4; prep->set(false,MID360_POINTCLOUD2,0.5,1);
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  prep->process(msg,out);
  ASSERT_EQ(out->size(),3u);
  EXPECT_FLOAT_EQ(out->points[0].curvature,0.f);
  EXPECT_FLOAT_EQ(out->points[1].curvature,40.f);
  EXPECT_FLOAT_EQ(out->points[2].curvature,90.f);
  EXPECT_FLOAT_EQ(out->points[1].x,3.f);
}
TEST(Mid360Input, RejectsMalformedLayout)
{
  auto m=cloud(); livox_ros_driver2::msg::CustomMsg out; std::string error;
  m.data.pop_back();
  EXPECT_FALSE(fast_livo::sensor_bridge::ConvertMid360PointCloud2(m,out,error));
  m=cloud(); m.fields.back().datatype=F::FLOAT32;
  EXPECT_FALSE(fast_livo::sensor_bridge::ConvertMid360PointCloud2(m,out,error));
  m=cloud(); put(m.data,18,1.0);
  EXPECT_FALSE(fast_livo::sensor_bridge::ConvertMid360PointCloud2(m,out,error));
}
TEST(Mid360Input, RejectsFeatureModeAndCountMismatch)
{
  auto prep=std::make_unique<Preprocess>();
  prep->N_SCANS=4;
  EXPECT_THROW(prep->set(true,MID360_CUSTOM,0.5,1),std::invalid_argument);
  prep->set(false,MID360_CUSTOM,0.5,1);
  auto msg=std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  msg->point_num=10;
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  prep->process(msg,out);
  EXPECT_TRUE(out->empty());
}
