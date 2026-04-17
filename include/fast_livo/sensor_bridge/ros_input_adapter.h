#ifndef FAST_LIVO_SENSOR_BRIDGE_ROS_INPUT_ADAPTER_H
#define FAST_LIVO_SENSOR_BRIDGE_ROS_INPUT_ADAPTER_H

#include "fast_livo/data_contract/imu_packet.h"
#include "fast_livo/data_contract/lidar_frame.h"
#include "fast_livo/data_contract/timestamps.h"
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>

namespace fast_livo::sensor_bridge
{
struct PointCloud2ContractConfig
{
  std::string x_field = "x";
  std::string y_field = "y";
  std::string z_field = "z";
  std::string intensity_field = "intensity";
  std::string timestamp_field = "timestamp";
  std::string roi_field = "roi_index";
  std::string row_field = "row_pos";
  std::string col_field = "col_pos";
  double timestamp_scale_to_ms = 0.0;
  bool timestamp_is_relative = false;
  std::size_t point_filter_num = 1;
  double blind_range_squared = 0.0;
};

struct PointTimeAssessment
{
  data_contract::TimestampUnit timestamp_unit = data_contract::TimestampUnit::kUnknown;
  bool layout_valid = false;
  bool valid = false;
  bool monotonic = true;
  bool has_invalid = false;
  bool point_time_is_relative = false;
  bool used_absolute = false;
  std::size_t accepted_point_count = 0;
  std::size_t invalid_point_count = 0;
  std::size_t out_of_order_count = 0;
  double raw_min = 0.0;
  double raw_max = 0.0;
  double observed_span_ms = 0.0;
};

double TimestampUnitToMsScale(const std::string &unit_name);
data_contract::TimestampUnit ParseTimestampUnitName(const std::string &unit_name);
data_contract::TimestampUnit TimestampUnitFromMsScale(double scale_to_ms);
PointTimeAssessment AssessPointCloud2PointTimes(
    const sensor_msgs::msg::PointCloud2 &msg,
    const PointCloud2ContractConfig &config,
    data_contract::TimestampUnit timestamp_unit);

data_contract::LidarFrame BuildLidarFrameFromPointCloud2(
    const sensor_msgs::msg::PointCloud2 &msg,
    const PointCloud2ContractConfig &config,
    data_contract::TimestampUnit timestamp_unit);

data_contract::ImuPacket BuildImuPacketFromImu(const sensor_msgs::msg::Imu &msg);

std::string SummarizePointCloud2Layout(
    const sensor_msgs::msg::PointCloud2 &msg,
    const PointCloud2ContractConfig &config);
} // namespace fast_livo::sensor_bridge

#endif
