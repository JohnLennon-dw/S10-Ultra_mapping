#include "fast_livo/sensor_bridge/ros_input_adapter.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>

namespace
{
using fast_livo::data_contract::LidarFrame;
using fast_livo::data_contract::LidarPoint;
using fast_livo::data_contract::TimestampUnit;

std::string toLowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

const char *pointFieldDatatypeName(uint8_t datatype)
{
  using PointField = sensor_msgs::msg::PointField;
  switch (datatype)
  {
  case PointField::INT8:
    return "INT8";
  case PointField::UINT8:
    return "UINT8";
  case PointField::INT16:
    return "INT16";
  case PointField::UINT16:
    return "UINT16";
  case PointField::INT32:
    return "INT32";
  case PointField::UINT32:
    return "UINT32";
  case PointField::FLOAT32:
    return "FLOAT32";
  case PointField::FLOAT64:
    return "FLOAT64";
  default:
    return "UNKNOWN";
  }
}

const sensor_msgs::msg::PointField *findPointCloud2Field(
    const sensor_msgs::msg::PointCloud2 &msg,
    const std::string &name)
{
  if (name.empty()) return nullptr;
  for (const auto &field : msg.fields)
  {
    if (field.name == name) return &field;
  }
  return nullptr;
}

bool pointFieldPointerAt(const sensor_msgs::msg::PointCloud2 &msg,
                         const sensor_msgs::msg::PointField &field,
                         std::size_t point_index,
                         const uint8_t **field_ptr)
{
  if (msg.width == 0 || msg.point_step == 0) return false;
  const std::size_t row = point_index / static_cast<std::size_t>(msg.width);
  const std::size_t col = point_index % static_cast<std::size_t>(msg.width);
  const std::size_t point_offset = row * static_cast<std::size_t>(msg.row_step) +
                                   col * static_cast<std::size_t>(msg.point_step) +
                                   static_cast<std::size_t>(field.offset);
  if (point_offset >= msg.data.size()) return false;
  *field_ptr = msg.data.data() + point_offset;
  return true;
}

bool readPointFieldAsDouble(const sensor_msgs::msg::PointCloud2 &msg,
                            const sensor_msgs::msg::PointField &field,
                            std::size_t point_index,
                            double *value)
{
  const uint8_t *field_ptr = nullptr;
  if (!pointFieldPointerAt(msg, field, point_index, &field_ptr)) return false;

  switch (field.datatype)
  {
  case sensor_msgs::msg::PointField::INT8:
  {
    int8_t raw_value = 0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::UINT8:
  {
    uint8_t raw_value = 0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::INT16:
  {
    int16_t raw_value = 0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::UINT16:
  {
    uint16_t raw_value = 0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::INT32:
  {
    int32_t raw_value = 0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::UINT32:
  {
    uint32_t raw_value = 0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::FLOAT32:
  {
    float raw_value = 0.0F;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = static_cast<double>(raw_value);
    return true;
  }
  case sensor_msgs::msg::PointField::FLOAT64:
  {
    double raw_value = 0.0;
    std::memcpy(&raw_value, field_ptr, sizeof(raw_value));
    *value = raw_value;
    return true;
  }
  default:
    return false;
  }
}

bool readPointFieldAsUInt16(const sensor_msgs::msg::PointCloud2 &msg,
                            const sensor_msgs::msg::PointField &field,
                            std::size_t point_index,
                            std::uint16_t *value)
{
  double raw_value = 0.0;
  if (!readPointFieldAsDouble(msg, field, point_index, &raw_value)) return false;
  if (!std::isfinite(raw_value) ||
      raw_value < 0.0 ||
      raw_value > static_cast<double>(std::numeric_limits<std::uint16_t>::max()))
  {
    return false;
  }
  *value = static_cast<std::uint16_t>(raw_value);
  return true;
}

bool readPointFieldAsUInt8(const sensor_msgs::msg::PointCloud2 &msg,
                           const sensor_msgs::msg::PointField &field,
                           std::size_t point_index,
                           std::uint8_t *value)
{
  double raw_value = 0.0;
  if (!readPointFieldAsDouble(msg, field, point_index, &raw_value)) return false;
  if (!std::isfinite(raw_value) ||
      raw_value < 0.0 ||
      raw_value > static_cast<double>(std::numeric_limits<std::uint8_t>::max()))
  {
    return false;
  }
  *value = static_cast<std::uint8_t>(raw_value);
  return true;
}

std::string findSuggestedFieldName(const sensor_msgs::msg::PointCloud2 &msg,
                                   const std::string &configured_name,
                                   std::initializer_list<const char *> candidates)
{
  if (!configured_name.empty() && findPointCloud2Field(msg, configured_name) != nullptr) return configured_name;
  for (const char *candidate : candidates)
  {
    if (findPointCloud2Field(msg, candidate) != nullptr) return candidate;
  }
  return configured_name;
}

void appendFieldMatchStatus(std::ostringstream &oss,
                            const sensor_msgs::msg::PointCloud2 &msg,
                            const std::string &label,
                            const std::string &configured_name,
                            const std::string &suggested_name)
{
  oss << "\n    " << label << ": ";
  if (configured_name.empty())
  {
    oss << "<disabled> [DISABLED]";
    if (!suggested_name.empty()) oss << ", candidate=" << suggested_name;
    return;
  }

  const bool hit = findPointCloud2Field(msg, configured_name) != nullptr;
  oss << configured_name << " [" << (hit ? "HIT" : "MISS") << "]";
  if (!hit && !suggested_name.empty() && suggested_name != configured_name)
  {
    oss << ", candidate=" << suggested_name;
  }
}
} // namespace

namespace fast_livo::sensor_bridge
{
double TimestampUnitToMsScale(const std::string &unit_name)
{
  const std::string normalized = toLowerCopy(unit_name);
  if (normalized == "s" || normalized == "sec" || normalized == "second" || normalized == "seconds") return 1e3;
  if (normalized == "ms" || normalized == "millisecond" || normalized == "milliseconds") return 1.0;
  if (normalized == "us" || normalized == "microsecond" || normalized == "microseconds") return 1e-3;
  if (normalized == "ns" || normalized == "nanosecond" || normalized == "nanoseconds") return 1e-6;
  return -1.0;
}

TimestampUnit ParseTimestampUnitName(const std::string &unit_name)
{
  const std::string normalized = toLowerCopy(unit_name);
  if (normalized == "s" || normalized == "sec" || normalized == "second" || normalized == "seconds") return TimestampUnit::kSeconds;
  if (normalized == "ms" || normalized == "millisecond" || normalized == "milliseconds") return TimestampUnit::kMilliseconds;
  if (normalized == "us" || normalized == "microsecond" || normalized == "microseconds") return TimestampUnit::kMicroseconds;
  if (normalized == "ns" || normalized == "nanosecond" || normalized == "nanoseconds") return TimestampUnit::kNanoseconds;
  return TimestampUnit::kUnknown;
}

TimestampUnit TimestampUnitFromMsScale(const double scale_to_ms)
{
  constexpr double kTolerance = 1e-12;
  if (std::fabs(scale_to_ms - 1.0e3) < kTolerance) return TimestampUnit::kSeconds;
  if (std::fabs(scale_to_ms - 1.0) < kTolerance) return TimestampUnit::kMilliseconds;
  if (std::fabs(scale_to_ms - 1.0e-3) < kTolerance) return TimestampUnit::kMicroseconds;
  if (std::fabs(scale_to_ms - 1.0e-6) < kTolerance) return TimestampUnit::kNanoseconds;
  return TimestampUnit::kUnknown;
}

PointTimeAssessment AssessPointCloud2PointTimes(const sensor_msgs::msg::PointCloud2 &msg,
                                                const PointCloud2ContractConfig &config,
                                                const TimestampUnit timestamp_unit)
{
  PointTimeAssessment assessment;
  assessment.timestamp_unit = timestamp_unit;
  assessment.point_time_is_relative = config.timestamp_is_relative;
  assessment.used_absolute = !config.timestamp_is_relative;

  const auto *x_field = findPointCloud2Field(msg, config.x_field);
  const auto *y_field = findPointCloud2Field(msg, config.y_field);
  const auto *z_field = findPointCloud2Field(msg, config.z_field);
  const auto *timestamp_field = findPointCloud2Field(msg, config.timestamp_field);
  const std::size_t point_count = static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  const std::size_t point_filter_num = config.point_filter_num > 0 ? config.point_filter_num : 1;

  if (msg.is_bigendian ||
      x_field == nullptr ||
      y_field == nullptr ||
      z_field == nullptr ||
      timestamp_field == nullptr ||
      msg.point_step == 0 ||
      (point_count > 0 && msg.data.size() < point_count * static_cast<std::size_t>(msg.point_step)))
  {
    assessment.layout_valid = false;
    assessment.has_invalid = true;
    return assessment;
  }

  assessment.layout_valid = true;
  double previous_time = 0.0;
  bool has_previous_time = false;

  for (std::size_t point_index = 0; point_index < point_count; ++point_index)
  {
    if ((point_index % point_filter_num) != 0) continue;

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double point_time = 0.0;
    if (!readPointFieldAsDouble(msg, *x_field, point_index, &x) ||
        !readPointFieldAsDouble(msg, *y_field, point_index, &y) ||
        !readPointFieldAsDouble(msg, *z_field, point_index, &z) ||
        !readPointFieldAsDouble(msg, *timestamp_field, point_index, &point_time))
    {
      assessment.layout_valid = false;
      assessment.has_invalid = true;
      return assessment;
    }

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    const double range_sq = x * x + y * y + z * z;
    if (range_sq < config.blind_range_squared) continue;

    if (!std::isfinite(point_time))
    {
      ++assessment.invalid_point_count;
      assessment.has_invalid = true;
      continue;
    }

    if (assessment.accepted_point_count == 0)
    {
      assessment.raw_min = point_time;
      assessment.raw_max = point_time;
    }
    else
    {
      assessment.raw_min = std::min(assessment.raw_min, point_time);
      assessment.raw_max = std::max(assessment.raw_max, point_time);
      if (has_previous_time && point_time < previous_time)
      {
        assessment.monotonic = false;
        ++assessment.out_of_order_count;
      }
    }

    previous_time = point_time;
    has_previous_time = true;
    ++assessment.accepted_point_count;
  }

  if (assessment.accepted_point_count > 0)
  {
    if (assessment.point_time_is_relative)
    {
      assessment.observed_span_ms = std::max(0.0, assessment.raw_max) * config.timestamp_scale_to_ms;
    }
    else
    {
      assessment.observed_span_ms = (assessment.raw_max - assessment.raw_min) * config.timestamp_scale_to_ms;
    }
  }

  assessment.valid =
      assessment.layout_valid &&
      timestamp_unit != TimestampUnit::kUnknown &&
      assessment.accepted_point_count > 0;
  assessment.has_invalid = assessment.has_invalid || assessment.invalid_point_count > 0;
  return assessment;
}

LidarFrame BuildLidarFrameFromPointCloud2(const sensor_msgs::msg::PointCloud2 &msg,
                                          const PointCloud2ContractConfig &config,
                                          const TimestampUnit timestamp_unit)
{
  LidarFrame frame;
  frame.header_time_ns = msg.header.stamp.nanosec + static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL;
  frame.source_frame_id = msg.header.frame_id;
  frame.original_point_unit = timestamp_unit;
  frame.point_time_is_relative = config.timestamp_is_relative;
  frame.point_time_was_reordered = false;

  const auto *x_field = findPointCloud2Field(msg, config.x_field);
  const auto *y_field = findPointCloud2Field(msg, config.y_field);
  const auto *z_field = findPointCloud2Field(msg, config.z_field);
  const auto *intensity_field = findPointCloud2Field(msg, config.intensity_field);
  const auto *timestamp_field = findPointCloud2Field(msg, config.timestamp_field);
  const auto *roi_field = findPointCloud2Field(msg, config.roi_field);
  const auto *row_field = findPointCloud2Field(msg, config.row_field);
  const auto *col_field = findPointCloud2Field(msg, config.col_field);

  const std::size_t point_count = static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  frame.points.reserve(point_count);
  for (std::size_t point_index = 0; point_index < point_count; ++point_index)
  {
    LidarPoint point;
    double numeric_value = 0.0;
    if (x_field != nullptr && readPointFieldAsDouble(msg, *x_field, point_index, &numeric_value)) point.x = static_cast<float>(numeric_value);
    if (y_field != nullptr && readPointFieldAsDouble(msg, *y_field, point_index, &numeric_value)) point.y = static_cast<float>(numeric_value);
    if (z_field != nullptr && readPointFieldAsDouble(msg, *z_field, point_index, &numeric_value)) point.z = static_cast<float>(numeric_value);
    if (intensity_field != nullptr && readPointFieldAsDouble(msg, *intensity_field, point_index, &numeric_value)) point.intensity = static_cast<float>(numeric_value);

    point.roi = 0;
    point.row = row_field != nullptr ? static_cast<std::uint16_t>(0) : static_cast<std::uint16_t>(point_index / std::max<std::size_t>(1, msg.width));
    point.col = col_field != nullptr ? static_cast<std::uint16_t>(0) : static_cast<std::uint16_t>(point_index % std::max<std::size_t>(1, msg.width));
    if (roi_field != nullptr) readPointFieldAsUInt8(msg, *roi_field, point_index, &point.roi);
    if (row_field != nullptr) readPointFieldAsUInt16(msg, *row_field, point_index, &point.row);
    if (col_field != nullptr) readPointFieldAsUInt16(msg, *col_field, point_index, &point.col);

    point.time_is_valid = false;
    if (timestamp_field != nullptr &&
        timestamp_unit != TimestampUnit::kUnknown &&
        readPointFieldAsDouble(msg, *timestamp_field, point_index, &numeric_value) &&
        std::isfinite(numeric_value))
    {
      point.point_time_ns = fast_livo::data_contract::ToNanoseconds(numeric_value, timestamp_unit);
      point.time_is_valid = true;
    }

    frame.points.push_back(point);
  }

  return frame;
}

fast_livo::data_contract::ImuPacket BuildImuPacketFromImu(const sensor_msgs::msg::Imu &msg)
{
  fast_livo::data_contract::ImuPacket packet;
  packet.stamp_ns = msg.header.stamp.nanosec + static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL;
  packet.angular_velocity_xyz[0] = msg.angular_velocity.x;
  packet.angular_velocity_xyz[1] = msg.angular_velocity.y;
  packet.angular_velocity_xyz[2] = msg.angular_velocity.z;
  packet.linear_acceleration_xyz[0] = msg.linear_acceleration.x;
  packet.linear_acceleration_xyz[1] = msg.linear_acceleration.y;
  packet.linear_acceleration_xyz[2] = msg.linear_acceleration.z;
  packet.is_time_valid = packet.stamp_ns > 0;
  return packet;
}

std::string SummarizePointCloud2Layout(const sensor_msgs::msg::PointCloud2 &msg,
                                       const PointCloud2ContractConfig &config)
{
  const std::string suggested_x = findSuggestedFieldName(msg, config.x_field, {"x"});
  const std::string suggested_y = findSuggestedFieldName(msg, config.y_field, {"y"});
  const std::string suggested_z = findSuggestedFieldName(msg, config.z_field, {"z"});
  const std::string suggested_intensity =
      findSuggestedFieldName(msg, config.intensity_field, {"intensity", "reflectivity", "reflectance", "i", "amp", "amplitude"});
  const std::string suggested_timestamp =
      findSuggestedFieldName(msg, config.timestamp_field, {"timestamp", "time", "t", "offset_time", "stamp", "ts"});
  const std::string suggested_roi =
      findSuggestedFieldName(msg, config.roi_field, {"roi_index", "roi", "roi_id"});
  const std::string suggested_row =
      findSuggestedFieldName(msg, config.row_field, {"row_pos", "row"});
  const std::string suggested_col =
      findSuggestedFieldName(msg, config.col_field, {"col_pos", "col"});

  std::ostringstream oss;
  oss << "Detected PointCloud2 layout (logged once)\n";
  oss << "  frame_id=" << msg.header.frame_id
      << ", width=" << msg.width
      << ", height=" << msg.height
      << ", point_step=" << msg.point_step
      << ", row_step=" << msg.row_step
      << ", is_bigendian=" << (msg.is_bigendian ? "true" : "false")
      << ", is_dense=" << (msg.is_dense ? "true" : "false") << "\n";
  oss << "  configured mapping: x=" << config.x_field
      << ", y=" << config.y_field
      << ", z=" << config.z_field
      << ", intensity=" << (config.intensity_field.empty() ? "<disabled>" : config.intensity_field)
      << ", timestamp=" << config.timestamp_field
      << ", roi=" << (config.roi_field.empty() ? "<disabled>" : config.roi_field)
      << ", row=" << (config.row_field.empty() ? "<disabled>" : config.row_field)
      << ", col=" << (config.col_field.empty() ? "<disabled>" : config.col_field)
      << ", scale_to_ms=" << config.timestamp_scale_to_ms
      << ", timestamp_is_relative=" << (config.timestamp_is_relative ? "true" : "false") << "\n";
  oss << "  mapping status:";
  appendFieldMatchStatus(oss, msg, "x", config.x_field, suggested_x);
  appendFieldMatchStatus(oss, msg, "y", config.y_field, suggested_y);
  appendFieldMatchStatus(oss, msg, "z", config.z_field, suggested_z);
  appendFieldMatchStatus(oss, msg, "intensity", config.intensity_field, suggested_intensity);
  appendFieldMatchStatus(oss, msg, "timestamp", config.timestamp_field, suggested_timestamp);
  appendFieldMatchStatus(oss, msg, "roi", config.roi_field, suggested_roi);
  appendFieldMatchStatus(oss, msg, "row", config.row_field, suggested_row);
  appendFieldMatchStatus(oss, msg, "col", config.col_field, suggested_col);
  oss << "\n";
  oss << "  fields:";
  if (msg.fields.empty())
  {
    oss << " <none>";
  }
  for (std::size_t i = 0; i < msg.fields.size(); ++i)
  {
    const auto &field = msg.fields[i];
    oss << "\n"
        << "    [" << i << "] "
        << "name=" << field.name
        << ", offset=" << field.offset
        << ", datatype=" << pointFieldDatatypeName(field.datatype)
        << "(" << static_cast<int>(field.datatype) << ")"
        << ", count=" << field.count;
  }
  oss << "\n";
  oss << "  suggested YAML:";
  oss << "\n    preprocess:";
  oss << "\n      pointcloud2:";
  oss << "\n        x_field: \"" << suggested_x << "\"";
  oss << "\n        y_field: \"" << suggested_y << "\"";
  oss << "\n        z_field: \"" << suggested_z << "\"";
  if (!suggested_intensity.empty())
  {
    oss << "\n        intensity_field: \"" << suggested_intensity << "\"";
  }
  else
  {
    oss << "\n        intensity_field: \"\"";
  }
  oss << "\n        timestamp_field: \"" << suggested_timestamp << "\"";
  oss << "\n        roi_field: \"" << suggested_roi << "\"";
  oss << "\n        row_field: \"" << suggested_row << "\"";
  oss << "\n        col_field: \"" << suggested_col << "\"";
  oss << "\n        timestamp_unit: \"<keep-or-check>\"";
  oss << "\n        timestamp_scale_to_ms: " << config.timestamp_scale_to_ms;
  oss << "\n        timestamp_is_relative: " << (config.timestamp_is_relative ? "true" : "false");
  return oss.str();
}
} // namespace fast_livo::sensor_bridge
