#ifndef FAST_LIVO_TEST_POINTCLOUD2_TEST_UTILS_H_
#define FAST_LIVO_TEST_POINTCLOUD2_TEST_UTILS_H_

#include <algorithm>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <cstring>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace fast_livo::test
{

inline std::uint32_t PointFieldSize(const std::uint8_t datatype)
{
  using sensor_msgs::msg::PointField;
  switch (datatype)
  {
  case PointField::INT8:
  case PointField::UINT8:
    return 1;
  case PointField::INT16:
  case PointField::UINT16:
    return 2;
  case PointField::INT32:
  case PointField::UINT32:
  case PointField::FLOAT32:
    return 4;
  case PointField::FLOAT64:
    return 8;
  default:
    return 0;
  }
}

inline sensor_msgs::msg::PointField MakeField(const std::string &name,
                                              const std::uint32_t offset,
                                              const std::uint8_t datatype,
                                              const std::uint32_t count = 1)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = count;
  return field;
}

inline std::uint32_t ComputePointStep(const std::vector<sensor_msgs::msg::PointField> &fields)
{
  std::uint32_t point_step = 0;
  for (const auto &field : fields)
  {
    point_step = std::max(point_step, field.offset + PointFieldSize(field.datatype) * field.count);
  }
  return point_step;
}

inline sensor_msgs::msg::PointCloud2 MakePointCloud2(const std::vector<sensor_msgs::msg::PointField> &fields,
                                                     const std::size_t point_count,
                                                     const std::uint32_t point_step = 0)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = "mrdvs_tof";
  msg.height = 1;
  msg.width = static_cast<std::uint32_t>(point_count);
  msg.fields = fields;
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.point_step = point_step > 0 ? point_step : ComputePointStep(fields);
  msg.row_step = msg.point_step * msg.width;
  msg.data.assign(static_cast<std::size_t>(msg.row_step), 0U);
  return msg;
}

inline const sensor_msgs::msg::PointField *FindField(const sensor_msgs::msg::PointCloud2 &msg,
                                                     const std::string &name)
{
  for (const auto &field : msg.fields)
  {
    if (field.name == name) return &field;
  }
  return nullptr;
}

template <typename T>
inline void WritePointValue(sensor_msgs::msg::PointCloud2 &msg,
                            const std::size_t point_index,
                            const std::uint32_t offset,
                            const T &value)
{
  const std::size_t byte_offset =
      point_index * static_cast<std::size_t>(msg.point_step) + static_cast<std::size_t>(offset);
  if (byte_offset + sizeof(T) > msg.data.size())
  {
    throw std::out_of_range("point field write exceeds PointCloud2 buffer");
  }
  std::memcpy(msg.data.data() + byte_offset, &value, sizeof(T));
}

inline sensor_msgs::msg::PointCloud2 MakeS10PointCloud2(const std::size_t point_count,
                                                        const bool include_timestamp = true,
                                                        const bool include_row_col = true,
                                                        const bool reorder_fields = false,
                                                        const std::uint8_t timestamp_datatype = sensor_msgs::msg::PointField::FLOAT64)
{
  using sensor_msgs::msg::PointField;
  std::vector<PointField> fields;
  if (!reorder_fields)
  {
    fields.push_back(MakeField("x", 0, PointField::FLOAT32));
    fields.push_back(MakeField("y", 4, PointField::FLOAT32));
    fields.push_back(MakeField("z", 8, PointField::FLOAT32));
    fields.push_back(MakeField("intensity", 16, PointField::UINT32));
    if (include_timestamp) fields.push_back(MakeField("timestamp", 24, timestamp_datatype));
    if (include_row_col)
    {
      fields.push_back(MakeField("row_pos", 32, PointField::UINT16));
      fields.push_back(MakeField("col_pos", 34, PointField::UINT16));
    }
  }
  else
  {
    if (include_row_col)
    {
      fields.push_back(MakeField("col_pos", 34, PointField::UINT16));
      fields.push_back(MakeField("row_pos", 32, PointField::UINT16));
    }
    if (include_timestamp) fields.push_back(MakeField("timestamp", 24, timestamp_datatype));
    fields.push_back(MakeField("intensity", 16, PointField::UINT32));
    fields.push_back(MakeField("z", 8, PointField::FLOAT32));
    fields.push_back(MakeField("x", 0, PointField::FLOAT32));
    fields.push_back(MakeField("y", 4, PointField::FLOAT32));
  }

  return MakePointCloud2(fields, point_count, 48);
}

inline void PopulateS10Point(sensor_msgs::msg::PointCloud2 &msg,
                             const std::size_t point_index,
                             const float x,
                             const float y,
                             const float z,
                             const std::uint32_t intensity,
                             const double timestamp,
                             const std::uint16_t row,
                             const std::uint16_t col,
                             const bool has_timestamp = true,
                             const bool has_row_col = true)
{
  WritePointValue(msg, point_index, 0U, x);
  WritePointValue(msg, point_index, 4U, y);
  WritePointValue(msg, point_index, 8U, z);
  WritePointValue(msg, point_index, 16U, intensity);
  if (has_timestamp)
  {
    const auto *timestamp_field = FindField(msg, "timestamp");
    if (timestamp_field == nullptr)
    {
      throw std::invalid_argument("timestamp field not found in PointCloud2");
    }

    switch (timestamp_field->datatype)
    {
    case sensor_msgs::msg::PointField::FLOAT64:
      WritePointValue(msg, point_index, timestamp_field->offset, timestamp);
      break;
    case sensor_msgs::msg::PointField::FLOAT32:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<float>(timestamp));
      break;
    case sensor_msgs::msg::PointField::INT32:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<std::int32_t>(timestamp));
      break;
    case sensor_msgs::msg::PointField::UINT32:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<std::uint32_t>(timestamp));
      break;
    case sensor_msgs::msg::PointField::INT16:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<std::int16_t>(timestamp));
      break;
    case sensor_msgs::msg::PointField::UINT16:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<std::uint16_t>(timestamp));
      break;
    case sensor_msgs::msg::PointField::INT8:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<std::int8_t>(timestamp));
      break;
    case sensor_msgs::msg::PointField::UINT8:
      WritePointValue(msg, point_index, timestamp_field->offset, static_cast<std::uint8_t>(timestamp));
      break;
    default:
      break;
    }
  }
  if (has_row_col)
  {
    WritePointValue(msg, point_index, 32U, row);
    WritePointValue(msg, point_index, 34U, col);
  }
}

} // namespace fast_livo::test

#endif // FAST_LIVO_TEST_POINTCLOUD2_TEST_UTILS_H_
