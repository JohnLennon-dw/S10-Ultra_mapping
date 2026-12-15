#pragma once
// Strict adapter for the audited MID-360 dataset layout: little-endian,
// FLOAT32 xyz/intensity, UINT8 tag/line, FLOAT64 absolute nanoseconds.
// The original point order is retained. No fabricated ring, ROI, or time.
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace fast_livo { namespace sensor_bridge {
namespace mid360_detail {
template<typename T> inline T Read(const uint8_t *data, uint32_t offset) {
  T v{}; std::memcpy(&v, data + offset, sizeof(T)); return v;
}
}  // namespace mid360_detail

inline bool ConvertMid360PointCloud2(const sensor_msgs::msg::PointCloud2 &msg,
                                    livox_ros_driver2::msg::CustomMsg &out,
                                    std::string &error)
{
  using F = sensor_msgs::msg::PointField;
  using mid360_detail::Read;
  out = livox_ros_driver2::msg::CustomMsg{};
  error.clear();
  const auto fail = [&](const char *why) { error = why; return false; };
  if (msg.is_bigendian || msg.width == 0 || msg.height == 0 || msg.point_step == 0)
    return fail("unsupported endian or empty layout");
  const uint64_t n = uint64_t(msg.width) * msg.height;
  if (n > std::numeric_limits<uint32_t>::max() ||
      uint64_t(msg.width) * msg.point_step > msg.row_step ||
      uint64_t(msg.height) * msg.row_step > msg.data.size())
    return fail("inconsistent cloud dimensions");
  auto field = [&](const char *name, uint8_t type, uint32_t size) -> const F* {
    const F *found = nullptr;
    for (const auto &f : msg.fields) if (f.name == name) {
      if (found || f.datatype != type || f.count != 1 ||
          uint64_t(f.offset) + size > msg.point_step) return nullptr;
      found = &f;
    }
    return found;
  };
  const F *x=field("x",F::FLOAT32,4), *y=field("y",F::FLOAT32,4),
          *z=field("z",F::FLOAT32,4), *i=field("intensity",F::FLOAT32,4),
          *tag=field("tag",F::UINT8,1), *line=field("line",F::UINT8,1),
          *time=field("timestamp",F::FLOAT64,8);
  if (!x || !y || !z || !i || !tag || !line || !time)
    return fail("expected xyz/intensity float32, tag/line uint8, timestamp float64 absolute ns");
  if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000u)
    return fail("invalid header stamp");
  const uint64_t header_ns = uint64_t(msg.header.stamp.sec) * 1000000000ull + msg.header.stamp.nanosec;
  // ROS2 builtin_interfaces/Time uses signed int32 seconds.
  const uint64_t max_ns = uint64_t(std::numeric_limits<int32_t>::max()) * 1000000000ull + 999999999ull;
  uint64_t base=header_ns, end=header_ns;
  std::vector<uint64_t> timestamps;
  timestamps.reserve(static_cast<std::size_t>(n));
  out.points.reserve(static_cast<std::size_t>(n));
  for (uint32_t row=0; row<msg.height; ++row) for (uint32_t col=0; col<msg.width; ++col)
  {
    const auto *p=msg.data.data()+uint64_t(row)*msg.row_step+uint64_t(col)*msg.point_step;
    const double t=Read<double>(p,time->offset);
    const float intensity=Read<float>(p,i->offset);
    if (!std::isfinite(t) || t<0.0 || t>static_cast<double>(max_ns) ||
        !std::isfinite(intensity) || intensity<0.f || intensity>255.f ||
        std::floor(intensity)!=intensity)
      return fail("invalid absolute timestamp or non-integral reflectivity");
    const uint64_t ns=static_cast<uint64_t>(std::llround(t));
    if (ns>max_ns) return fail("timestamp outside ROS2 Time range");
    base=std::min(base,ns); end=std::max(end,ns); timestamps.push_back(ns);
    livox_ros_driver2::msg::CustomPoint point;
    point.x=Read<float>(p,x->offset); point.y=Read<float>(p,y->offset); point.z=Read<float>(p,z->offset);
    point.reflectivity=static_cast<uint8_t>(intensity);
    point.tag=Read<uint8_t>(p,tag->offset); point.line=Read<uint8_t>(p,line->offset);
    out.points.push_back(point);
  }
  if (end-base > std::numeric_limits<uint32_t>::max())
    return fail("point offsets exceed CustomMsg uint32 range; check time units");
  for (std::size_t k=0; k<timestamps.size(); ++k)
    out.points[k].offset_time=static_cast<uint32_t>(timestamps[k]-base);
  out.header=msg.header;
  out.header.stamp.sec=static_cast<int32_t>(base/1000000000ull);
  out.header.stamp.nanosec=static_cast<uint32_t>(base%1000000000ull);
  out.timebase=base;
  out.point_num=static_cast<uint32_t>(n);
  return true;
}
}}  // namespace fast_livo::sensor_bridge
