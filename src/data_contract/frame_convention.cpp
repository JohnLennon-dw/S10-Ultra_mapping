#include "fast_livo/data_contract/frame_convention.h"

#include <sstream>

namespace fast_livo::data_contract
{

const char *ToString(const FrameSemantic semantic)
{
  switch (semantic)
  {
    case FrameSemantic::kLidar:
      return "lidar";
    case FrameSemantic::kImu:
      return "imu";
    case FrameSemantic::kCamera:
      return "camera";
    case FrameSemantic::kBody:
      return "body";
    case FrameSemantic::kWorld:
      return "world";
    case FrameSemantic::kUnknown:
    default:
      return "unknown";
  }
}

std::string FrameConvention::Summary() const
{
  std::ostringstream stream;
  stream << "frame_id=" << frame_id
         << ", parent_frame_id=" << parent_frame_id
         << ", semantic=" << ToString(semantic)
         << ", right_handed=" << right_handed
         << ", x_forward=" << x_forward
         << ", y_left=" << y_left
         << ", z_up=" << z_up;
  return stream.str();
}

} // namespace fast_livo::data_contract
