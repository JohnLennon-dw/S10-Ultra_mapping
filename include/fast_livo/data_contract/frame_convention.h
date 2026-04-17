#ifndef FAST_LIVO_DATA_CONTRACT_FRAME_CONVENTION_H_
#define FAST_LIVO_DATA_CONTRACT_FRAME_CONVENTION_H_

#include <cstdint>
#include <string>

namespace fast_livo::data_contract
{

enum class FrameSemantic : std::uint8_t
{
  kUnknown = 0,
  kLidar,
  kImu,
  kCamera,
  kBody,
  kWorld
};

const char *ToString(FrameSemantic semantic);

struct FrameConvention
{
  std::string frame_id;
  std::string parent_frame_id;
  FrameSemantic semantic = FrameSemantic::kUnknown;
  bool right_handed = true;
  bool x_forward = true;
  bool y_left = true;
  bool z_up = true;

  std::string Summary() const;
};

} // namespace fast_livo::data_contract

#endif // FAST_LIVO_DATA_CONTRACT_FRAME_CONVENTION_H_
