/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "preprocess.h"
#include "fast_livo/deskew/roi_timing.h"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <sstream>

namespace
{
using PointField = sensor_msgs::msg::PointField;

const char *toString(const PointTimeSortMode mode)
{
  switch (mode)
  {
  case PointTimeSortMode::kAuto:
    return "auto";
  case PointTimeSortMode::kAlways:
    return "always";
  }
  return "auto";
}

const char *toString(const PointTimeNormalizationMode mode)
{
  switch (mode)
  {
  case PointTimeNormalizationMode::kOff:
    return "off";
  case PointTimeNormalizationMode::kAlways:
    return "always";
  case PointTimeNormalizationMode::kRepairOnly:
    return "repair_only";
  }
  return "off";
}

const PointField *findPointField(const sensor_msgs::msg::PointCloud2 &msg, std::initializer_list<const char *> names)
{
  for (const auto &field : msg.fields)
  {
    for (const char *name : names)
    {
      if (field.name == name) return &field;
    }
  }
  return nullptr;
}

const PointField *findPointField(const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
{
  if (name.empty()) return nullptr;
  for (const auto &field : msg.fields)
  {
    if (field.name == name) return &field;
  }
  return nullptr;
}

template <typename T> T readPointField(const uint8_t *point_data, uint32_t offset)
{
  T value{};
  std::memcpy(&value, point_data + offset, sizeof(T));
  return value;
}

bool readNumericField(const uint8_t *point_data, const PointField &field, double &value)
{
  switch (field.datatype)
  {
  case PointField::INT8:
    value = readPointField<int8_t>(point_data, field.offset);
    return true;
  case PointField::UINT8:
    value = readPointField<uint8_t>(point_data, field.offset);
    return true;
  case PointField::INT16:
    value = readPointField<int16_t>(point_data, field.offset);
    return true;
  case PointField::UINT16:
    value = readPointField<uint16_t>(point_data, field.offset);
    return true;
  case PointField::INT32:
    value = readPointField<int32_t>(point_data, field.offset);
    return true;
  case PointField::UINT32:
    value = readPointField<uint32_t>(point_data, field.offset);
    return true;
  case PointField::FLOAT32:
    value = readPointField<float>(point_data, field.offset);
    return true;
  case PointField::FLOAT64:
    value = readPointField<double>(point_data, field.offset);
    return true;
  default:
    return false;
  }
}

bool readCoordinateField(const uint8_t *point_data, const PointField &field, double &value)
{
  if (field.datatype == PointField::FLOAT32)
  {
    value = readPointField<float>(point_data, field.offset);
    return true;
  }
  if (field.datatype == PointField::FLOAT64)
  {
    value = readPointField<double>(point_data, field.offset);
    return true;
  }
  return false;
}
} // namespace

std::string PointTimeDecisionSummary::Summary() const
{
  std::ostringstream oss;
  oss << "Point time decision: valid=" << valid
      << " mode=" << (used_absolute ? "absolute" : "relative")
      << " unit=" << fast_livo::data_contract::ToString(timestamp_unit)
      << " monotonic=" << monotonic
      << " sort_mode=" << toString(sort_mode)
      << " sort_applied=" << sort_applied
      << " normalization_mode=" << toString(normalization_mode)
      << " normalization_applied=" << normalization_applied
      << " repair_path=" << repair_path_triggered
      << " accepted=" << accepted_point_count
      << " invalid=" << invalid_point_count
      << " out_of_order=" << out_of_order_count
      << " raw_min=" << raw_min
      << " raw_max=" << raw_max
      << " observed_span_ms=" << observed_span_ms
      << " effective_span_ms=" << effective_span_ms;
  return oss.str();
}

#define RETURN0 0x00
#define RETURN0AND1 0x10
#define MRDVS 100
Preprocess::Preprocess() : feature_enabled(0), lidar_type(AVIA), blind(0.01), point_filter_num(1)
{
  inf_bound = 10;
  N_SCANS = 6;
  group_size = 8;
  disA = 0.01;
  disB = 0.1;
  blind_sqr = blind * blind;
  p2l_ratio = 225;
  limit_maxmid = 6.25;
  limit_midmin = 6.25;
  limit_maxmin = 3.24;
  jump_up_limit = 170.0;
  jump_down_limit = 8.0;
  cos160 = 160.0;
  edgea = 2;
  edgeb = 0.1;
  smallp_intersect = 172.5;
  smallp_ratio = 1.2;
  given_offset_time = false;
  pointcloud2_x_field = "x";
  pointcloud2_y_field = "y";
  pointcloud2_z_field = "z";
  pointcloud2_intensity_field = "intensity";
  pointcloud2_timestamp_field = "timestamp";
  pointcloud2_roi_field = "roi_index";
  pointcloud2_row_field = "row_pos";
  pointcloud2_col_field = "col_pos";
  pointcloud2_exposure_field = "exposure_id";
  pointcloud2_timestamp_unit = fast_livo::data_contract::TimestampUnit::kUnknown;
  pointcloud2_timestamp_scale_to_ms = 1e-3;
  pointcloud2_timestamp_is_relative = false;
  pointcloud2_sort_mode = PointTimeSortMode::kAuto;
  pointcloud2_normalization_mode = PointTimeNormalizationMode::kOff;
  pointcloud2_non_monotonic_warned = false;
  pointcloud2_frame_duration_ms = 0.0;
  pointcloud2_fixed_duration_logged = false;
  last_point_abs_time_sec.clear();
  last_point_abs_time_available = false;
  last_point_abs_time_header_aligned = false;
  last_roi_point_timing.clear();
  last_roi_point_timing_available = false;
  point_time_non_monotonic_count = 0;
  point_time_sort_applied_count = 0;
  point_time_normalization_applied_count = 0;
  point_time_invalid_count = 0;

  jump_up_limit = cos(jump_up_limit / 180 * M_PI);
  jump_down_limit = cos(jump_down_limit / 180 * M_PI);
  cos160 = cos(cos160 / 180 * M_PI);
  smallp_intersect = cos(smallp_intersect / 180 * M_PI);
}

Preprocess::~Preprocess() {}

void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num)
{
  feature_enabled = feat_en;
  lidar_type = lid_type;
  blind = bld;
  blind_sqr = blind * blind;
  point_filter_num = pfilt_num > 0 ? pfilt_num : 1;
}

void Preprocess::configurePointCloud2Layout(const std::string &x_field,
                                            const std::string &y_field,
                                            const std::string &z_field,
                                            const std::string &intensity_field,
                                            const std::string &timestamp_field,
                                            const std::string &roi_field,
                                            const std::string &row_field,
                                            const std::string &col_field,
                                            const std::string &exposure_field,
                                            const fast_livo::data_contract::TimestampUnit timestamp_unit,
                                            double timestamp_scale_to_ms,
                                            bool timestamp_is_relative,
                                            PointTimeSortMode sort_mode,
                                            PointTimeNormalizationMode normalization_mode,
                                            double frame_duration_sec)
{
  pointcloud2_x_field = x_field;
  pointcloud2_y_field = y_field;
  pointcloud2_z_field = z_field;
  pointcloud2_intensity_field = intensity_field;
  pointcloud2_timestamp_field = timestamp_field;
  pointcloud2_roi_field = roi_field;
  pointcloud2_row_field = row_field;
  pointcloud2_col_field = col_field;
  pointcloud2_exposure_field = exposure_field;
  pointcloud2_timestamp_unit = timestamp_unit;
  pointcloud2_timestamp_scale_to_ms = timestamp_scale_to_ms > 0.0 ? timestamp_scale_to_ms : 1.0;
  pointcloud2_timestamp_is_relative = timestamp_is_relative;
  pointcloud2_sort_mode = sort_mode;
  pointcloud2_normalization_mode = normalization_mode;
  pointcloud2_frame_duration_ms = frame_duration_sec > 0.0 ? frame_duration_sec * 1000.0 : 0.0;
}

void Preprocess::process(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
  last_point_abs_time_sec.clear();
  last_point_abs_time_available = false;
  last_point_abs_time_header_aligned = false;
  last_roi_point_timing.clear();
  last_roi_point_timing_available = false;
  avia_handler(msg);
  *pcl_out = pl_surf;
}

void Preprocess::process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                         PointCloudXYZI::Ptr &pcl_out,
                         const fast_livo::sensor_bridge::PointTimeAssessment *point_time_assessment)
{
  last_point_abs_time_sec.clear();
  last_point_abs_time_available = false;
  last_point_abs_time_header_aligned = false;
  last_roi_point_timing.clear();
  last_roi_point_timing_available = false;
  switch (lidar_type)
  {
  case MRDVS:              // 新增分支
    mrdvs_handler(msg, point_time_assessment);
    break;
  case OUST64:
    oust64_handler(msg);
    break;

  case VELO16:
    velodyne_handler(msg);
    break;

  case L515:
    l515_handler(msg);
    break;

  case XT32:
    xt32_handler(msg);
    break;

  case PANDAR128:
    Pandar128_handler(msg);
    break;

  case ROBOSENSE:
    robosense_handler(msg);
    break;

  default:
    printf("Error LiDAR Type: %d \n", lidar_type);
    break;
  }
  *pcl_out = pl_surf;
}

void Preprocess::avia_handler(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  double t1 = omp_get_wtime();
  int plsize = msg->point_num;
  printf("[ Preprocess ] Input point number: %d \n", plsize);
  // printf("point_filter_num: %d\n", point_filter_num);

  pl_corn.reserve(plsize);
  pl_surf.reserve(plsize);
  pl_full.resize(plsize);

  for (int i = 0; i < N_SCANS; i++)
  {
    pl_buff[i].clear();
    pl_buff[i].reserve(plsize);
  }
  uint valid_num = 0;

  if (feature_enabled)
  {
    for (uint i = 1; i < plsize; i++)
    {
      if ((msg->points[i].line < N_SCANS) && ((msg->points[i].tag & 0x30) == 0x10))
      {
        pl_full[i].x = msg->points[i].x;
        pl_full[i].y = msg->points[i].y;
        pl_full[i].z = msg->points[i].z;
        pl_full[i].intensity = msg->points[i].reflectivity;
        pl_full[i].curvature = msg->points[i].offset_time / float(1000000); // use curvature as time of each laser points

        bool is_new = false;
        if ((abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) || (abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
            (abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7))
        {
          pl_buff[msg->points[i].line].push_back(pl_full[i]);
        }
      }
    }
    static int count = 0;
    static double time = 0.0;
    count++;
    double t0 = omp_get_wtime();
    for (int j = 0; j < N_SCANS; j++)
    {
      if (pl_buff[j].size() <= 5) continue;
      pcl::PointCloud<PointType> &pl = pl_buff[j];
      plsize = pl.size();
      vector<orgtype> &types = typess[j];
      types.clear();
      types.resize(plsize);
      plsize--;
      for (uint i = 0; i < plsize; i++)
      {
        types[i].range = pl[i].x * pl[i].x + pl[i].y * pl[i].y;
        vx = pl[i].x - pl[i + 1].x;
        vy = pl[i].y - pl[i + 1].y;
        vz = pl[i].z - pl[i + 1].z;
        types[i].dista = vx * vx + vy * vy + vz * vz;
      }
      types[plsize].range = pl[plsize].x * pl[plsize].x + pl[plsize].y * pl[plsize].y;
      give_feature(pl, types);
      // pl_surf += pl;
    }
    time += omp_get_wtime() - t0;
    printf("Feature extraction time: %lf \n", time / count);
  }
  else
  {
    for (uint i = 0; i < plsize; i++)
    {
      if ((msg->points[i].line < N_SCANS)) // && ((msg->points[i].tag & 0x30) == 0x10))
      {
        valid_num++;

        pl_full[i].x = msg->points[i].x;
        pl_full[i].y = msg->points[i].y;
        pl_full[i].z = msg->points[i].z;
        pl_full[i].intensity = msg->points[i].reflectivity;
        pl_full[i].curvature = msg->points[i].offset_time / float(1000000); // use curvature as time of each laser points

        if (i == 0)
          pl_full[i].curvature = fabs(pl_full[i].curvature) < 1.0 ? pl_full[i].curvature : 0.0;
        else
        {
          // if(fabs(pl_full[i].curvature - pl_full[i - 1].curvature) > 1.0) ROS_ERROR("time jump: %f", fabs(pl_full[i].curvature - pl_full[i - 1].curvature));
          pl_full[i].curvature = fabs(pl_full[i].curvature - pl_full[i - 1].curvature) < 1.0
                                     ? pl_full[i].curvature
                                     : pl_full[i - 1].curvature + 0.004166667f; // float(100/24000)
        }

        if (valid_num % point_filter_num == 0)
        {
          if (pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z >= blind_sqr)
          {
            pl_surf.push_back(pl_full[i]);
            // if (i % 100 == 0 || i == 0) printf("pl_full[i].curvature: %f \n",
            // pl_full[i].curvature);
          }
        }
      }
    }
  }
  printf("[ Preprocess ] Output point number: %zu \n", pl_surf.points.size());
}

void Preprocess::l515_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  pcl::PointCloud<pcl::PointXYZRGB> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.size();
  pl_corn.reserve(plsize);
  pl_surf.reserve(plsize);

  double time_stamp = stamp2Sec(msg->header.stamp);
  // cout << "===================================" << endl;
  // printf("Pt size = %d, N_SCANS = %d\r\n", plsize, N_SCANS);
  for (int i = 0; i < pl_orig.points.size(); i++)
  {
    if (i % point_filter_num != 0) continue;

    double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y + pl_orig.points[i].z * pl_orig.points[i].z;

    if (range < blind_sqr) continue;

    Eigen::Vector3d pt_vec;
    PointType added_pt;
    added_pt.x = pl_orig.points[i].x;
    added_pt.y = pl_orig.points[i].y;
    added_pt.z = pl_orig.points[i].z;
    added_pt.normal_x = pl_orig.points[i].r;
    added_pt.normal_y = pl_orig.points[i].g;
    added_pt.normal_z = pl_orig.points[i].b;

    added_pt.curvature = 0.0;
    pl_surf.points.push_back(added_pt);
  }

  cout << "pl size:: " << pl_orig.points.size() << endl;
  // pub_func(pl_surf, pub_full, msg->header.stamp);
  // pub_func(pl_surf, pub_corn, msg->header.stamp);
}

void Preprocess::oust64_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  pcl::PointCloud<ouster_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.size();
  pl_corn.reserve(plsize);
  pl_surf.reserve(plsize);
  if (feature_enabled)
  {
    for (int i = 0; i < N_SCANS; i++)
    {
      pl_buff[i].clear();
      pl_buff[i].reserve(plsize);
    }

    for (uint i = 0; i < plsize; i++)
    {
      double range =
          pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y + pl_orig.points[i].z * pl_orig.points[i].z;
      if (range < blind_sqr) continue;
      Eigen::Vector3d pt_vec;
      PointType added_pt;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.3;
      if (yaw_angle >= 180.0) yaw_angle -= 360.0;
      if (yaw_angle <= -180.0) yaw_angle += 360.0;

      added_pt.curvature = pl_orig.points[i].t / 1e6;
      if (pl_orig.points[i].ring < N_SCANS) { pl_buff[pl_orig.points[i].ring].push_back(added_pt); }
    }

    for (int j = 0; j < N_SCANS; j++)
    {
      PointCloudXYZI &pl = pl_buff[j];
      int linesize = pl.size();
      vector<orgtype> &types = typess[j];
      types.clear();
      types.resize(linesize);
      linesize--;
      for (uint i = 0; i < linesize; i++)
      {
        types[i].range = sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
        vx = pl[i].x - pl[i + 1].x;
        vy = pl[i].y - pl[i + 1].y;
        vz = pl[i].z - pl[i + 1].z;
        types[i].dista = vx * vx + vy * vy + vz * vz;
      }
      types[linesize].range = sqrt(pl[linesize].x * pl[linesize].x + pl[linesize].y * pl[linesize].y);
      give_feature(pl, types);
    }
  }
  else
  {
    double time_stamp = stamp2Sec(msg->header.stamp);
    // cout << "===================================" << endl;
    // printf("Pt size = %d, N_SCANS = %d\r\n", plsize, N_SCANS);
    for (int i = 0; i < pl_orig.points.size(); i++)
    {
      if (i % point_filter_num != 0) continue;

      double range =
          pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y + pl_orig.points[i].z * pl_orig.points[i].z;

      if (range < blind_sqr) continue;

      Eigen::Vector3d pt_vec;
      PointType added_pt;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.3;
      if (yaw_angle >= 180.0) yaw_angle -= 360.0;
      if (yaw_angle <= -180.0) yaw_angle += 360.0;

      added_pt.curvature = pl_orig.points[i].t / 1e6;

      // cout<<added_pt.curvature<<endl;

      pl_surf.points.push_back(added_pt);
    }
    std::sort(pl_surf.points.begin(), pl_surf.points.end(), [](const PointType &a, const PointType &b) {
      return a.curvature < b.curvature;
    });
  }
  // pub_func(pl_surf, pub_full, msg->header.stamp);
  // pub_func(pl_surf, pub_corn, msg->header.stamp);
}

#define MAX_LINE_NUM 64

void Preprocess::velodyne_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();

  pcl::PointCloud<velodyne_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  if (plsize == 0) return;
  pl_surf.reserve(plsize);

  bool is_first[MAX_LINE_NUM];
  double yaw_fp[MAX_LINE_NUM] = {0};     // yaw of first scan point
  double omega_l = 3.61;                 // scan angular velocity
  float yaw_last[MAX_LINE_NUM] = {0.0};  // yaw of last scan point
  float time_last[MAX_LINE_NUM] = {0.0}; // last offset time

  if (pl_orig.points[plsize - 1].time > 0) { given_offset_time = true; }
  else
  {
    given_offset_time = false;
    memset(is_first, true, sizeof(is_first));
    double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
    double yaw_end = yaw_first;
    int layer_first = pl_orig.points[0].ring;
    for (uint i = plsize - 1; i > 0; i--)
    {
      if (pl_orig.points[i].ring == layer_first)
      {
        yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
        break;
      }
    }
  }

  if (feature_enabled)
  {
    for (int i = 0; i < N_SCANS; i++)
    {
      pl_buff[i].clear();
      pl_buff[i].reserve(plsize);
    }

    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      int layer = pl_orig.points[i].ring;
      if (layer >= N_SCANS) continue;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = pl_orig.points[i].time / 1000.0; // units: ms

      if (!given_offset_time)
      {
        double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;
        if (is_first[layer])
        {
          // printf("layer: %d; is first: %d", layer, is_first[layer]);
          yaw_fp[layer] = yaw_angle;
          is_first[layer] = false;
          added_pt.curvature = 0.0;
          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
          continue;
        }

        if (yaw_angle <= yaw_fp[layer]) { added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l; }
        else { added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l; }

        if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
      }

      pl_buff[layer].points.push_back(added_pt);
    }

    for (int j = 0; j < N_SCANS; j++)
    {
      PointCloudXYZI &pl = pl_buff[j];
      int linesize = pl.size();
      if (linesize < 2) continue;
      vector<orgtype> &types = typess[j];
      types.clear();
      types.resize(linesize);
      linesize--;
      for (uint i = 0; i < linesize; i++)
      {
        types[i].range = sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
        vx = pl[i].x - pl[i + 1].x;
        vy = pl[i].y - pl[i + 1].y;
        vz = pl[i].z - pl[i + 1].z;
        types[i].dista = vx * vx + vy * vy + vz * vz;
      }
      types[linesize].range = sqrt(pl[linesize].x * pl[linesize].x + pl[linesize].y * pl[linesize].y);
      give_feature(pl, types);
    }
  }
  else
  {
    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      // cout<<"!!!!!!"<<i<<" "<<plsize<<endl;

      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = pl_orig.points[i].time / 1000.0;

      if (!given_offset_time)
      {
        int layer = pl_orig.points[i].ring;
        double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

        if (is_first[layer])
        {
          // printf("layer: %d; is first: %d", layer, is_first[layer]);
          yaw_fp[layer] = yaw_angle;
          is_first[layer] = false;
          added_pt.curvature = 0.0;
          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
          continue;
        }

        // compute offset time
        if (yaw_angle <= yaw_fp[layer]) { added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l; }
        else { added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l; }

        if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

        // added_pt.curvature = pl_orig.points[i].t;

        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
      }

      // if(i==(plsize-1))  printf("index: %d layer: %d, yaw: %lf, offset-time:
      // %lf, condition: %d\n", i, layer, yaw_angle, added_pt.curvature,
      // prints);
      if (i % point_filter_num == 0)
      {
        if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_sqr)
        {
          pl_surf.points.push_back(added_pt);
          // printf("time mode: %d time: %d \n", given_offset_time,
          // pl_orig.points[i].t);
        }
      }
    }
  }
  // pub_func(pl_surf, pub_full, msg->header.stamp);
  // pub_func(pl_surf, pub_surf, msg->header.stamp);
  // pub_func(pl_surf, pub_corn, msg->header.stamp);
}

void Preprocess::Pandar128_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf.clear();

  pcl::PointCloud<Pandar128_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  pl_surf.reserve(plsize);

  double time_head = pl_orig.points[0].timestamp;
  for (int i = 0; i < plsize; i++)
  {
    PointType added_pt;

    added_pt.normal_x = 0;
    added_pt.normal_y = 0;
    added_pt.normal_z = 0;
    added_pt.x = pl_orig.points[i].x;
    added_pt.y = pl_orig.points[i].y;
    added_pt.z = pl_orig.points[i].z;
    added_pt.intensity = static_cast<float>(pl_orig.points[i].intensity) / 255.0f;
    added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;

    if (i % point_filter_num == 0)
    {
      if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_sqr)
      {
        pl_surf.points.push_back(added_pt);
        // printf("time mode: %d time: %d \n", given_offset_time,
        // pl_orig.points[i].t);
      }
    }
  }

  // define a lambda function for the comparison
  auto comparePoints = [](const PointType& a, const PointType& b) -> bool
  {
    return a.curvature < b.curvature;
  };
  
  // sort the points using the comparison function
  std::sort(pl_surf.points.begin(), pl_surf.points.end(), comparePoints);
  
  // cout << GREEN << "pl_surf.points[0].timestamp: " << pl_surf.points[0].curvature << RESET << endl;
  // cout << GREEN << "pl_surf.points[1000].timestamp: " << pl_surf.points[1000].curvature << RESET << endl;
  // cout << GREEN << "pl_surf.points[5000].timestamp: " << pl_surf.points[5000].curvature << RESET << endl;
  // cout << GREEN << "pl_surf.points[10000].timestamp: " << pl_surf.points[10000].curvature << RESET << endl;
  // cout << GREEN << "pl_surf.points[20000].timestamp: " << pl_surf.points[20000].curvature << RESET << endl;
  // cout << GREEN << "pl_surf.points[30000].timestamp: " << pl_surf.points[30000].curvature << RESET << endl;
  // cout << GREEN << "pl_surf.points[31000].timestamp: " << pl_surf.points[31000].curvature << RESET << endl;
}

void Preprocess::xt32_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();

  pcl::PointCloud<xt32_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  pl_surf.reserve(plsize);

  bool is_first[MAX_LINE_NUM];
  double yaw_fp[MAX_LINE_NUM] = {0};     // yaw of first scan point
  double omega_l = 3.61;                 // scan angular velocity
  float yaw_last[MAX_LINE_NUM] = {0.0};  // yaw of last scan point
  float time_last[MAX_LINE_NUM] = {0.0}; // last offset time

  if (pl_orig.points[plsize - 1].timestamp > 0) { given_offset_time = true; }
  else
  {
    given_offset_time = false;
    memset(is_first, true, sizeof(is_first));
    double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
    double yaw_end = yaw_first;
    int layer_first = pl_orig.points[0].ring;
    for (uint i = plsize - 1; i > 0; i--)
    {
      if (pl_orig.points[i].ring == layer_first)
      {
        yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
        break;
      }
    }
  }

  double time_head = pl_orig.points[0].timestamp;

  if (feature_enabled)
  {
    for (int i = 0; i < N_SCANS; i++)
    {
      pl_buff[i].clear();
      pl_buff[i].reserve(plsize);
    }

    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      int layer = pl_orig.points[i].ring;
      if (layer >= N_SCANS) continue;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = pl_orig.points[i].timestamp / 1000.0; // units: ms

      if (!given_offset_time)
      {
        double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;
        if (is_first[layer])
        {
          // printf("layer: %d; is first: %d", layer, is_first[layer]);
          yaw_fp[layer] = yaw_angle;
          is_first[layer] = false;
          added_pt.curvature = 0.0;
          yaw_last[layer] = yaw_angle;
          time_last[layer] = added_pt.curvature;
          continue;
        }

        if (yaw_angle <= yaw_fp[layer]) { added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l; }
        else { added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l; }

        if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
      }

      pl_buff[layer].points.push_back(added_pt);
    }

    for (int j = 0; j < N_SCANS; j++)
    {
      PointCloudXYZI &pl = pl_buff[j];
      int linesize = pl.size();
      if (linesize < 2) continue;
      vector<orgtype> &types = typess[j];
      types.clear();
      types.resize(linesize);
      linesize--;
      for (uint i = 0; i < linesize; i++)
      {
        types[i].range = sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
        vx = pl[i].x - pl[i + 1].x;
        vy = pl[i].y - pl[i + 1].y;
        vz = pl[i].z - pl[i + 1].z;
        types[i].dista = vx * vx + vy * vy + vz * vz;
      }
      types[linesize].range = sqrt(pl[linesize].x * pl[linesize].x + pl[linesize].y * pl[linesize].y);
      give_feature(pl, types);
    }
  }
  else
  {
    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      // cout<<"!!!!!!"<<i<<" "<<plsize<<endl;

      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;

      // printf("added_pt.curvature: %lf %lf \n", added_pt.curvature,
      // pl_orig.points[i].timestamp);

      // if(i==(plsize-1))  printf("index: %d layer: %d, yaw: %lf, offset-time:
      // %lf, condition: %d\n", i, layer, yaw_angle, added_pt.curvature,
      // prints);
      if (i % point_filter_num == 0)
      {
        if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > blind_sqr)
        {
          pl_surf.points.push_back(added_pt);
          // printf("time mode: %d time: %d \n", given_offset_time,
          // pl_orig.points[i].t);
        }
      }
    }
  }
  // pub_func(pl_surf, pub_full, msg->header.stamp);
  // pub_func(pl_surf, pub_surf, msg->header.stamp);
  // pub_func(pl_surf, pub_corn, msg->header.stamp);
}

void Preprocess::robosense_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf.clear();

  pcl::PointCloud<robosense_ros::Point> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.size();
  pl_surf.reserve(plsize);

  double time_head = pl_orig.points[0].timestamp;
  for (int i = 0; i < plsize; ++i)
  {
    if (i % point_filter_num != 0) continue;

    const auto& pt = pl_orig.points[i];
    const double x = pt.x, y = pt.y, z = pt.z;
    const double dist_sqr = x * x + y * y + z * z;
    const bool is_valid = (dist_sqr >= blind_sqr) && !std::isnan(x) && !std::isnan(y) && !std::isnan(z);
    if (!is_valid) continue;

    PointType added_pt;
    added_pt.normal_x = 0;
    added_pt.normal_y = 0;
    added_pt.normal_z = 0;
    added_pt.x = pt.x;
    added_pt.y = pt.y;
    added_pt.z = pt.z;
    added_pt.intensity = pt.intensity;
    added_pt.curvature = (pt.timestamp - time_head) * 1000.0;
    pl_surf.points.push_back(added_pt);
  }
  std::sort(pl_surf.points.begin(), pl_surf.points.end(), [](const PointType &a, const PointType &b) {
    return a.curvature < b.curvature;
  });
}

void Preprocess::give_feature(pcl::PointCloud<PointType> &pl, vector<orgtype> &types)
{
  int plsize = pl.size();
  int plsize2;
  if (plsize == 0)
  {
    printf("something wrong\n");
    return;
  }
  uint head = 0;

  while (types[head].range < blind_sqr)
  {
    head++;
  }

  // Surf
  plsize2 = (plsize > group_size) ? (plsize - group_size) : 0;

  Eigen::Vector3d curr_direct(Eigen::Vector3d::Zero());
  Eigen::Vector3d last_direct(Eigen::Vector3d::Zero());

  uint i_nex = 0, i2;
  uint last_i = 0;
  uint last_i_nex = 0;
  int last_state = 0;
  int plane_type;

  for (uint i = head; i < plsize2; i++)
  {
    if (types[i].range < blind_sqr) { continue; }

    i2 = i;

    plane_type = plane_judge(pl, types, i, i_nex, curr_direct);

    if (plane_type == 1)
    {
      for (uint j = i; j <= i_nex; j++)
      {
        if (j != i && j != i_nex) { types[j].ftype = Real_Plane; }
        else { types[j].ftype = Poss_Plane; }
      }

      // if(last_state==1 && fabs(last_direct.sum())>0.5)
      if (last_state == 1 && last_direct.norm() > 0.1)
      {
        double mod = last_direct.transpose() * curr_direct;
        if (mod > -0.707 && mod < 0.707) { types[i].ftype = Edge_Plane; }
        else { types[i].ftype = Real_Plane; }
      }

      i = i_nex - 1;
      last_state = 1;
    }
    else // if(plane_type == 2)
    {
      i = i_nex;
      last_state = 0;
    }
    // else if(plane_type == 0)
    // {
    //   if(last_state == 1)
    //   {
    //     uint i_nex_tem;
    //     uint j;
    //     for(j=last_i+1; j<=last_i_nex; j++)
    //     {
    //       uint i_nex_tem2 = i_nex_tem;
    //       Eigen::Vector3d curr_direct2;

    //       uint ttem = plane_judge(pl, types, j, i_nex_tem, curr_direct2);

    //       if(ttem != 1)
    //       {
    //         i_nex_tem = i_nex_tem2;
    //         break;
    //       }
    //       curr_direct = curr_direct2;
    //     }

    //     if(j == last_i+1)
    //     {
    //       last_state = 0;
    //     }
    //     else
    //     {
    //       for(uint k=last_i_nex; k<=i_nex_tem; k++)
    //       {
    //         if(k != i_nex_tem)
    //         {
    //           types[k].ftype = Real_Plane;
    //         }
    //         else
    //         {
    //           types[k].ftype = Poss_Plane;
    //         }
    //       }
    //       i = i_nex_tem-1;
    //       i_nex = i_nex_tem;
    //       i2 = j-1;
    //       last_state = 1;
    //     }

    //   }
    // }

    last_i = i2;
    last_i_nex = i_nex;
    last_direct = curr_direct;
  }

  plsize2 = plsize > 3 ? plsize - 3 : 0;
  for (uint i = head + 3; i < plsize2; i++)
  {
    if (types[i].range < blind_sqr || types[i].ftype >= Real_Plane) { continue; }

    if (types[i - 1].dista < 1e-16 || types[i].dista < 1e-16) { continue; }

    Eigen::Vector3d vec_a(pl[i].x, pl[i].y, pl[i].z);
    Eigen::Vector3d vecs[2];

    for (int j = 0; j < 2; j++)
    {
      int m = -1;
      if (j == 1) { m = 1; }

      if (types[i + m].range < blind_sqr)
      {
        if (types[i].range > inf_bound) { types[i].edj[j] = Nr_inf; }
        else { types[i].edj[j] = Nr_blind; }
        continue;
      }

      vecs[j] = Eigen::Vector3d(pl[i + m].x, pl[i + m].y, pl[i + m].z);
      vecs[j] = vecs[j] - vec_a;

      types[i].angle[j] = vec_a.dot(vecs[j]) / vec_a.norm() / vecs[j].norm();
      if (types[i].angle[j] < jump_up_limit) { types[i].edj[j] = Nr_180; }
      else if (types[i].angle[j] > jump_down_limit) { types[i].edj[j] = Nr_zero; }
    }

    types[i].intersect = vecs[Prev].dot(vecs[Next]) / vecs[Prev].norm() / vecs[Next].norm();
    if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_zero && types[i].dista > 0.0225 && types[i].dista > 4 * types[i - 1].dista)
    {
      if (types[i].intersect > cos160)
      {
        if (edge_jump_judge(pl, types, i, Prev)) { types[i].ftype = Edge_Jump; }
      }
    }
    else if (types[i].edj[Prev] == Nr_zero && types[i].edj[Next] == Nr_nor && types[i - 1].dista > 0.0225 && types[i - 1].dista > 4 * types[i].dista)
    {
      if (types[i].intersect > cos160)
      {
        if (edge_jump_judge(pl, types, i, Next)) { types[i].ftype = Edge_Jump; }
      }
    }
    else if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_inf)
    {
      if (edge_jump_judge(pl, types, i, Prev)) { types[i].ftype = Edge_Jump; }
    }
    else if (types[i].edj[Prev] == Nr_inf && types[i].edj[Next] == Nr_nor)
    {
      if (edge_jump_judge(pl, types, i, Next)) { types[i].ftype = Edge_Jump; }
    }
    else if (types[i].edj[Prev] > Nr_nor && types[i].edj[Next] > Nr_nor)
    {
      if (types[i].ftype == Nor) { types[i].ftype = Wire; }
    }
  }

  plsize2 = plsize - 1;
  double ratio;
  for (uint i = head + 1; i < plsize2; i++)
  {
    if (types[i].range < blind_sqr || types[i - 1].range < blind_sqr || types[i + 1].range < blind_sqr) { continue; }

    if (types[i - 1].dista < 1e-8 || types[i].dista < 1e-8) { continue; }

    if (types[i].ftype == Nor)
    {
      if (types[i - 1].dista > types[i].dista) { ratio = types[i - 1].dista / types[i].dista; }
      else { ratio = types[i].dista / types[i - 1].dista; }

      if (types[i].intersect < smallp_intersect && ratio < smallp_ratio)
      {
        if (types[i - 1].ftype == Nor) { types[i - 1].ftype = Real_Plane; }
        if (types[i + 1].ftype == Nor) { types[i + 1].ftype = Real_Plane; }
        types[i].ftype = Real_Plane;
      }
    }
  }

  int last_surface = -1;
  for (uint j = head; j < plsize; j++)
  {
    if (types[j].ftype == Poss_Plane || types[j].ftype == Real_Plane)
    {
      if (last_surface == -1) { last_surface = j; }

      if (j == uint(last_surface + point_filter_num - 1))
      {
        PointType ap;
        ap.x = pl[j].x;
        ap.y = pl[j].y;
        ap.z = pl[j].z;
        ap.curvature = pl[j].curvature;
        pl_surf.push_back(ap);

        last_surface = -1;
      }
    }
    else
    {
      if (types[j].ftype == Edge_Jump || types[j].ftype == Edge_Plane) { pl_corn.push_back(pl[j]); }
      if (last_surface != -1)
      {
        PointType ap;
        for (uint k = last_surface; k < j; k++)
        {
          ap.x += pl[k].x;
          ap.y += pl[k].y;
          ap.z += pl[k].z;
          ap.curvature += pl[k].curvature;
        }
        ap.x /= (j - last_surface);
        ap.y /= (j - last_surface);
        ap.z /= (j - last_surface);
        ap.curvature /= (j - last_surface);
        pl_surf.push_back(ap);
      }
      last_surface = -1;
    }
  }
}

void Preprocess::pub_func(PointCloudXYZI &pl, const rclcpp::Time &ct)
{
  pl.height = 1;
  pl.width = pl.size();
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = "livox";
  output.header.stamp = ct;
}

int Preprocess::plane_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct)
{
  double group_dis = disA * types[i_cur].range + disB;
  group_dis = group_dis * group_dis;
  // i_nex = i_cur;

  double two_dis;
  vector<double> disarr;
  disarr.reserve(20);

  for (i_nex = i_cur; i_nex < i_cur + group_size; i_nex++)
  {
    if (types[i_nex].range < blind_sqr)
    {
      curr_direct.setZero();
      return 2;
    }
    disarr.push_back(types[i_nex].dista);
  }

  for (;;)
  {
    if ((i_cur >= pl.size()) || (i_nex >= pl.size())) break;

    if (types[i_nex].range < blind_sqr)
    {
      curr_direct.setZero();
      return 2;
    }
    vx = pl[i_nex].x - pl[i_cur].x;
    vy = pl[i_nex].y - pl[i_cur].y;
    vz = pl[i_nex].z - pl[i_cur].z;
    two_dis = vx * vx + vy * vy + vz * vz;
    if (two_dis >= group_dis) { break; }
    disarr.push_back(types[i_nex].dista);
    i_nex++;
  }

  double leng_wid = 0;
  double v1[3], v2[3];
  for (uint j = i_cur + 1; j < i_nex; j++)
  {
    if ((j >= pl.size()) || (i_cur >= pl.size())) break;
    v1[0] = pl[j].x - pl[i_cur].x;
    v1[1] = pl[j].y - pl[i_cur].y;
    v1[2] = pl[j].z - pl[i_cur].z;

    v2[0] = v1[1] * vz - vy * v1[2];
    v2[1] = v1[2] * vx - v1[0] * vz;
    v2[2] = v1[0] * vy - vx * v1[1];

    double lw = v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2];
    if (lw > leng_wid) { leng_wid = lw; }
  }

  if ((two_dis * two_dis / leng_wid) < p2l_ratio)
  {
    curr_direct.setZero();
    return 0;
  }

  uint disarrsize = disarr.size();
  for (uint j = 0; j < disarrsize - 1; j++)
  {
    for (uint k = j + 1; k < disarrsize; k++)
    {
      if (disarr[j] < disarr[k])
      {
        leng_wid = disarr[j];
        disarr[j] = disarr[k];
        disarr[k] = leng_wid;
      }
    }
  }

  if (disarr[disarr.size() - 2] < 1e-16)
  {
    curr_direct.setZero();
    return 0;
  }

  if (lidar_type == AVIA)
  {
    double dismax_mid = disarr[0] / disarr[disarrsize / 2];
    double dismid_min = disarr[disarrsize / 2] / disarr[disarrsize - 2];

    if (dismax_mid >= limit_maxmid || dismid_min >= limit_midmin)
    {
      curr_direct.setZero();
      return 0;
    }
  }
  else
  {
    double dismax_min = disarr[0] / disarr[disarrsize - 2];
    if (dismax_min >= limit_maxmin)
    {
      curr_direct.setZero();
      return 0;
    }
  }

  curr_direct << vx, vy, vz;
  curr_direct.normalize();
  return 1;
}

bool Preprocess::edge_jump_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, Surround nor_dir)
{
  if (nor_dir == 0)
  {
    if (types[i - 1].range < blind_sqr || types[i - 2].range < blind_sqr) { return false; }
  }
  else if (nor_dir == 1)
  {
    if (types[i + 1].range < blind_sqr || types[i + 2].range < blind_sqr) { return false; }
  }
  double d1 = types[i + nor_dir - 1].dista;
  double d2 = types[i + 3 * nor_dir - 2].dista;
  double d;

  if (d1 < d2)
  {
    d = d1;
    d1 = d2;
    d2 = d;
  }

  d1 = sqrt(d1);
  d2 = sqrt(d2);

  if (d1 > edgea * d2 || (d1 - d2) > edgeb) { return false; }

  return true;
}
void Preprocess::mrdvs_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                               const fast_livo::sensor_bridge::PointTimeAssessment *point_time_assessment)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  last_point_abs_time_sec.clear();
  last_point_abs_time_available = false;
  last_point_abs_time_header_aligned = false;
  last_roi_point_timing.clear();
  last_roi_point_timing_available = false;
  last_point_time_summary = PointTimeDecisionSummary{};
  last_point_time_summary.assessed = true;
  last_point_time_summary.used_absolute = !pointcloud2_timestamp_is_relative;
  last_point_time_summary.sort_mode = pointcloud2_sort_mode;
  last_point_time_summary.normalization_mode = pointcloud2_normalization_mode;
  last_point_time_summary.timestamp_unit = pointcloud2_timestamp_unit;

  int plsize = msg->width * msg->height;
  if (plsize == 0) return;
  pl_surf.reserve(plsize);

  if (msg->is_bigendian)
  {
    last_point_time_summary.valid = false;
    last_point_time_summary.has_invalid = true;
    ++point_time_invalid_count;
    RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "MRDVS PointCloud2 big-endian data is not supported.");
    return;
  }

  const PointField *x_field = findPointField(*msg, pointcloud2_x_field);
  const PointField *y_field = findPointField(*msg, pointcloud2_y_field);
  const PointField *z_field = findPointField(*msg, pointcloud2_z_field);
  const PointField *intensity_field = findPointField(*msg, pointcloud2_intensity_field);
  const PointField *time_field = findPointField(*msg, pointcloud2_timestamp_field);
  const PointField *roi_field = findPointField(*msg, pointcloud2_roi_field);
  const PointField *row_field = findPointField(*msg, pointcloud2_row_field);
  const PointField *col_field = findPointField(*msg, pointcloud2_col_field);
  const PointField *exposure_field = findPointField(*msg, pointcloud2_exposure_field);

  if (x_field == nullptr || y_field == nullptr || z_field == nullptr)
  {
    last_point_time_summary.valid = false;
    last_point_time_summary.has_invalid = true;
    ++point_time_invalid_count;
    RCLCPP_ERROR(rclcpp::get_logger("Preprocess"),
                 "MRDVS PointCloud2 is missing configured x/y/z fields (%s, %s, %s).",
                 pointcloud2_x_field.c_str(),
                 pointcloud2_y_field.c_str(),
                 pointcloud2_z_field.c_str());
    return;
  }
  if (time_field == nullptr)
  {
    last_point_time_summary.valid = false;
    last_point_time_summary.has_invalid = true;
    ++point_time_invalid_count;
    RCLCPP_ERROR(rclcpp::get_logger("Preprocess"),
                 "MRDVS PointCloud2 is missing configured timestamp field (%s).",
                 pointcloud2_timestamp_field.c_str());
    return;
  }
  if (msg->point_step == 0 || msg->data.size() < static_cast<size_t>(plsize) * msg->point_step)
  {
    last_point_time_summary.valid = false;
    last_point_time_summary.has_invalid = true;
    ++point_time_invalid_count;
    RCLCPP_ERROR(rclcpp::get_logger("Preprocess"), "MRDVS PointCloud2 has invalid point_step or truncated data.");
    return;
  }

  fast_livo::sensor_bridge::PointTimeAssessment local_point_time_assessment;
  if (point_time_assessment == nullptr)
  {
    fast_livo::sensor_bridge::PointCloud2ContractConfig contract_config;
    contract_config.x_field = pointcloud2_x_field;
    contract_config.y_field = pointcloud2_y_field;
    contract_config.z_field = pointcloud2_z_field;
    contract_config.intensity_field = pointcloud2_intensity_field;
    contract_config.timestamp_field = pointcloud2_timestamp_field;
    contract_config.roi_field = pointcloud2_roi_field;
    contract_config.row_field = pointcloud2_row_field;
    contract_config.col_field = pointcloud2_col_field;
    contract_config.timestamp_scale_to_ms = pointcloud2_timestamp_scale_to_ms;
    contract_config.timestamp_is_relative = pointcloud2_timestamp_is_relative;
    contract_config.point_filter_num = static_cast<std::size_t>(point_filter_num > 0 ? point_filter_num : 1);
    contract_config.blind_range_squared = blind_sqr;
    local_point_time_assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(*msg,
                                                                                         contract_config,
                                                                                         pointcloud2_timestamp_unit);
    point_time_assessment = &local_point_time_assessment;
  }

  last_point_time_summary.valid = point_time_assessment->valid;
  last_point_time_summary.monotonic = point_time_assessment->monotonic;
  last_point_time_summary.has_invalid = point_time_assessment->has_invalid;
  last_point_time_summary.accepted_point_count = point_time_assessment->accepted_point_count;
  last_point_time_summary.invalid_point_count = point_time_assessment->invalid_point_count;
  last_point_time_summary.out_of_order_count = point_time_assessment->out_of_order_count;
  last_point_time_summary.raw_min = point_time_assessment->raw_min;
  last_point_time_summary.raw_max = point_time_assessment->raw_max;
  last_point_time_summary.observed_span_ms = point_time_assessment->observed_span_ms;
  last_point_time_summary.timestamp_unit = point_time_assessment->timestamp_unit;

  bool invalid_frame_counted = false;
  if (!point_time_assessment->layout_valid || point_time_assessment->has_invalid)
  {
    ++point_time_invalid_count;
    invalid_frame_counted = true;
  }
  if (!point_time_assessment->monotonic)
  {
    ++point_time_non_monotonic_count;
  }

  bool missing_intensity_warned = false;
  bool invalid_layout_logged = false;
  struct MrdvsPointRecord
  {
    PointType point;
    double point_time = 0.0;
    std::uint8_t roi = 0;
    bool has_roi = false;
    std::uint16_t row = 0;
    std::uint16_t col = 0;
    std::uint8_t exposure_id = 0;
    bool has_exposure_id = false;
    double range_m = 0.0;
    std::size_t original_index = 0;
  };
  std::vector<MrdvsPointRecord> records;
  records.reserve(plsize);

  for (int i = 0; i < plsize; ++i)
  {
    const uint8_t *point_data = msg->data.data() + static_cast<size_t>(i) * msg->point_step;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double point_time = 0.0;
    double roi_value = 0.0;
    double row_value = 0.0;
    double col_value = 0.0;
    double exposure_value = 0.0;

    if (!readCoordinateField(point_data, *x_field, x) ||
        !readCoordinateField(point_data, *y_field, y) ||
        !readCoordinateField(point_data, *z_field, z) ||
        !readNumericField(point_data, *time_field, point_time))
    {
      if (!invalid_layout_logged)
      {
        invalid_layout_logged = true;
        last_point_time_summary.valid = false;
        last_point_time_summary.has_invalid = true;
        if (!invalid_frame_counted)
        {
          ++point_time_invalid_count;
          invalid_frame_counted = true;
        }
        RCLCPP_ERROR(rclcpp::get_logger("Preprocess"),
                     "MRDVS PointCloud2 field datatype is not supported for x/y/z or timestamp.");
      }
      return;
    }

    // 应用 FAST-LIVO2 的降采样点数过滤
    if (i % point_filter_num != 0) continue;

    // 过滤无效点
    if (std::isnan(x) || std::isnan(y) || std::isnan(z)) continue;

    // 过滤盲区内的点
    double range = x * x + y * y + z * z;
    if (range < blind_sqr) continue;
    if (!std::isfinite(point_time))
    {
      continue;
    }

    PointType added_pt;
    added_pt.normal_x = 0;
    added_pt.normal_y = 0;
    added_pt.normal_z = 0;
    added_pt.x = x;
    added_pt.y = y;
    added_pt.z = z;

    double intensity = 0.0;
    if (intensity_field != nullptr)
    {
      if (!readNumericField(point_data, *intensity_field, intensity))
      {
        if (!missing_intensity_warned)
        {
          missing_intensity_warned = true;
          RCLCPP_WARN(rclcpp::get_logger("Preprocess"),
                      "MRDVS intensity field datatype is not supported for configured field %s. Falling back to 0.",
                      pointcloud2_intensity_field.c_str());
        }
      }
    }
    else if (!missing_intensity_warned && !pointcloud2_intensity_field.empty())
    {
      missing_intensity_warned = true;
      RCLCPP_WARN(rclcpp::get_logger("Preprocess"),
                  "MRDVS PointCloud2 has no configured intensity field (%s). Falling back to 0.",
                  pointcloud2_intensity_field.c_str());
    }
    added_pt.intensity = static_cast<float>(intensity);

    MrdvsPointRecord record;
    record.point = added_pt;
    record.point_time = point_time;
    record.original_index = static_cast<std::size_t>(i);
    if (roi_field != nullptr &&
        readNumericField(point_data, *roi_field, roi_value) &&
        std::isfinite(roi_value) &&
        roi_value >= 0.0)
    {
      record.roi = static_cast<std::uint8_t>(std::min<double>(roi_value, std::numeric_limits<std::uint8_t>::max()));
      record.has_roi = true;
    }
    if (row_field != nullptr &&
        readNumericField(point_data, *row_field, row_value) &&
        std::isfinite(row_value) &&
        row_value >= 0.0)
    {
      record.row = static_cast<std::uint16_t>(std::min<double>(row_value, std::numeric_limits<std::uint16_t>::max()));
    }
    if (col_field != nullptr &&
        readNumericField(point_data, *col_field, col_value) &&
        std::isfinite(col_value) &&
        col_value >= 0.0)
    {
      record.col = static_cast<std::uint16_t>(std::min<double>(col_value, std::numeric_limits<std::uint16_t>::max()));
    }
    if (exposure_field != nullptr &&
        readNumericField(point_data, *exposure_field, exposure_value) &&
        std::isfinite(exposure_value) &&
        exposure_value >= 0.0)
    {
      record.exposure_id = static_cast<std::uint8_t>(std::min<double>(exposure_value, std::numeric_limits<std::uint8_t>::max()));
      record.has_exposure_id = true;
    }
    record.range_m = std::sqrt(range);
    record.point.normal_x = static_cast<float>(record.exposure_id);
    record.point.normal_y = static_cast<float>(record.range_m);
    record.point.normal_z = record.has_exposure_id ? 1.0f : 0.0f;
    records.push_back(record);
  }

  if (records.empty())
  {
    last_point_time_summary.effective_span_ms = 0.0;
    return;
  }

  // FAST-LIVO2 后端要求 curvature 存储“帧内相对时间偏移”（单位：毫秒 ms）。
  // 对 S10 这类帧内点时间可能乱序的 PointCloud2，不能拿“收到的第一个点”做基准，
  // 否则排序后会出现负时间，去畸变会沿错误时间轴积分。
  pl_surf.clear();
  pl_surf.reserve(records.size());
  const double time_base = pointcloud2_timestamp_is_relative ? 0.0 : point_time_assessment->raw_min;
  const double timestamp_scale_to_sec = pointcloud2_timestamp_scale_to_ms / 1000.0;
  const double msg_header_time_sec = stamp2Sec(msg->header.stamp);
  const double raw_base_time_sec = point_time_assessment->raw_min * timestamp_scale_to_sec;
  const bool absolute_time_matches_ros_clock =
      !pointcloud2_timestamp_is_relative &&
      std::isfinite(raw_base_time_sec) &&
      std::abs(raw_base_time_sec - msg_header_time_sec) < 2.0;
  last_point_abs_time_header_aligned =
      pointcloud2_timestamp_is_relative || !absolute_time_matches_ros_clock;
  for (auto &record : records)
  {
    const double point_time_offset =
        pointcloud2_timestamp_is_relative ? record.point_time : (record.point_time - time_base);
    record.point.curvature = point_time_offset * pointcloud2_timestamp_scale_to_ms;
  }

  bool need_sort = pointcloud2_sort_mode == PointTimeSortMode::kAlways;
  const bool repair_path_triggered =
      !point_time_assessment->monotonic || point_time_assessment->has_invalid;
  last_point_time_summary.repair_path_triggered = repair_path_triggered;
  if (!need_sort &&
      pointcloud2_sort_mode == PointTimeSortMode::kAuto &&
      records.size() > 1 &&
      !point_time_assessment->monotonic)
  {
    need_sort = true;
    if (!pointcloud2_non_monotonic_warned)
    {
      pointcloud2_non_monotonic_warned = true;
      RCLCPP_WARN(rclcpp::get_logger("Preprocess"),
                  "MRDVS point timestamps are not monotonic inside a frame. Enabling per-frame sort automatically.");
    }
  }

  if (need_sort)
  {
    last_point_time_summary.sort_applied = true;
    ++point_time_sort_applied_count;
    // 对 S10 这类 ROI 分块曝光设备，时间相同或接近时，用 ROI 和行列索引作为稳定次序键，
    // 避免只按时间排序时把同一曝光块内部顺序打散。
    std::stable_sort(records.begin(), records.end(), [](const MrdvsPointRecord &a, const MrdvsPointRecord &b) {
      if (a.point.curvature != b.point.curvature) return a.point.curvature < b.point.curvature;
      if (a.roi != b.roi) return a.roi < b.roi;
      if (a.row != b.row) return a.row < b.row;
      if (a.col != b.col) return a.col < b.col;
      return a.original_index < b.original_index;
    });
  }

  last_point_abs_time_sec.reserve(records.size());
  last_roi_point_timing.reserve(records.size());
  bool roi_timing_sidecar_valid = true;
  for (const auto &record : records)
  {
    pl_surf.points.push_back(record.point);
    const double point_time_offset =
        pointcloud2_timestamp_is_relative ? record.point_time : (record.point_time - time_base);
    const double abs_time_sec = absolute_time_matches_ros_clock
                                    ? record.point_time * timestamp_scale_to_sec
                                    : msg_header_time_sec + point_time_offset * timestamp_scale_to_sec;
    last_point_abs_time_sec.push_back(abs_time_sec);
    RoiPointTiming roi_timing;
    roi_timing.exposure_id = record.exposure_id;
    roi_timing.roi_id = record.roi;
    roi_timing.source_frame_time_ns = fast_livo::deskew::SecondsToNanoseconds(msg_header_time_sec);
    roi_timing.point_absolute_time_ns = fast_livo::deskew::SecondsToNanoseconds(abs_time_sec);
    roi_timing.original_point_index = static_cast<std::uint32_t>(
        std::min<std::size_t>(record.original_index, std::numeric_limits<std::uint32_t>::max()));
    last_roi_point_timing.push_back(roi_timing);
    if (!record.has_roi || !record.has_exposure_id || !std::isfinite(abs_time_sec) || roi_timing.point_absolute_time_ns <= 0)
    {
      roi_timing_sidecar_valid = false;
    }
  }
  last_point_abs_time_available = last_point_abs_time_sec.size() == pl_surf.points.size();
  fast_livo::deskew::RecomputeRoiSampleStarts(last_roi_point_timing);
  std::string roi_timing_invalid_reason;
  last_roi_point_timing_available =
      roi_timing_sidecar_valid &&
      fast_livo::deskew::ValidateRoiTiming(last_roi_point_timing,
                                           pl_surf.points.size(),
                                           &roi_timing_invalid_reason);

  bool apply_normalization = false;
  if (pointcloud2_frame_duration_ms > 0.0 && pl_surf.points.size() > 1)
  {
    switch (pointcloud2_normalization_mode)
    {
    case PointTimeNormalizationMode::kOff:
      apply_normalization = false;
      break;
    case PointTimeNormalizationMode::kAlways:
      apply_normalization = true;
      break;
    case PointTimeNormalizationMode::kRepairOnly:
      apply_normalization = repair_path_triggered;
      break;
    }
  }

  if (apply_normalization)
  {
    last_point_time_summary.normalization_applied = true;
    ++point_time_normalization_applied_count;
    const double min_curvature = pl_surf.points.front().curvature;
    const double max_curvature = pl_surf.points.back().curvature;
    const double observed_span_ms = max_curvature - min_curvature;
    const double target_span_ms = pointcloud2_frame_duration_ms;

    if (!pointcloud2_fixed_duration_logged)
    {
      pointcloud2_fixed_duration_logged = true;
      RCLCPP_INFO(rclcpp::get_logger("Preprocess"),
                  "MRDVS point timestamps will be normalized to a fixed frame duration: observed_span_ms=%.6f, target_span_ms=%.6f.",
                  observed_span_ms,
                  target_span_ms);
    }

    if (observed_span_ms > 1e-6)
    {
      for (auto &point : pl_surf.points)
      {
        point.curvature = static_cast<float>(((point.curvature - min_curvature) / observed_span_ms) * target_span_ms);
      }
    }
    else
    {
      const std::size_t point_count = pl_surf.points.size();
      for (std::size_t i = 0; i < point_count; ++i)
      {
        const double ratio = point_count > 1 ? static_cast<double>(i) / static_cast<double>(point_count - 1) : 0.0;
        pl_surf.points[i].curvature = static_cast<float>(ratio * target_span_ms);
      }
    }
    last_point_time_summary.effective_span_ms = target_span_ms;
  }
  else
  {
    last_point_time_summary.effective_span_ms = point_time_assessment->observed_span_ms;
  }
}
