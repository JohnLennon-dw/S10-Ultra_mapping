/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "voxel_map.h"
#include <algorithm>
#include <limits>
#include <sstream>
#include <Eigen/Cholesky>
#include <cmath>
#include <cstdint>
using namespace Eigen;

namespace
{
std::string inferPaperModeName(const bool sliding_frame,
                               const bool roi_undistortion,
                               const bool distance_exposure_weight,
                               const bool base_deskew)
{
  if (base_deskew && !sliding_frame && !roi_undistortion && !distance_exposure_weight) return "M0";
  if (base_deskew && !sliding_frame && roi_undistortion && !distance_exposure_weight) return "M1";
  if (base_deskew && sliding_frame && roi_undistortion && !distance_exposure_weight) return "M2";
  if (base_deskew && sliding_frame && !roi_undistortion && distance_exposure_weight) return "M3";
  if (base_deskew && sliding_frame && roi_undistortion && distance_exposure_weight) return "M4";
  return "CUSTOM";
}

double computeDistanceExposureWeight(const PointToPlane &ptpl, const VoxelMapConfig &config)
{
  if (!config.distance_exposure_weight_enabled_ || !ptpl.has_exposure_id_)
  {
    return 1.0;
  }
  const bool is_high = (ptpl.exposure_id_ == 1);
  const double range_m = std::isfinite(ptpl.range_m_) && ptpl.range_m_ > 0.0 ? ptpl.range_m_ : ptpl.point_b_.norm();

  if (config.de_weight_model_ == "h_scalar")
  {
    // Model B: constant scalar weight for high-exposure residuals only
    const double weight = is_high ? config.de_weight_alpha_h_ : 1.0;
    return std::isfinite(weight) && weight > 0.0 ? weight : 1.0;
  }
  else if (config.de_weight_model_ == "range_floor")
  {
    // Model C: range-exposure weight with minimum floor
    double dw = 1.0 / (1.0 + config.distance_exposure_decay_lambda_ * range_m * range_m);
    dw = std::max(dw, config.de_weight_w_min_);
    const double ew = is_high ? config.distance_exposure_high_weight_eta_ : 1.0;
    const double weight = ew * dw;
    return std::isfinite(weight) && weight > 0.0 ? weight : 1.0;
  }
  // Default: Model A (range_exposure)
  const double distance_weight = 1.0 / (1.0 + config.distance_exposure_decay_lambda_ * range_m * range_m);
  const double exposure_weight = is_high ? config.distance_exposure_high_weight_eta_ : 1.0;
  const double weight = exposure_weight * distance_weight;
  return std::isfinite(weight) && weight > 0.0 ? weight : 1.0;
}

struct DistanceExposureWeightStats
{
  int total = 0;
  int weighted = 0;
  int missing = 0;
  int default_weight = 0;
  int exposure0 = 0;
  int exposure1 = 0;
  double range_min = std::numeric_limits<double>::infinity();
  double range_max = 0.0;
  double range_sum = 0.0;
  double weight_min = std::numeric_limits<double>::infinity();
  double weight_max = 0.0;
  double weight_sum = 0.0;
  double weight_sq_sum = 0.0;
  double exposure0_weight_sum = 0.0;
  double exposure1_weight_sum = 0.0;
};

void updateDistanceExposureWeightStats(DistanceExposureWeightStats &stats, const PointToPlane &ptpl, const double weight)
{
  ++stats.total;
  if (!ptpl.has_exposure_id_)
  {
    ++stats.missing;
    ++stats.default_weight;
    return;
  }
  ++stats.weighted;
  if (std::abs(weight - 1.0) < 1.0e-12)
  {
    ++stats.default_weight;
  }
  const double range_m = std::isfinite(ptpl.range_m_) && ptpl.range_m_ > 0.0 ? ptpl.range_m_ : ptpl.point_b_.norm();
  stats.range_min = std::min(stats.range_min, range_m);
  stats.range_max = std::max(stats.range_max, range_m);
  stats.range_sum += range_m;
  stats.weight_min = std::min(stats.weight_min, weight);
  stats.weight_max = std::max(stats.weight_max, weight);
  stats.weight_sum += weight;
  stats.weight_sq_sum += weight * weight;
  if (ptpl.exposure_id_ == 0)
  {
    ++stats.exposure0;
    stats.exposure0_weight_sum += weight;
  }
  else if (ptpl.exposure_id_ == 1)
  {
    ++stats.exposure1;
    stats.exposure1_weight_sum += weight;
  }
}

void emitDistanceExposureWeightStats(const DistanceExposureWeightStats &stats,
                                     const VoxelMapConfig &config,
                                     const int scan_count,
                                     const double frame_time)
{
  if (!config.distance_exposure_weight_log_ || stats.total == 0)
  {
    return;
  }
  if (config.distance_exposure_weight_log_interval_ > 1 &&
      (scan_count % config.distance_exposure_weight_log_interval_) != 0)
  {
    return;
  }
  const double weighted_den = stats.weighted > 0 ? static_cast<double>(stats.weighted) : 1.0;
  const double weight_mean = stats.weight_sum / weighted_den;
  const double weight_var = std::max(0.0, stats.weight_sq_sum / weighted_den - weight_mean * weight_mean);
  const double weight_std = std::sqrt(weight_var);
  const double range_mean = stats.weighted > 0 ? stats.range_sum / weighted_den : 0.0;
  const double range_min = stats.weighted > 0 ? stats.range_min : 0.0;
  const double range_max = stats.weighted > 0 ? stats.range_max : 0.0;
  const double weight_min = stats.weighted > 0 ? stats.weight_min : 1.0;
  const double weight_max = stats.weighted > 0 ? stats.weight_max : 1.0;
  const double exp0_mean = stats.exposure0 > 0 ? stats.exposure0_weight_sum / static_cast<double>(stats.exposure0) : 0.0;
  const double exp1_mean = stats.exposure1 > 0 ? stats.exposure1_weight_sum / static_cast<double>(stats.exposure1) : 0.0;

  std::cout << "[ LIO ] DE_WEIGHT_STATS: frame_time=" << frame_time
            << " mode=" << config.paper_mode_name_
            << " weighted_residual_count=" << stats.weighted
            << " total_residual_count=" << stats.total
            << " missing_meta_count=" << stats.missing
            << " default_weight_count=" << stats.default_weight
            << " exposure0_count=" << stats.exposure0
            << " exposure1_count=" << stats.exposure1
            << " range_min=" << range_min
            << " range_mean=" << range_mean
            << " range_max=" << range_max
            << " weight_min=" << weight_min
            << " weight_mean=" << weight_mean
            << " weight_max=" << weight_max
            << " weight_std=" << weight_std
            << " weight_exposure0_mean=" << exp0_mean
            << " weight_exposure1_mean=" << exp1_mean
            << " apply_target=R_inv" << std::endl;

  if (!config.distance_exposure_weight_stats_csv_.empty())
  {
    const bool need_header = !std::ifstream(config.distance_exposure_weight_stats_csv_).good();
    std::ofstream csv(config.distance_exposure_weight_stats_csv_, std::ios::app);
    if (csv.is_open())
    {
      if (need_header)
      {
        csv << "frame_time,mode,weighted_residual_count,total_residual_count,missing_meta_count,default_weight_count,"
               "exposure0_count,exposure1_count,range_min,range_mean,range_max,weight_min,weight_mean,weight_max,"
               "weight_std,weight_exposure0_mean,weight_exposure1_mean,apply_target\n";
      }
      csv << frame_time << ',' << config.paper_mode_name_ << ',' << stats.weighted << ',' << stats.total << ','
          << stats.missing << ',' << stats.default_weight << ',' << stats.exposure0 << ',' << stats.exposure1 << ','
          << range_min << ',' << range_mean << ',' << range_max << ',' << weight_min << ',' << weight_mean << ','
          << weight_max << ',' << weight_std << ',' << exp0_mean << ',' << exp1_mean << ",R_inv\n";
    }
  }
}
} // namespace

void calcBodyCov(Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &cov)
{
  const double range = pb.norm();
  const double range_var = static_cast<double>(range_inc) * range_inc;
  const double angular_std = std::sin(DEG2RAD(degree_inc));
  if (!std::isfinite(range) || range <= 1e-12)
  {
    cov = Eigen::Matrix3d::Identity() * range_var;
    return;
  }
  const Eigen::Vector3d direction = pb / range;
  const Eigen::Matrix3d radial = direction * direction.transpose();
  cov = range_var * radial + range * range * angular_std * angular_std *
        (Eigen::Matrix3d::Identity() - radial);
}

// Right-multiplicative attitude error, world-frame additive translation.
M3D worldPointCovariance(const StatesGroup &state, const M3D &lidar_to_imu,
                         const M3D &imu_point_skew, const M3D &lidar_cov)
{
  const M3D Jl = state.rot_end * lidar_to_imu;
  Eigen::Matrix<double, 3, 6> J;
  J.leftCols<3>() = -state.rot_end * imu_point_skew;
  J.rightCols<3>().setIdentity();
  const M3D cov = Jl * lidar_cov * Jl.transpose() +
                  J * state.cov.block<6, 6>(0, 0) * J.transpose();
  return 0.5 * (cov + cov.transpose());
}

void loadVoxelConfig(rclcpp::Node::SharedPtr &node, VoxelMapConfig &voxel_config)
{
  // declare parameter
  node->declare_parameter<bool>("publish.pub_plane_en", false);
  node->declare_parameter<int>("lio.max_layer", 1);
  node->declare_parameter<double>("lio.voxel_size", 0.5);
  node->declare_parameter<double>("lio.min_eigen_value", 0.01);
  node->declare_parameter<double>("lio.sigma_num", 3);
  node->declare_parameter<double>("lio.beam_err", 0.02);
  node->declare_parameter<double>("lio.dept_err", 0.05);
  node->declare_parameter<int>("lio.min_effective_features", 50);
  node->declare_parameter<double>("lio.max_average_residual", 0.08);
  node->declare_parameter<int>("lio.occlusion_guard_min_bad_frames", 2);
  node->declare_parameter<int>("lio.occlusion_guard_freeze_frames", 8);
  node->declare_parameter<bool>("lio.distance_exposure_weight_enabled", false);
  node->declare_parameter<bool>("lio.distance_exposure_weight_log", false);
  node->declare_parameter<int>("lio.distance_exposure_weight_log_interval", 1);
  node->declare_parameter<double>("lio.distance_exposure_high_weight_eta", 0.7);
  node->declare_parameter<double>("lio.distance_exposure_decay_lambda", 0.01);
  node->declare_parameter<std::string>("lio.distance_exposure_weight_stats_csv", "");

  // Declaration of parameter of type std::vector<int> won't build, https://github.com/ros2/rclcpp/issues/1585  
  node->declare_parameter<vector<int64_t>>("lio.layer_init_num", std::vector<int64_t>{5,5,5,5,5}); 
  node->declare_parameter<int>("lio.max_points_num", 50);
  // Declare H-residual model params
  node->declare_parameter<std::string>("de_weight.model", "range_exposure");
  node->declare_parameter<double>("de_weight.eta", 0.7);
  node->declare_parameter<double>("de_weight.lambda", 0.01);
	  node->declare_parameter<double>("de_weight.alpha_h", 0.5);
	  node->declare_parameter<double>("de_weight.w_min", 0.30);

  node->declare_parameter<int>("lio.max_iterations", 5);
  node->declare_parameter<int>("lio.min_iterations", 5);
  node->declare_parameter<bool>("local_map.map_sliding_en", false);
  node->declare_parameter<int>("local_map.half_map_size", 100);
  node->declare_parameter<double>("local_map.sliding_thresh", 8.0);
  node->declare_parameter<bool>("local_map.log_map_sliding", false);

  // get parameter
  node->get_parameter("publish.pub_plane_en", voxel_config.is_pub_plane_map_);
  node->get_parameter("lio.max_layer", voxel_config.max_layer_);
  node->get_parameter("lio.voxel_size", voxel_config.max_voxel_size_);
  node->get_parameter("lio.min_eigen_value", voxel_config.planner_threshold_);
  node->get_parameter("lio.sigma_num", voxel_config.sigma_num_);
  node->get_parameter("lio.beam_err", voxel_config.beam_err_);
  node->get_parameter("lio.dept_err", voxel_config.dept_err_);
  node->get_parameter("lio.min_effective_features", voxel_config.min_effective_features_);
  node->get_parameter("lio.max_average_residual", voxel_config.max_average_residual_);
  node->get_parameter("lio.occlusion_guard_min_bad_frames", voxel_config.occlusion_guard_min_bad_frames_);
  node->get_parameter("lio.occlusion_guard_freeze_frames", voxel_config.occlusion_guard_freeze_frames_);
  bool paper_exposure_sliding_frame_enabled = false;
  bool paper_roi_undistortion_enabled = false;
  bool paper_distance_exposure_weight_enabled = false;
  bool paper_base_imu_deskew_enabled = false;
  double paper_distance_exposure_high_weight_eta = 0.7;
  double paper_distance_exposure_decay_lambda = 0.01;
  node->get_parameter("enable_exposure_sliding_frame", paper_exposure_sliding_frame_enabled);
  node->get_parameter("enable_roi_undistortion", paper_roi_undistortion_enabled);
  node->get_parameter("enable_distance_exposure_weight", paper_distance_exposure_weight_enabled);
  node->get_parameter("enable_base_imu_deskew", paper_base_imu_deskew_enabled);
  node->get_parameter("distance_exposure_high_weight_eta", paper_distance_exposure_high_weight_eta);
  node->get_parameter("distance_exposure_decay_lambda", paper_distance_exposure_decay_lambda);
  node->get_parameter("lio.distance_exposure_weight_enabled", voxel_config.distance_exposure_weight_enabled_);
  node->get_parameter("lio.distance_exposure_weight_log", voxel_config.distance_exposure_weight_log_);
  node->get_parameter("de_weight.model", voxel_config.de_weight_model_);
  node->get_parameter("de_weight.eta", voxel_config.distance_exposure_high_weight_eta_);
  node->get_parameter("de_weight.lambda", voxel_config.distance_exposure_decay_lambda_);
  node->get_parameter("de_weight.alpha_h", voxel_config.de_weight_alpha_h_);
  node->get_parameter("de_weight.w_min", voxel_config.de_weight_w_min_);
  node->get_parameter("lio.distance_exposure_weight_log_interval", voxel_config.distance_exposure_weight_log_interval_);
  node->get_parameter("lio.distance_exposure_high_weight_eta", voxel_config.distance_exposure_high_weight_eta_);
  node->get_parameter("lio.distance_exposure_decay_lambda", voxel_config.distance_exposure_decay_lambda_);
  node->get_parameter("lio.distance_exposure_weight_stats_csv", voxel_config.distance_exposure_weight_stats_csv_);
  voxel_config.distance_exposure_weight_enabled_ =
      voxel_config.distance_exposure_weight_enabled_ || paper_distance_exposure_weight_enabled;
  if (paper_distance_exposure_weight_enabled)
  {
    voxel_config.distance_exposure_high_weight_eta_ = paper_distance_exposure_high_weight_eta;
    voxel_config.distance_exposure_decay_lambda_ = paper_distance_exposure_decay_lambda;
    node->set_parameter(rclcpp::Parameter("lio.distance_exposure_weight_enabled", true));
    node->set_parameter(rclcpp::Parameter("lio.distance_exposure_high_weight_eta", voxel_config.distance_exposure_high_weight_eta_));
    node->set_parameter(rclcpp::Parameter("lio.distance_exposure_decay_lambda", voxel_config.distance_exposure_decay_lambda_));
  }
  if (voxel_config.distance_exposure_weight_log_interval_ < 1)
  {
    voxel_config.distance_exposure_weight_log_interval_ = 1;
  }
  voxel_config.paper_mode_name_ = inferPaperModeName(paper_exposure_sliding_frame_enabled,
                                                     paper_roi_undistortion_enabled,
                                                     paper_distance_exposure_weight_enabled,
                                                     paper_base_imu_deskew_enabled);
	  RCLCPP_INFO(node->get_logger(),
	              "DISTANCE_EXPOSURE_WEIGHT_ACTIVE: mode=%s config_enable_distance_exposure_weight=%d lio_distance_exposure_weight_enabled=%d eta=%.3f lambda=%.4f apply_target=R_inv",
              voxel_config.paper_mode_name_.c_str(),
              paper_distance_exposure_weight_enabled ? 1 : 0,
              voxel_config.distance_exposure_weight_enabled_ ? 1 : 0,
	              voxel_config.distance_exposure_high_weight_eta_,
	              voxel_config.distance_exposure_decay_lambda_);
	  if (voxel_config.distance_exposure_weight_enabled_ && voxel_config.de_weight_model_ == "h_scalar")
	  {
	    RCLCPP_INFO(node->get_logger(),
	                "H_RESIDUAL_MODEL_ACTIVE model=h_scalar alpha_h=%.3f",
	                voxel_config.de_weight_alpha_h_);
	  }
  node->get_parameter("runtime.logging.feature_stats", voxel_config.log_feature_stats_);
  node->get_parameter("runtime.logging.feature_stats_interval", voxel_config.feature_stats_log_interval_);
  node->get_parameter("lio.layer_init_num", voxel_config.layer_init_num_);
  node->get_parameter("lio.max_points_num", voxel_config.max_points_num_);
  int max_iterations = 5;
  int legacy_min_iterations = 5;
  node->get_parameter("lio.max_iterations", max_iterations);
  node->get_parameter("lio.min_iterations", legacy_min_iterations);
  voxel_config.max_iterations_ = max_iterations == 5 ? legacy_min_iterations : max_iterations;
  node->get_parameter("local_map.map_sliding_en", voxel_config.map_sliding_en);
  node->get_parameter("local_map.half_map_size", voxel_config.half_map_size);
  node->get_parameter("local_map.sliding_thresh", voxel_config.sliding_thresh);
  node->get_parameter("local_map.log_map_sliding", voxel_config.log_map_sliding_);
}

void VoxelOctoTree::init_plane(const std::vector<pointWithVar> &points, VoxelPlane *plane)
{
  plane->plane_var_ = Eigen::Matrix<double, 6, 6>::Zero();
  plane->covariance_ = Eigen::Matrix3d::Zero();
  plane->center_ = Eigen::Vector3d::Zero();
  plane->normal_ = Eigen::Vector3d::Zero();
  plane->points_size_ = points.size();
  plane->radius_ = 0;
  for (auto pv : points)
  {
    plane->covariance_ += pv.point_w * pv.point_w.transpose();
    plane->center_ += pv.point_w;
  }
  plane->center_ = plane->center_ / plane->points_size_;
  plane->covariance_ = plane->covariance_ / plane->points_size_ - plane->center_ * plane->center_.transpose();
  Eigen::EigenSolver<Eigen::Matrix3d> es(plane->covariance_);
  Eigen::Matrix3cd evecs = es.eigenvectors();
  Eigen::Vector3cd evals = es.eigenvalues();
  Eigen::Vector3d evalsReal;
  evalsReal = evals.real();
  Eigen::Matrix3f::Index evalsMin, evalsMax;
  evalsReal.rowwise().sum().minCoeff(&evalsMin);
  evalsReal.rowwise().sum().maxCoeff(&evalsMax);
  int evalsMid = 3 - evalsMin - evalsMax;
  Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
  Eigen::Vector3d evecMid = evecs.real().col(evalsMid);
  Eigen::Vector3d evecMax = evecs.real().col(evalsMax);
  Eigen::Matrix3d J_Q;
  J_Q << 1.0 / plane->points_size_, 0, 0, 0, 1.0 / plane->points_size_, 0, 0, 0, 1.0 / plane->points_size_;
  // && evalsReal(evalsMid) > 0.05
  //&& evalsReal(evalsMid) > 0.01
  if (evalsReal(evalsMin) < planer_threshold_)
  {
    for (int i = 0; i < points.size(); i++)
    {
      Eigen::Matrix<double, 6, 3> J;
      Eigen::Matrix3d F;
      for (int m = 0; m < 3; m++)
      {
        if (m != (int)evalsMin)
        {
          Eigen::Matrix<double, 1, 3> F_m =
              (points[i].point_w - plane->center_).transpose() / ((plane->points_size_) * (evalsReal[evalsMin] - evalsReal[m])) *
              (evecs.real().col(m) * evecs.real().col(evalsMin).transpose() + evecs.real().col(evalsMin) * evecs.real().col(m).transpose());
          F.row(m) = F_m;
        }
        else
        {
          Eigen::Matrix<double, 1, 3> F_m;
          F_m << 0, 0, 0;
          F.row(m) = F_m;
        }
      }
      J.block<3, 3>(0, 0) = evecs.real() * F;
      J.block<3, 3>(3, 0) = J_Q;
      plane->plane_var_ += J * points[i].var * J.transpose();
    }

    plane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
    plane->y_normal_ << evecs.real()(0, evalsMid), evecs.real()(1, evalsMid), evecs.real()(2, evalsMid);
    plane->x_normal_ << evecs.real()(0, evalsMax), evecs.real()(1, evalsMax), evecs.real()(2, evalsMax);
    plane->min_eigen_value_ = evalsReal(evalsMin);
    plane->mid_eigen_value_ = evalsReal(evalsMid);
    plane->max_eigen_value_ = evalsReal(evalsMax);
    plane->radius_ = sqrt(evalsReal(evalsMax));
    plane->d_ = -(plane->normal_(0) * plane->center_(0) + plane->normal_(1) * plane->center_(1) + plane->normal_(2) * plane->center_(2));
    plane->is_plane_ = true;
    plane->is_update_ = true;
    if (!plane->is_init_)
    {
      plane->id_ = voxel_plane_id;
      voxel_plane_id++;
      plane->is_init_ = true;
    }
  }
  else
  {
    plane->is_update_ = true;
    plane->is_plane_ = false;
  }
}

void VoxelOctoTree::init_octo_tree()
{
  if (temp_points_.size() > points_size_threshold_)
  {
    init_plane(temp_points_, plane_ptr_);
    if (plane_ptr_->is_plane_ == true)
    {
      octo_state_ = 0;
      // new added
      if (temp_points_.size() > max_points_num_)
      {
        update_enable_ = false;
        std::vector<pointWithVar>().swap(temp_points_);
        new_points_ = 0;
      }
    }
    else
    {
      octo_state_ = 1;
      cut_octo_tree();
    }
    init_octo_ = true;
    new_points_ = 0;
  }
}

void VoxelOctoTree::cut_octo_tree()
{
  if (layer_ >= max_layer_)
  {
    octo_state_ = 0;
    return;
  }
  for (size_t i = 0; i < temp_points_.size(); i++)
  {
    int xyz[3] = {0, 0, 0};
    if (temp_points_[i].point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
    if (temp_points_[i].point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
    if (temp_points_[i].point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] == nullptr)
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
    }
    leaves_[leafnum]->temp_points_.push_back(temp_points_[i]);
    leaves_[leafnum]->new_points_++;
  }
  for (uint i = 0; i < 8; i++)
  {
    if (leaves_[i] != nullptr)
    {
      if (leaves_[i]->temp_points_.size() > leaves_[i]->points_size_threshold_)
      {
        init_plane(leaves_[i]->temp_points_, leaves_[i]->plane_ptr_);
        if (leaves_[i]->plane_ptr_->is_plane_)
        {
          leaves_[i]->octo_state_ = 0;
          // new added
          if (leaves_[i]->temp_points_.size() > leaves_[i]->max_points_num_)
          {
            leaves_[i]->update_enable_ = false;
            std::vector<pointWithVar>().swap(leaves_[i]->temp_points_);
            new_points_ = 0;
          }
        }
        else
        {
          leaves_[i]->octo_state_ = 1;
          leaves_[i]->cut_octo_tree();
        }
        leaves_[i]->init_octo_ = true;
        leaves_[i]->new_points_ = 0;
      }
    }
  }
}

void VoxelOctoTree::UpdateOctoTree(const pointWithVar &pv)
{
  if (!init_octo_)
  {
    new_points_++;
    temp_points_.push_back(pv);
    if (temp_points_.size() > points_size_threshold_) { init_octo_tree(); }
  }
  else
  {
    if (plane_ptr_->is_plane_)
    {
      if (update_enable_)
      {
        new_points_++;
        temp_points_.push_back(pv);
        if (new_points_ > update_size_threshold_)
        {
          init_plane(temp_points_, plane_ptr_);
          new_points_ = 0;
        }
        if (temp_points_.size() >= max_points_num_)
        {
          update_enable_ = false;
          std::vector<pointWithVar>().swap(temp_points_);
          new_points_ = 0;
        }
      }
    }
    else
    {
      if (layer_ < max_layer_)
      {
        int xyz[3] = {0, 0, 0};
        if (pv.point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
        if (pv.point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
        if (pv.point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
        int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
        if (leaves_[leafnum] != nullptr) { leaves_[leafnum]->UpdateOctoTree(pv); }
        else
        {
          leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
          leaves_[leafnum]->layer_init_num_ = layer_init_num_;
          leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
          leaves_[leafnum]->quater_length_ = quater_length_ / 2;
          leaves_[leafnum]->UpdateOctoTree(pv);
        }
      }
      else
      {
        if (update_enable_)
        {
          new_points_++;
          temp_points_.push_back(pv);
          if (new_points_ > update_size_threshold_)
          {
            init_plane(temp_points_, plane_ptr_);
            new_points_ = 0;
          }
          if (temp_points_.size() > max_points_num_)
          {
            update_enable_ = false;
            std::vector<pointWithVar>().swap(temp_points_);
            new_points_ = 0;
          }
        }
      }
    }
  }
}

VoxelOctoTree *VoxelOctoTree::find_correspond(Eigen::Vector3d pw)
{
  if (!init_octo_ || plane_ptr_->is_plane_ || (layer_ >= max_layer_)) return this;

  int xyz[3] = {0, 0, 0};
  xyz[0] = pw[0] > voxel_center_[0] ? 1 : 0;
  xyz[1] = pw[1] > voxel_center_[1] ? 1 : 0;
  xyz[2] = pw[2] > voxel_center_[2] ? 1 : 0;
  int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

  // printf("leafnum: %d. \n", leafnum);

  return (leaves_[leafnum] != nullptr) ? leaves_[leafnum]->find_correspond(pw) : this;
}

VoxelOctoTree *VoxelOctoTree::Insert(const pointWithVar &pv)
{
  if ((!init_octo_) || (init_octo_ && plane_ptr_->is_plane_) || (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ >= max_layer_)))
  {
    new_points_++;
    temp_points_.push_back(pv);
    return this;
  }

  if (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ < max_layer_))
  {
    int xyz[3] = {0, 0, 0};
    xyz[0] = pv.point_w[0] > voxel_center_[0] ? 1 : 0;
    xyz[1] = pv.point_w[1] > voxel_center_[1] ? 1 : 0;
    xyz[2] = pv.point_w[2] > voxel_center_[2] ? 1 : 0;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] != nullptr) { return leaves_[leafnum]->Insert(pv); }
    else
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
      return leaves_[leafnum]->Insert(pv);
    }
  }
  return nullptr;
}

void VoxelMapManager::StateEstimation(StatesGroup &state_propagat)
{
  scan_count++;
  last_measurement_reliable_ = true;
  last_measurement_frozen_ = false;
  const int stats_log_interval = config_setting_.feature_stats_log_interval_ > 0 ? config_setting_.feature_stats_log_interval_ : 1;
  const bool log_feature_stats_this_scan = config_setting_.log_feature_stats_ && (scan_count % stats_log_interval == 0);
  const StatesGroup state_before_scan = state_;

  if (freeze_remaining_frames_ > 0)
  {
    last_measurement_reliable_ = false;
    last_measurement_frozen_ = true;
    state_ = state_before_scan;
    ptpl_list_.clear();
    --freeze_remaining_frames_;
    return;
  }

  const std::size_t current_feats_down_size = feats_down_body_ ? feats_down_body_->size() : 0;
  feats_down_size_ = static_cast<int>(current_feats_down_size);

  cross_mat_list_.clear();
  cross_mat_list_.reserve(current_feats_down_size);
  body_cov_list_.clear();
  body_cov_list_.reserve(current_feats_down_size);

  // build_residual_time = 0.0;
  // ekf_time = 0.0;
  // double t0 = omp_get_wtime();

  for (size_t i = 0; i < feats_down_body_->size(); i++)
  {
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    M3D var;
    calcBodyCov(point_this, config_setting_.dept_err_, config_setting_.beam_err_, var);
    body_cov_list_.push_back(var);
    point_this = extR_ * point_this + extT_;
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);
    cross_mat_list_.push_back(point_crossmat);
  }

  vector<pointWithVar>().swap(pv_list_);
  pv_list_.resize(current_feats_down_size);

  int rematch_num = 0;
  MD(DIM_STATE, DIM_STATE) G, H_T_H, I_STATE;
  G.setZero();
  H_T_H.setZero();
  I_STATE.setIdentity();
  bool flg_EKF_inited, flg_EKF_converged, EKF_stop_flg = 0;
  double last_total_residual = 0.0;
  for (int iterCount = 0; iterCount < config_setting_.max_iterations_; iterCount++)
  {
    double total_residual = 0.0;
    pcl::PointCloud<pcl::PointXYZI>::Ptr world_lidar(new pcl::PointCloud<pcl::PointXYZI>);
    TransformLidar(state_.rot_end, state_.pos_end, feats_down_body_, world_lidar);
    for (size_t i = 0; i < feats_down_body_->size(); i++)
    {
      pointWithVar &pv = pv_list_[i];
      const auto &feat = feats_down_body_->points[i];
      pv.point_b << feat.x, feat.y, feat.z;
      pv.point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
      pv.has_exposure_id = std::isfinite(feat.normal_z) && feat.normal_z > 0.5f && std::isfinite(feat.normal_x);
      const int exposure_id = std::isfinite(feat.normal_x) ? static_cast<int>(std::lround(std::clamp(feat.normal_x, 0.0f, 255.0f))) : 0;
      pv.exposure_id = static_cast<uint8_t>(std::max(0, std::min(255, exposure_id)));
	      pv.range_m = (std::isfinite(feat.normal_y) && feat.normal_y > 0.0f) ? static_cast<double>(feat.normal_y) : pv.point_b.norm();
	      pv.distance_exposure_weight = 1.0;
	      if (i < feats_down_segment_ids_.size() &&
	          i < feats_down_segment_id_valid_.size() &&
	          feats_down_segment_id_valid_[i])
	      {
	        pv.segment_id = feats_down_segment_ids_[i];
	        pv.has_segment_id = true;
	      }
	      else
	      {
	        pv.segment_id = 0;
	        pv.has_segment_id = false;
	      }
	      pv.map_insert_allowed = true;

      M3D cov = body_cov_list_[i];
      M3D point_crossmat = cross_mat_list_[i];
      cov = worldPointCovariance(state_, extR_, point_crossmat, cov);
      pv.var = cov;
      pv.body_var = body_cov_list_[i];
    }
    ptpl_list_.clear();

    // double t1 = omp_get_wtime();

    BuildResidualListOMP(pv_list_, ptpl_list_);

    // build_residual_time += omp_get_wtime() - t1;

    for (int i = 0; i < ptpl_list_.size(); i++)
    {
      total_residual += fabs(ptpl_list_[i].dis_to_plane_);
    }
    last_total_residual = total_residual;
    effct_feat_num_ = ptpl_list_.size();
    last_effective_feature_num_ = effct_feat_num_;
    const double average_residual = effct_feat_num_ > 0 ? last_total_residual / effct_feat_num_ : 0.0;
    last_average_residual_ = average_residual;

    const bool too_few_features = effct_feat_num_ == 0 || (config_setting_.min_effective_features_ > 0 && effct_feat_num_ < config_setting_.min_effective_features_);
    const bool residual_too_high =
        !std::isfinite(average_residual) || (config_setting_.max_average_residual_ > 0.0 && average_residual > config_setting_.max_average_residual_);
    if (too_few_features || residual_too_high)
    {
      last_measurement_reliable_ = false;
      state_ = state_before_scan;
      consecutive_bad_measurements_++;
      const bool trigger_occlusion_guard =
          config_setting_.occlusion_guard_min_bad_frames_ > 0 &&
          config_setting_.occlusion_guard_freeze_frames_ > 0 &&
          consecutive_bad_measurements_ >= config_setting_.occlusion_guard_min_bad_frames_;
      if (trigger_occlusion_guard)
      {
        freeze_remaining_frames_ = config_setting_.occlusion_guard_freeze_frames_;
        std::cout << "[ LIO ] Occlusion guard triggered: consecutive bad frames=" << consecutive_bad_measurements_
                  << ", freeze_frames=" << freeze_remaining_frames_
                  << ", effective feature num=" << effct_feat_num_
                  << ", average residual=" << average_residual << std::endl;
      }
      if (log_feature_stats_this_scan)
      {
        std::cout << "[ LIO ] Skip EKF update: effective feature num=" << effct_feat_num_
                  << ", average residual=" << average_residual
                  << ", min_effective_features=" << config_setting_.min_effective_features_
                  << ", max_average_residual=" << config_setting_.max_average_residual_
                  << ", consecutive_bad_frames=" << consecutive_bad_measurements_ << std::endl;
      }
      break;
    }

    /*** Computation of Measuremnt Jacobian matrix H and measurents covarience
     * ***/
    MatrixXd Hsub(effct_feat_num_, 6);
    MatrixXd Hsub_T_R_inv(6, effct_feat_num_);
    VectorXd R_inv(effct_feat_num_);
    VectorXd meas_vec(effct_feat_num_);
    meas_vec.setZero();
    DistanceExposureWeightStats de_weight_stats;
    for (int i = 0; i < effct_feat_num_; i++)
    {
      auto &ptpl = ptpl_list_[i];
      V3D point_this(ptpl.point_b_);
      point_this = extR_ * point_this + extT_;
      V3D point_body(ptpl.point_b_);
      M3D point_crossmat;
      point_crossmat << SKEW_SYM_MATRX(point_this);

      /*** get the normal vector of closest surface/corner ***/

      V3D point_world = state_propagat.rot_end * point_this + state_propagat.pos_end;
      Eigen::Matrix<double, 1, 6> J_nq;
      J_nq.block<1, 3>(0, 0) = point_world - ptpl_list_[i].center_;
      J_nq.block<1, 3>(0, 3) = -ptpl_list_[i].normal_;

      M3D var;
      // V3D normal_b = state_.rot_end.inverse() * ptpl_list_[i].normal_;
      // V3D point_b = ptpl_list_[i].point_b_;
      // double cos_theta = fabs(normal_b.dot(point_b) / point_b.norm());
      // ptpl_list_[i].body_cov_ = ptpl_list_[i].body_cov_ * (1.0 / cos_theta) * (1.0 / cos_theta);

      // point_w cov
      // var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_ * (state_propagat.rot_end * extR_).transpose() +
      //       state_propagat.cov.block<3, 3>(3, 3) + (-point_crossmat) * state_propagat.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose();

      // point_w cov (another_version)
      // var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_ * (state_propagat.rot_end * extR_).transpose() +
      //       state_propagat.cov.block<3, 3>(3, 3) - point_crossmat * state_propagat.cov.block<3, 3>(0, 0) * point_crossmat;

      // point_body cov
      var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_ * (state_propagat.rot_end * extR_).transpose();

      double sigma_l = J_nq * ptpl_list_[i].plane_var_ * J_nq.transpose();

      const double variance = 0.001 + sigma_l + ptpl_list_[i].normal_.dot(var * ptpl_list_[i].normal_);
      const double base_r_inv = std::isfinite(variance) && variance > 1e-12 ? 1.0 / variance : 0.0;
      const double de_weight = computeDistanceExposureWeight(ptpl, config_setting_);
      ptpl.distance_exposure_weight_ = de_weight;
      R_inv(i) = base_r_inv * de_weight;
      updateDistanceExposureWeightStats(de_weight_stats, ptpl, de_weight);
      // R_inv(i) = 1.0 / (sigma_l + ptpl_list_[i].normal_.transpose() * var * ptpl_list_[i].normal_);

      /*** calculate the Measuremnt Jacobian matrix H ***/
      V3D A(point_crossmat * state_.rot_end.transpose() * ptpl_list_[i].normal_);
      Hsub.row(i) << VEC_FROM_ARRAY(A), ptpl_list_[i].normal_[0], ptpl_list_[i].normal_[1], ptpl_list_[i].normal_[2];
      Hsub_T_R_inv.col(i) << A[0] * R_inv(i), A[1] * R_inv(i), A[2] * R_inv(i), ptpl_list_[i].normal_[0] * R_inv(i),
          ptpl_list_[i].normal_[1] * R_inv(i), ptpl_list_[i].normal_[2] * R_inv(i);
      meas_vec(i) = -ptpl_list_[i].dis_to_plane_;
    }
    const auto valid_weights = (R_inv.array().isFinite() && (R_inv.array() > 0.0)).count();
    if (valid_weights < effct_feat_num_)
    {
      // Do not accept a partial/invalid covariance model as a reliable update.
      state_ = state_before_scan;
      last_measurement_reliable_ = false;
      break;
    }
    if (iterCount == 0)
    {
      emitDistanceExposureWeightStats(de_weight_stats, config_setting_, scan_count, current_frame_time_);
    }
    EKF_stop_flg = false;
    flg_EKF_converged = false;
    /*** Iterative Kalman Filter Update ***/
    // auto &&Hsub_T = Hsub.transpose();
    auto &&HTz = Hsub_T_R_inv * meas_vec;
    // fout_dbg<<"HTz: "<<HTz<<endl;
    H_T_H.block<6, 6>(0, 0) = Hsub_T_R_inv * Hsub;
    // EigenSolver<Matrix<double, 6, 6>> es(H_T_H.block<6,6>(0,0));
    // Solve in prior-whitened coordinates; never invert the prior explicitly.
    using StateMatrix = Eigen::Matrix<double, DIM_STATE, DIM_STATE>;
    const StateMatrix P = 0.5 * (state_before_scan.cov + state_before_scan.cov.transpose());
    Eigen::LLT<StateMatrix> prior(P);
    if (prior.info() != Eigen::Success || !P.allFinite() || !H_T_H.allFinite() || !HTz.allFinite())
    {
      state_ = state_before_scan;
      last_measurement_reliable_ = false;
      break;
    }
    const StateMatrix L = prior.matrixL();
    const StateMatrix whitened = StateMatrix::Identity() + L.transpose() * H_T_H * L;
    Eigen::LLT<StateMatrix> solver(0.5 * (whitened + whitened.transpose()));
    if (solver.info() != Eigen::Success)
    {
      state_ = state_before_scan;
      last_measurement_reliable_ = false;
      break;
    }
    const StateMatrix K_1 = L * solver.solve(L.transpose());
    G.block<DIM_STATE, 6>(0, 0) = K_1.block<DIM_STATE, 6>(0, 0) * H_T_H.block<6, 6>(0, 0);
    auto vec = state_propagat - state_;
    VD(DIM_STATE)
    solution = K_1.block<DIM_STATE, 6>(0, 0) * HTz + vec.block<DIM_STATE, 1>(0, 0) - G.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);
    int minRow, minCol;
    if (!solution.allFinite() || !K_1.allFinite())
    {
      state_ = state_before_scan;
      last_measurement_reliable_ = false;
      break;
    }
    state_ += solution;
    auto rot_add = solution.block<3, 1>(0, 0);
    auto t_add = solution.block<3, 1>(3, 0);
    if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) { flg_EKF_converged = true; }
    V3D euler_cur = state_.rot_end.eulerAngles(2, 1, 0);

    /*** Rematch Judgement ***/

    if (flg_EKF_converged || ((rematch_num == 0) && (iterCount == (config_setting_.max_iterations_ - 2)))) { rematch_num++; }

    /*** Convergence Judgements and Covariance Update ***/
    if (!EKF_stop_flg && (rematch_num >= 2 || (iterCount == config_setting_.max_iterations_ - 1)))
    {
      /*** Covariance Update ***/
      // _state.cov = (I_STATE - G) * _state.cov;
      // Algebraically equivalent posterior at the current linearization point.
      // The inherited manifold prior/reset convention is retained for now.
      state_.cov = 0.5 * (K_1 + K_1.transpose());
      Eigen::LLT<StateMatrix> posterior(state_.cov);
      if (posterior.info() != Eigen::Success || !state_.cov.allFinite())
      {
        state_ = state_before_scan;
        last_measurement_reliable_ = false;
        break;
      }
      // total_distance += (_state.pos_end - position_last).norm();
      position_last_ = state_.pos_end;
      geoQuat_ = tf::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));

      // VD(DIM_STATE) K_sum  = K.rowwise().sum();
      // VD(DIM_STATE) P_diag = _state.cov.diagonal();
      EKF_stop_flg = true;
    }
    if (EKF_stop_flg) break;
  }

  if (log_feature_stats_this_scan)
  {
    cout << "[ LIO ] Raw feature num: " << feats_undistort_->size() << ", downsampled feature num:" << feats_down_size_
         << " effective feature num: " << last_effective_feature_num_ << " average residual: " << last_average_residual_ << endl;
  }

  if (last_measurement_reliable_)
  {
    consecutive_bad_measurements_ = 0;
  }

  // double t2 = omp_get_wtime();
  // scan_count++;
  // ekf_time = t2 - t0 - build_residual_time;

  // ave_build_residual_time = ave_build_residual_time * (scan_count - 1) / scan_count + build_residual_time / scan_count;
  // ave_ekf_time = ave_ekf_time * (scan_count - 1) / scan_count + ekf_time / scan_count;

  // cout << "[ Mapping ] ekf_time: " << ekf_time << "s, build_residual_time: " << build_residual_time << "s" << endl;
  // cout << "[ Mapping ] ave_ekf_time: " << ave_ekf_time << "s, ave_build_residual_time: " << ave_build_residual_time << "s" << endl;
}

void VoxelMapManager::TransformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud,
                                     pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud)
{
  pcl::PointCloud<pcl::PointXYZI>().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR_ * p + extT_) + t);
    pcl::PointXYZI pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void VoxelMapManager::BuildVoxelMap()
{
  float voxel_size = config_setting_.max_voxel_size_;
  float planer_threshold = config_setting_.planner_threshold_;
  int max_layer = config_setting_.max_layer_;
  int max_points_num = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = convertToIntVectorSafe(config_setting_.layer_init_num_);

  std::vector<pointWithVar> input_points;

  for (size_t i = 0; i < feats_down_world_->size(); i++)
  {
    pointWithVar pv;
    pv.point_w << feats_down_world_->points[i].x, feats_down_world_->points[i].y, feats_down_world_->points[i].z;
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    M3D var;
    calcBodyCov(point_this, config_setting_.dept_err_, config_setting_.beam_err_, var);
    M3D point_crossmat;
    point_this = extR_ * point_this + extT_;
    point_crossmat << SKEW_SYM_MATRX(point_this);
    var = worldPointCovariance(state_, extR_, point_crossmat, var);
    pv.var = var;
    input_points.push_back(pv);
  }

  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const pointWithVar p_v = input_points[i];
    int64_t loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = static_cast<int64_t>(std::floor(p_v.point_w[j] / voxel_size));
    }
    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
    }
    else
    {
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->quater_length_ = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
    }
  }
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); ++iter)
  {
    iter->second->init_octo_tree();
  }
}

V3F VoxelMapManager::RGBFromVoxel(const V3D &input_point)
{
  int64_t loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = floor(input_point[j] / config_setting_.max_voxel_size_);
  }

  VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
  int64_t ind = loc_xyz[0] + loc_xyz[1] + loc_xyz[2];
  uint k((ind + 100000) % 3);
  V3F RGB((k == 0) * 255.0, (k == 1) * 255.0, (k == 2) * 255.0);
  // cout<<"RGB: "<<RGB.transpose()<<endl;
  return RGB;
}

void VoxelMapManager::UpdateVoxelMap(const std::vector<pointWithVar> &input_points)
{
  float voxel_size = config_setting_.max_voxel_size_;
  float planer_threshold = config_setting_.planner_threshold_;
  int max_layer = config_setting_.max_layer_;
  int max_points_num = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = convertToIntVectorSafe(config_setting_.layer_init_num_);
  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const pointWithVar p_v = input_points[i];
    int64_t loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = static_cast<int64_t>(std::floor(p_v.point_w[j] / voxel_size));
    }
    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end()) { voxel_map_[position]->UpdateOctoTree(p_v); }
    else
    {
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
      voxel_map_[position]->quater_length_ = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      voxel_map_[position]->UpdateOctoTree(p_v);
    }
  }
}

void VoxelMapManager::BuildResidualListOMP(std::vector<pointWithVar> &pv_list, std::vector<PointToPlane> &ptpl_list)
{
  int max_layer = config_setting_.max_layer_;
  double voxel_size = config_setting_.max_voxel_size_;
  double sigma_num = config_setting_.sigma_num_;
  ptpl_list.clear();
  std::vector<PointToPlane> all_ptpl_list(pv_list.size());
  std::vector<std::uint8_t> useful_ptpl(pv_list.size(), 0);
  std::vector<size_t> index(pv_list.size());
  for (size_t i = 0; i < index.size(); ++i)
  {
    index[i] = i;
    useful_ptpl[i] = false;
  }
  #ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
    #pragma omp parallel for
  #endif
  for (int i = 0; i < index.size(); i++)
  {
    pointWithVar &pv = pv_list[i];
    int64_t loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = static_cast<int64_t>(std::floor(pv.point_w[j] / voxel_size));
    }
    VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      VoxelOctoTree *current_octo = iter->second;
      PointToPlane single_ptpl;
      bool is_sucess = false;
      double prob = 0;
      build_single_residual(pv, current_octo, 0, is_sucess, prob, single_ptpl);
      if (!is_sucess)
      {
        VOXEL_LOCATION near_position = position;
        if (pv.point_w[0] > (current_octo->voxel_center_[0] + current_octo->quater_length_)) { near_position.x = near_position.x + 1; }
        else if (pv.point_w[0] < (current_octo->voxel_center_[0] - current_octo->quater_length_)) { near_position.x = near_position.x - 1; }
        if (pv.point_w[1] > (current_octo->voxel_center_[1] + current_octo->quater_length_)) { near_position.y = near_position.y + 1; }
        else if (pv.point_w[1] < (current_octo->voxel_center_[1] - current_octo->quater_length_)) { near_position.y = near_position.y - 1; }
        if (pv.point_w[2] > (current_octo->voxel_center_[2] + current_octo->quater_length_)) { near_position.z = near_position.z + 1; }
        else if (pv.point_w[2] < (current_octo->voxel_center_[2] - current_octo->quater_length_)) { near_position.z = near_position.z - 1; }
        auto iter_near = voxel_map_.find(near_position);
        if (iter_near != voxel_map_.end()) { build_single_residual(pv, iter_near->second, 0, is_sucess, prob, single_ptpl); }
      }
      if (is_sucess)
      {
        useful_ptpl[i] = 1;
        all_ptpl_list[i] = single_ptpl;
      }
    }
  }
  for (size_t i = 0; i < useful_ptpl.size(); i++)
  {
    if (useful_ptpl[i]) { ptpl_list.push_back(all_ptpl_list[i]); }
  }
}

void VoxelMapManager::build_single_residual(pointWithVar &pv, const VoxelOctoTree *current_octo, const int current_layer, bool &is_sucess,
                                            double &prob, PointToPlane &single_ptpl)
{
  int max_layer = config_setting_.max_layer_;
  double sigma_num = config_setting_.sigma_num_;

  double radius_k = 3;
  Eigen::Vector3d p_w = pv.point_w;
  if (current_octo->plane_ptr_->is_plane_)
  {
    VoxelPlane &plane = *current_octo->plane_ptr_;
    Eigen::Vector3d p_world_to_center = p_w - plane.center_;
    float dis_to_plane = fabs(plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_);
    float dis_to_center = (plane.center_(0) - p_w(0)) * (plane.center_(0) - p_w(0)) + (plane.center_(1) - p_w(1)) * (plane.center_(1) - p_w(1)) +
                          (plane.center_(2) - p_w(2)) * (plane.center_(2) - p_w(2));
    const double range_dis = std::sqrt(std::max(0.0, static_cast<double>(dis_to_center) - static_cast<double>(dis_to_plane) * dis_to_plane));

    if (range_dis <= radius_k * plane.radius_)
    {
      Eigen::Matrix<double, 1, 6> J_nq;
      J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
      J_nq.block<1, 3>(0, 3) = -plane.normal_;
      double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
      sigma_l += plane.normal_.transpose() * pv.var * plane.normal_;
      if (std::isfinite(sigma_l) && sigma_l > 1e-12 && dis_to_plane < sigma_num * std::sqrt(sigma_l))
      {
        is_sucess = true;
        double this_prob = 1.0 / (sqrt(sigma_l)) * exp(-0.5 * dis_to_plane * dis_to_plane / sigma_l);
        if (this_prob > prob)
        {
          prob = this_prob;
          pv.normal = plane.normal_;
          single_ptpl.body_cov_ = pv.body_var;
          single_ptpl.point_b_ = pv.point_b;
          single_ptpl.point_w_ = pv.point_w;
          single_ptpl.plane_var_ = plane.plane_var_;
          single_ptpl.normal_ = plane.normal_;
          single_ptpl.center_ = plane.center_;
          single_ptpl.d_ = plane.d_;
          single_ptpl.layer_ = current_layer;
          single_ptpl.dis_to_plane_ = plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_;
	          single_ptpl.exposure_id_ = pv.exposure_id;
	          single_ptpl.has_exposure_id_ = pv.has_exposure_id;
	          single_ptpl.range_m_ = pv.range_m;
	          single_ptpl.distance_exposure_weight_ = pv.distance_exposure_weight;
	          single_ptpl.segment_id_ = pv.segment_id;
	          single_ptpl.has_segment_id_ = pv.has_segment_id;
	        }
        return;
      }
      else
      {
        // is_sucess = false;
        return;
      }
    }
    else
    {
      // is_sucess = false;
      return;
    }
  }
  else
  {
    if (current_layer < max_layer)
    {
      for (size_t leafnum = 0; leafnum < 8; leafnum++)
      {
        if (current_octo->leaves_[leafnum] != nullptr)
        {

          VoxelOctoTree *leaf_octo = current_octo->leaves_[leafnum];
          build_single_residual(pv, leaf_octo, current_layer + 1, is_sucess, prob, single_ptpl);
        }
      }
      return;
    }
    else { return; }
  }
}

void VoxelMapManager::pubVoxelMap()
{
  double max_trace = 0.25;
  double pow_num = 0.2;
  rclcpp::Rate loop(500);
  float use_alpha = 0.8;
  visualization_msgs::msg::MarkerArray voxel_plane;
  voxel_plane.markers.reserve(1000000);
  std::vector<VoxelPlane> pub_plane_list;
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); iter++)
  {
    GetUpdatePlane(iter->second, config_setting_.max_layer_, pub_plane_list);
  }
  for (size_t i = 0; i < pub_plane_list.size(); i++)
  {
    V3D plane_cov = pub_plane_list[i].plane_var_.block<3, 3>(0, 0).diagonal();
    double trace = plane_cov.sum();
    if (trace >= max_trace) { trace = max_trace; }
    trace = trace * (1.0 / max_trace);
    trace = pow(trace, pow_num);
    uint8_t r, g, b;
    mapJet(trace, 0, 1, r, g, b);
    Eigen::Vector3d plane_rgb(r / 256.0, g / 256.0, b / 256.0);
    double alpha;
    if (pub_plane_list[i].is_plane_) { alpha = use_alpha; }
    else { alpha = 0; }
    pubSinglePlane(voxel_plane, "plane", pub_plane_list[i], alpha, plane_rgb);
  }
  voxel_map_pub_->publish(voxel_plane);
  loop.sleep();
}

void VoxelMapManager::GetUpdatePlane(const VoxelOctoTree *current_octo, const int pub_max_voxel_layer, std::vector<VoxelPlane> &plane_list)
{
  if (current_octo->layer_ > pub_max_voxel_layer) { return; }
  if (current_octo->plane_ptr_->is_update_) { plane_list.push_back(*current_octo->plane_ptr_); }
  if (current_octo->layer_ < current_octo->max_layer_)
  {
    if (!current_octo->plane_ptr_->is_plane_)
    {
      for (size_t i = 0; i < 8; i++)
      {
        if (current_octo->leaves_[i] != nullptr) { GetUpdatePlane(current_octo->leaves_[i], pub_max_voxel_layer, plane_list); }
      }
    }
  }
  return;
}

void VoxelMapManager::pubSinglePlane(visualization_msgs::msg::MarkerArray &plane_pub, const std::string plane_ns, const VoxelPlane &single_plane,
                                     const float alpha, const Eigen::Vector3d rgb)
{
  visualization_msgs::msg::Marker plane;
  plane.header.frame_id = "camera_init";
  plane.header.stamp = rclcpp::Time();
  plane.ns = plane_ns;
  plane.id = single_plane.id_;
  plane.type = visualization_msgs::msg::Marker::CYLINDER;
  plane.action = visualization_msgs::msg::Marker::ADD;
  plane.pose.position.x = single_plane.center_[0];
  plane.pose.position.y = single_plane.center_[1];
  plane.pose.position.z = single_plane.center_[2];
  geometry_msgs::msg::Quaternion q;
  CalcVectQuation(single_plane.x_normal_, single_plane.y_normal_, single_plane.normal_, q);
  plane.pose.orientation = q;
  plane.scale.x = 3 * sqrt(single_plane.max_eigen_value_);
  plane.scale.y = 3 * sqrt(single_plane.mid_eigen_value_);
  plane.scale.z = 2 * sqrt(single_plane.min_eigen_value_);
  plane.color.a = alpha;
  plane.color.r = rgb(0);
  plane.color.g = rgb(1);
  plane.color.b = rgb(2);
  plane.lifetime = rclcpp::Duration::from_seconds(0.01);
  plane_pub.markers.push_back(plane);
}

void VoxelMapManager::CalcVectQuation(const Eigen::Vector3d &x_vec, const Eigen::Vector3d &y_vec, const Eigen::Vector3d &z_vec,
                                      geometry_msgs::msg::Quaternion &q)
{
  Eigen::Matrix3d rot;
  rot << x_vec(0), x_vec(1), x_vec(2), y_vec(0), y_vec(1), y_vec(2), z_vec(0), z_vec(1), z_vec(2);
  Eigen::Matrix3d rotation = rot.transpose();
  Eigen::Quaterniond eq(rotation);
  q.w = eq.w();
  q.x = eq.x();
  q.y = eq.y();
  q.z = eq.z();
}

void VoxelMapManager::mapJet(double v, double vmin, double vmax, uint8_t &r, uint8_t &g, uint8_t &b)
{
  r = 255;
  g = 255;
  b = 255;

  if (v < vmin) { v = vmin; }

  if (v > vmax) { v = vmax; }

  double dr, dg, db;

  if (v < 0.1242)
  {
    db = 0.504 + ((1. - 0.504) / 0.1242) * v;
    dg = dr = 0.;
  }
  else if (v < 0.3747)
  {
    db = 1.;
    dr = 0.;
    dg = (v - 0.1242) * (1. / (0.3747 - 0.1242));
  }
  else if (v < 0.6253)
  {
    db = (0.6253 - v) * (1. / (0.6253 - 0.3747));
    dg = 1.;
    dr = (v - 0.3747) * (1. / (0.6253 - 0.3747));
  }
  else if (v < 0.8758)
  {
    db = 0.;
    dr = 1.;
    dg = (0.8758 - v) * (1. / (0.8758 - 0.6253));
  }
  else
  {
    db = 0.;
    dg = 0.;
    dr = 1. - (v - 0.8758) * ((1. - 0.504) / (1. - 0.8758));
  }

  r = (uint8_t)(255 * dr);
  g = (uint8_t)(255 * dg);
  b = (uint8_t)(255 * db);
}

void VoxelMapManager::mapSliding()
{
  if((position_last_ - last_slide_position).norm() < config_setting_.sliding_thresh)
  {
    if (config_setting_.log_map_sliding_)
    {
      std::cout<<RED<<"[DEBUG]: Last sliding length "<<(position_last_ - last_slide_position).norm()<<RESET<<"\n";
    }
    return;
  }

  //get global id now
  last_slide_position = position_last_;
  double t_sliding_start = omp_get_wtime();
  int64_t loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = static_cast<int64_t>(std::floor(position_last_[j] / config_setting_.max_voxel_size_));
  }
  // VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);//discrete global
  clearMemOutOfMap((int64_t)loc_xyz[0] + config_setting_.half_map_size, (int64_t)loc_xyz[0] - config_setting_.half_map_size,
                    (int64_t)loc_xyz[1] + config_setting_.half_map_size, (int64_t)loc_xyz[1] - config_setting_.half_map_size,
                    (int64_t)loc_xyz[2] + config_setting_.half_map_size, (int64_t)loc_xyz[2] - config_setting_.half_map_size);
  double t_sliding_end = omp_get_wtime();
  if (config_setting_.log_map_sliding_)
  {
    std::cout<<RED<<"[DEBUG]: Map sliding using "<<t_sliding_end - t_sliding_start<<" secs"<<RESET<<"\n";
  }
  return;
}

void VoxelMapManager::clearMemOutOfMap(const int& x_max,const int& x_min,const int& y_max,const int& y_min,const int& z_max,const int& z_min )
{
  int delete_voxel_cout = 0;
  // double delete_time = 0;
  // double last_delete_time = 0;
  for (auto it = voxel_map_.begin(); it != voxel_map_.end(); )
  {
    const VOXEL_LOCATION& loc = it->first;
    bool should_remove = loc.x > x_max || loc.x < x_min || loc.y > y_max || loc.y < y_min || loc.z > z_max || loc.z < z_min;
    if (should_remove){
      // last_delete_time = omp_get_wtime();
      delete it->second;
      it = voxel_map_.erase(it);
      // delete_time += omp_get_wtime() - last_delete_time;
      delete_voxel_cout++;
    } else {
      ++it;
    }
  }
  if (config_setting_.log_map_sliding_)
  {
    std::cout<<RED<<"[DEBUG]: Delete "<<delete_voxel_cout<<" root voxels"<<RESET<<"\n";
  }
  // std::cout<<RED<<"[DEBUG]: Delete "<<delete_voxel_cout<<" voxels using "<<delete_time<<" s"<<RESET<<"\n";
}
