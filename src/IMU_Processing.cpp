/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "IMU_Processing.h"
#include "fast_livo/deskew/roi_timing.h"
#include <rcpputils/asserts.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

const bool time_list(PointType &x, PointType &y) { return (x.curvature < y.curvature); }

ImuProcess::ImuProcess() : Eye3d(M3D::Identity()),
                           Zero3d(0, 0, 0), b_first_frame(true), imu_need_init(true)
{
  init_iter_num = 1;
  cov_acc = V3D(0.1, 0.1, 0.1);
  cov_gyr = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr = V3D(0.1, 0.1, 0.1);
  cov_bias_acc = V3D(0.1, 0.1, 0.1);
  cov_inv_expo = 0.2;
  mean_acc = V3D(0, 0, -1.0);
  mean_gyr = V3D(0, 0, 0);
  angvel_last = Zero3d;
  acc_s_last = Zero3d;
  Lid_offset_to_IMU = Zero3d;
  Lid_rot_to_IMU = Eye3d;
  last_imu.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

ImuProcess::~ImuProcess() {}

void ImuProcess::set_startup_logging(bool enabled) { log_startup_status = enabled; }

void ImuProcess::configure_undistort_diagnostics(bool enabled,
                                                 int log_interval_ms,
                                                 double trigger_rotation_deg,
                                                 double trigger_point_offset_m)
{
  undistort_diagnostics_enabled = enabled;
  undistort_diagnostics_log_interval_ms = std::max(0, log_interval_ms);
  undistort_trigger_rotation_deg = std::max(0.0, trigger_rotation_deg);
  undistort_trigger_point_offset_m = std::max(0.0, trigger_point_offset_m);
}

void ImuProcess::Reset()
{
  if (log_startup_status)
  {
    RCLCPP_WARN(rclcpp::get_logger(""), "Reset ImuProcess");
  }
  mean_acc = V3D(0, 0, -1.0);
  mean_gyr = V3D(0, 0, 0);
  angvel_last = Zero3d;
  acc_s_last = Zero3d;
  last_prop_end_time = 0.0;
  imu_time_init = false;
  imu_need_init = true;
  init_iter_num = 1;
  IMUpose.clear();
  last_imu.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuProcess::disable_imu()
{
  cout << "IMU Disabled !!!!!" << endl;
  imu_en = false;
  imu_need_init = false;
}

void ImuProcess::disable_gravity_est()
{
  cout << "Online Gravity Estimation Disabled !!!!!" << endl;
  gravity_est_en = false;
}

void ImuProcess::disable_bias_est()
{
  cout << "Bias Estimation Disabled !!!!!" << endl;
  ba_bg_est_en = false;
}

void ImuProcess::disable_exposure_est()
{
  cout << "Online Time Offset Estimation Disabled !!!!!" << endl;
  exposure_estimate_en = false;
}

void ImuProcess::set_extrinsic(const MD(4, 4) & T)
{
  Lid_offset_to_IMU = T.block<3, 1>(0, 3);
  Lid_rot_to_IMU = T.block<3, 3>(0, 0);
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lid_offset_to_IMU = transl;
  Lid_rot_to_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lid_offset_to_IMU = transl;
  Lid_rot_to_IMU = rot;
}

void ImuProcess::set_gyr_cov_scale(const V3D &scaler) { cov_gyr = scaler; }

void ImuProcess::set_acc_cov_scale(const V3D &scaler) { cov_acc = scaler; }

void ImuProcess::set_gyr_bias_cov(const V3D &b_g) { cov_bias_gyr = b_g; }

void ImuProcess::set_inv_expo_cov(const double &inv_expo) { cov_inv_expo = inv_expo; }

void ImuProcess::set_acc_bias_cov(const V3D &b_a) { cov_bias_acc = b_a; }

void ImuProcess::set_imu_init_frame_num(const int &num) { MAX_INI_COUNT = num; }

void ImuProcess::IMU_init(const MeasureGroup &meas, StatesGroup &state_inout, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  if (log_startup_status)
  {
    RCLCPP_INFO(rclcpp::get_logger(""), "IMU Initializing: %.1f %%", double(N) / MAX_INI_COUNT * 100);
  }
  V3D cur_acc, cur_gyr;

  if (b_first_frame)
  {
    Reset();
    N = 1;
    b_first_frame = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    // first_lidar_time = meas.lidar_frame_beg_time;
    // cout<<"init acc norm: "<<mean_acc.norm()<<endl;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc += (cur_acc - mean_acc) / N;
    mean_gyr += (cur_gyr - mean_gyr) / N;

    // cov_acc = cov_acc * (N - 1.0) / N + (cur_acc -
    // mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N); cov_gyr
    // = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr -
    // mean_gyr) * (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N++;
  }
  IMU_mean_acc_norm = mean_acc.norm();
  if (!std::isfinite(IMU_mean_acc_norm) || IMU_mean_acc_norm < 1e-8 || !mean_gyr.allFinite())
    throw std::runtime_error("Invalid IMU initialization measurements");
  state_inout.gravity = -mean_acc / IMU_mean_acc_norm * G_m_s2;
  state_inout.rot_end = Eye3d; // Exp(mean_acc.cross(V3D(0, 0, -1 / scale_gravity)));
  state_inout.bias_g = Zero3d; // mean_gyr;

  last_imu = meas.imu.back();
}

void ImuProcess::Forward_without_imu(LidarMeasureGroup &meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out)
{
  pcl_out = *(meas.lidar);
  if (pcl_out.empty()) return;
  /*** sort point clouds by offset time ***/
  const double &pcl_beg_time = meas.lidar_frame_beg_time;
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  const double &pcl_end_time = pcl_beg_time + pcl_out.points.back().curvature / double(1000);
  meas.last_lio_update_time = pcl_end_time;
  const double &pcl_end_offset_time = pcl_out.points.back().curvature / double(1000);

  MD(DIM_STATE, DIM_STATE) F_x, cov_w;
  double dt = 0;

  if (b_first_frame)
  {
    dt = 0.1;
    b_first_frame = false;
  }
  else { dt = pcl_beg_time - time_last_scan; }

  time_last_scan = pcl_beg_time;
  // for (size_t i = 0; i < pcl_out->points.size(); i++) {
  //   if (dt < pcl_out->points[i].curvature) {
  //     dt = pcl_out->points[i].curvature;
  //   }
  // }
  // dt = dt / (double)1000;
  // std::cout << "dt:" << dt << std::endl;
  // double dt = pcl_out->points.back().curvature / double(1000);

  /* covariance propagation */
  // M3D acc_avr_skew;
  M3D Exp_f = Exp(state_inout.bias_g, dt);

  F_x.setIdentity();
  cov_w.setZero();

  F_x.block<3, 3>(0, 0) = Exp(state_inout.bias_g, -dt);
  F_x.block<3, 3>(0, 10) = Eye3d * dt;
  F_x.block<3, 3>(3, 7) = Eye3d * dt;
  // F_x.block<3, 3>(6, 0)  = - R_imu * acc_avr_skew * dt;
  // F_x.block<3, 3>(6, 12) = - R_imu * dt;
  // F_x.block<3, 3>(6, 15) = Eye3d * dt;

  cov_w.block<3, 3>(10, 10).diagonal() = cov_gyr * dt * dt; // for omega in constant model
  cov_w.block<3, 3>(7, 7).diagonal() = cov_acc * dt * dt; // for velocity in constant model
  // cov_w.block<3, 3>(6, 6) =
  //     R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
  // cov_w.block<3, 3>(9, 9).diagonal() =
  //     cov_bias_gyr * dt * dt; // bias gyro covariance
  // cov_w.block<3, 3>(12, 12).diagonal() =
  //     cov_bias_acc * dt * dt; // bias acc covariance

  // std::cout << "before propagete:" << state_inout.cov.diagonal().transpose()
  //           << std::endl;
  state_inout.cov = F_x * state_inout.cov * F_x.transpose() + cov_w;
  // std::cout << "cov_w:" << cov_w.diagonal().transpose() << std::endl;
  // std::cout << "after propagete:" << state_inout.cov.diagonal().transpose()
  //           << std::endl;
  state_inout.rot_end = state_inout.rot_end * Exp_f;
  state_inout.pos_end = state_inout.pos_end + state_inout.vel_end * dt;

  if (lidar_type != L515)
  {
    auto it_pcl = pcl_out.points.end() - 1;
    double dt_j = 0.0;
    for(; it_pcl != pcl_out.points.begin(); it_pcl--)
    {
        dt_j= pcl_end_offset_time - it_pcl->curvature/double(1000);
        M3D R_jk(Exp(state_inout.bias_g, - dt_j));
        V3D P_j(it_pcl->x, it_pcl->y, it_pcl->z);
        // Using rotation and translation to un-distort points
        V3D p_jk;
        p_jk = - state_inout.rot_end.transpose() * state_inout.vel_end * dt_j;
  
        V3D P_compensate =  R_jk * P_j + p_jk;
  
        /// save Undistorted points and their rotation
        it_pcl->x = P_compensate(0);
        it_pcl->y = P_compensate(1);
        it_pcl->z = P_compensate(2);
    }
  }
}


void ImuProcess::UndistortPclByRoiTiming(LidarMeasureGroup &lidar_meas,
                                         StatesGroup &state_inout,
                                         PointCloudXYZI &pcl_out)
{
  std::string invalid_reason;
  if (!lidar_meas.has_valid_roi_timing ||
      !fast_livo::deskew::ValidateRoiTiming(lidar_meas.roi_point_timing,
                                            lidar_meas.pcl_proc_cur ? lidar_meas.pcl_proc_cur->points.size() : 0,
                                            &invalid_reason))
  {
    RCLCPP_ERROR(rclcpp::get_logger("imu_processing"),
                 "TRUE_ROI_DESKEW_REQUIRED_METADATA_MISSING: %s point_count=%zu timing_count=%zu",
                 invalid_reason.c_str(),
                 lidar_meas.pcl_proc_cur ? lidar_meas.pcl_proc_cur->points.size() : 0,
                 lidar_meas.roi_point_timing.size());
    throw std::runtime_error("TRUE_ROI_DESKEW_REQUIRED_METADATA_MISSING: " + invalid_reason);
  }
  UndistortPcl(lidar_meas, state_inout, pcl_out);
}

void ImuProcess::UndistortPcl(LidarMeasureGroup &lidar_meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out)
{
  constexpr double kTimeTolerance = 1e-6; // rounding only, not sensor-clock correction
  constexpr double kMaxImuGap = 0.05;      // 10 periods at nominal 200 Hz
  constexpr double kHistorySeconds = 0.5; // bounded predicted trajectory, not a smoother
  const MeasureGroup &meas = lidar_meas.measures.back();
  const double begin = last_prop_end_time;
  const double end = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;
  if (lidar_meas.lio_vio_flg == LIO) pcl_out.clear();
  if (!std::isfinite(begin) || !std::isfinite(end) || end < begin - kTimeTolerance)
    throw std::runtime_error("Non-monotonic IMU propagation target");

  auto raw = meas.imu;
  if (last_imu) raw.push_front(last_imu);
  if (meas.imu_right) raw.push_back(meas.imu_right);
  const auto stamp = [](const sensor_msgs::msg::Imu::ConstSharedPtr &p) {
    return stamp2Sec(p->header.stamp);
  };
  const auto gyro = [](const sensor_msgs::msg::Imu::ConstSharedPtr &p) {
    return V3D(p->angular_velocity.x, p->angular_velocity.y, p->angular_velocity.z);
  };
  const auto accel = [](const sensor_msgs::msg::Imu::ConstSharedPtr &p) {
    return V3D(p->linear_acceleration.x, p->linear_acceleration.y, p->linear_acceleration.z);
  };
  for (std::size_t i = 0; i < raw.size(); ++i)
  {
    if (!raw[i] || !std::isfinite(stamp(raw[i])) || !gyro(raw[i]).allFinite() || !accel(raw[i]).allFinite())
      throw std::runtime_error("Invalid IMU sample");
    if (i && stamp(raw[i]) < stamp(raw[i-1]))
      throw std::runtime_error("Out-of-order IMU samples in propagation");
  }
  raw.erase(std::unique(raw.begin(), raw.end(), [&](const auto &a, const auto &b) {
    return stamp(a) == stamp(b);
  }), raw.end());
  if (end > begin + kTimeTolerance &&
      (raw.size() < 2 || stamp(raw.front()) > begin + kTimeTolerance ||
       stamp(raw.back()) < end - kTimeTolerance))
    throw std::runtime_error("IMU samples do not bracket propagation interval");

  // Preflight coverage and gaps before modifying the filter state.
  double covered = begin;
  for (std::size_t i = 1; i < raw.size(); ++i)
  {
    const double t0 = stamp(raw[i-1]), t1 = stamp(raw[i]);
    const double a = std::max(begin, t0), b = std::min(end, t1);
    if (b <= a) continue;
    if (a > covered + kTimeTolerance || t1 - t0 > kMaxImuGap)
      throw std::runtime_error("IMU gap inside propagation interval");
    covered = b;
  }
  if (end > covered + kTimeTolerance)
    throw std::runtime_error("Incomplete IMU propagation coverage");

  StatesGroup next = state_inout;
  M3D R = next.rot_end;
  V3D p = next.pos_end, v = next.vel_end;
  V3D a_world = acc_s_last, w = angvel_last;

  // Re-anchor the previous predicted trajectory to the most recent corrected state.
  // This is a local relative-motion approximation, not a fixed-lag posterior smoother.
  if (!IMUpose.empty())
  {
    const auto &anchor = IMUpose.back();
    if (std::abs(anchor.offset_time - begin) > kTimeTolerance)
      throw std::runtime_error("IMU trajectory anchor mismatch");
    M3D old_R; old_R << MAT_FROM_ARRAY(anchor.rot);
    V3D old_p, old_v;
    old_p << VEC_FROM_ARRAY(anchor.pos);
    old_v << VEC_FROM_ARRAY(anchor.vel);
    const M3D correction = R * old_R.transpose();
    const V3D dv = v - correction * old_v;
    for (auto &knot : IMUpose)
    {
      M3D kr; kr << MAT_FROM_ARRAY(knot.rot);
      V3D kp, kv, ka, kw;
      kp << VEC_FROM_ARRAY(knot.pos);
      kv << VEC_FROM_ARRAY(knot.vel);
      ka << VEC_FROM_ARRAY(knot.acc);
      kw << VEC_FROM_ARRAY(knot.gyr);
      const M3D corrected_R = correction * kr;
      const V3D corrected_p = p + correction * (kp - old_p) + dv * (knot.offset_time - begin);
      const V3D corrected_v = correction * kv + dv;
      const V3D corrected_a = correction * ka;
      knot = set_pose6d(knot.offset_time, corrected_a, kw, corrected_v, corrected_p, corrected_R);
    }
  }
  else
  {
    IMUpose.push_back(set_pose6d(begin, a_world, w, v, p, R));
  }
  if (!imu_time_init)
  {
    next.inv_expo_time = 1.0;
    imu_time_init = true;
  }

  for (std::size_t i = 1; i < raw.size(); ++i)
  {
    const auto &head = raw[i-1];
    const auto &tail = raw[i];
    const double t0 = stamp(head), t1 = stamp(tail);
    const double ta = std::max(begin, t0), tb = std::min(end, t1);
    if (tb <= ta) continue;
    const double dt = tb - ta;
    const double alpha = ((ta - t0) + (tb - t0)) / (2.0 * (t1 - t0));
    w = (1.0 - alpha) * gyro(head) + alpha * gyro(tail) - next.bias_g;
    const V3D acc_body = ((1.0 - alpha) * accel(head) + alpha * accel(tail)) *
                         G_m_s2 / IMU_mean_acc_norm - next.bias_a;
    M3D acc_skew; acc_skew << SKEW_SYM_MATRX(acc_body);
    MD(DIM_STATE, DIM_STATE) F = MD(DIM_STATE, DIM_STATE)::Identity();
    MD(DIM_STATE, DIM_STATE) Q = MD(DIM_STATE, DIM_STATE)::Zero();
    F.block<3,3>(0,0) = Exp(w, -dt);
    if (ba_bg_est_en) F.block<3,3>(0,10) = -Eye3d * dt;
    F.block<3,3>(3,7) = Eye3d * dt;
    F.block<3,3>(7,0) = -R * acc_skew * dt;
    if (ba_bg_est_en) F.block<3,3>(7,13) = -R * dt;
    if (gravity_est_en) F.block<3,3>(7,16) = Eye3d * dt;
    if (exposure_estimate_en) Q(6,6) = cov_inv_expo * dt * dt;
    Q.block<3,3>(0,0).diagonal() = cov_gyr * dt * dt;
    Q.block<3,3>(7,7) = R * cov_acc.asDiagonal() * R.transpose() * dt * dt;
    Q.block<3,3>(10,10).diagonal() = cov_bias_gyr * dt * dt;
    Q.block<3,3>(13,13).diagonal() = cov_bias_acc * dt * dt;
    next.cov = (F * next.cov * F.transpose() + Q).eval();
    // Preserve the inherited nominal propagation/noise convention, but use the
    // same interval input for the trajectory interpolation and filter prediction.
    R = (R * Exp(w, dt)).eval();
    a_world = R * acc_body + next.gravity;
    p += v * dt + 0.5 * a_world * dt * dt;
    v += a_world * dt;
    IMUpose.push_back(set_pose6d(tb, a_world, w, v, p, R));
    if (fout_imu.is_open())
      fout_imu << stamp(head) - first_lidar_time << " " << w.transpose() << " " << acc_body.transpose() << '\n';
  }
  next.rot_end = R;
  next.pos_end = p;
  next.vel_end = v;
  next.cov = (0.5 * (next.cov + next.cov.transpose())).eval();
  if (!R.allFinite() || !p.allFinite() || !v.allFinite() || !next.cov.allFinite())
    throw std::runtime_error("Non-finite IMU propagation result");
  state_inout = next;
  last_prop_end_time = end;
  lidar_meas.last_lio_update_time = end;
  for (const auto &sample : raw)
    if (stamp(sample) <= end) last_imu = sample;
  angvel_last = w;
  acc_s_last = a_world;

  // Keep one knot before the history cutoff for interpolation at the boundary.
  auto cutoff = std::lower_bound(IMUpose.begin(), IMUpose.end(), end - kHistorySeconds,
      [](const Pose6D &k, double t) { return k.offset_time < t; });
  if (cutoff != IMUpose.begin()) --cutoff;
  IMUpose.erase(IMUpose.begin(), cutoff);

  if (lidar_meas.lio_vio_flg != LIO) return;
  if (!lidar_meas.pcl_proc_cur || lidar_meas.pcl_proc_cur->empty()) return;
  const bool roi = lidar_meas.true_roi_time_compensation_requested;
  if (roi && lidar_meas.reconstructed_reference_time_ns != 0 &&
      std::abs(fast_livo::deskew::NanosecondsToSeconds(lidar_meas.reconstructed_reference_time_ns) - end) > kTimeTolerance)
    throw std::runtime_error("ROI reference time disagrees with propagation target");

  const auto &points = lidar_meas.pcl_proc_cur->points;
  const auto point_time = [&](std::size_t i) {
    if (roi)
      return fast_livo::deskew::NanosecondsToSeconds(lidar_meas.roi_point_timing[i].point_absolute_time_ns);
    return (lidar_meas.point_times_relative_to_propagation ? begin : lidar_meas.lidar_frame_beg_time)
           + static_cast<double>(points[i].curvature) / 1000.0;
  };
  // Reject a scan rather than silently extrapolating outside the available trajectory.
  for (std::size_t i = 0; i < points.size(); ++i)
  {
    const double t = point_time(i);
    if (!std::isfinite(t) || t < IMUpose.front().offset_time - kTimeTolerance ||
        t > IMUpose.back().offset_time + kTimeTolerance)
    {
      RCLCPP_WARN(rclcpp::get_logger("imu_processing"),
                  "Dropping scan: point time %.9f outside trajectory [%.9f, %.9f]",
                  t, IMUpose.front().offset_time, IMUpose.back().offset_time);
      return;
    }
  }

  pcl_out = *lidar_meas.pcl_proc_cur;
  const M3D reference_R = Lid_rot_to_IMU.transpose() * R.transpose();
  const V3D reference_T = Lid_rot_to_IMU.transpose() * Lid_offset_to_IMU;
  for (std::size_t i = 0; i < pcl_out.size(); ++i)
  {
    const double t = std::clamp(point_time(i), IMUpose.front().offset_time, IMUpose.back().offset_time);
    auto right = std::upper_bound(IMUpose.begin(), IMUpose.end(), t,
        [](double time, const Pose6D &k) { return time < k.offset_time; });
    const auto &left = right == IMUpose.begin() ? IMUpose.front() : *(right - 1);
    M3D Ri; Ri << MAT_FROM_ARRAY(left.rot);
    V3D pi, vi; pi << VEC_FROM_ARRAY(left.pos); vi << VEC_FROM_ARRAY(left.vel);
    if (right != IMUpose.end())
    {
      V3D wi, ai; wi << VEC_FROM_ARRAY(right->gyr); ai << VEC_FROM_ARRAY(right->acc);
      const double dt = t - left.offset_time;
      Ri = (Ri * Exp(wi, dt)).eval();
      pi += vi * dt + 0.5 * ai * dt * dt;
    }
    auto &point = pcl_out.points[i];
    const V3D input(point.x, point.y, point.z);
    const V3D output = reference_R * (Ri * (Lid_rot_to_IMU * input + Lid_offset_to_IMU) + pi - p) - reference_T;
    if (!output.allFinite())
    {
      pcl_out.clear();
      return;
    }
    point.x = output.x(); point.y = output.y(); point.z = output.z();
  }
  lidar_meas.roi_time_compensation_applied = roi;
  if (roi && undistort_diagnostics_enabled)
    RCLCPP_INFO(rclcpp::get_logger("imu_processing"),
                "ROI deskew: %zu points, reference %.9f, trajectory knots %zu",
                pcl_out.size(), end, IMUpose.size());
}

void ImuProcess::Process2(LidarMeasureGroup &lidar_meas, StatesGroup &stat, PointCloudXYZI::Ptr cur_pcl_un_)
{
  double t1, t2, t3;
  t1 = omp_get_wtime();
  rcpputils::assert_true(lidar_meas.lidar != nullptr);
  if (!imu_en)
  {
    Forward_without_imu(lidar_meas, stat, *cur_pcl_un_);
    return;
  }

  if (lidar_meas.measures.empty())
    throw std::runtime_error("Missing synchronized measurement group");
  const MeasureGroup &meas = lidar_meas.measures.back();

  if (imu_need_init)
  {
    double pcl_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;
    cur_pcl_un_->clear();
    if (meas.imu.empty()) { return; }
    if (!std::isfinite(pcl_end_time) || stamp2Sec(meas.imu.back()->header.stamp) > pcl_end_time)
      throw std::runtime_error("Invalid IMU initialization target");
    /// The very first lidar frame
    IMU_init(meas, stat, init_iter_num);

    imu_need_init = true;

    last_imu = meas.imu.back();

    if (init_iter_num > MAX_INI_COUNT)
    {
      // cov_acc *= pow(G_m_s2 / mean_acc.norm(), 2);
      imu_need_init = false;
      last_prop_end_time = pcl_end_time;
      lidar_meas.last_lio_update_time = pcl_end_time;
      IMUpose.clear();
      if (log_startup_status)
      {
        RCLCPP_INFO(rclcpp::get_logger(""), "IMU Initials: Gravity: %.4f %.4f %.4f %.4f; acc covarience: "
                 "%.8f %.8f %.8f; gry covarience: %.8f %.8f %.8f \n",
                 stat.gravity[0], stat.gravity[1], stat.gravity[2], mean_acc.norm(), cov_acc[0], cov_acc[1], cov_acc[2], cov_gyr[0], cov_gyr[1],
                 cov_gyr[2]);
        RCLCPP_INFO(rclcpp::get_logger(""), "IMU Initials: ba covarience: %.8f %.8f %.8f; bg covarience: "
                 "%.8f %.8f %.8f",
                 cov_bias_acc[0], cov_bias_acc[1], cov_bias_acc[2], cov_bias_gyr[0], cov_bias_gyr[1], cov_bias_gyr[2]);
      }
      fout_imu.open(DEBUG_FILE_DIR("imu.txt"), ios::out);
    }

    return;
  }

  if (lidar_meas.true_roi_time_compensation_requested)
  {
    UndistortPclByRoiTiming(lidar_meas, stat, *cur_pcl_un_);
  }
  else
  {
    UndistortPcl(lidar_meas, stat, *cur_pcl_un_);
  }
  // cout << "[ IMU ] undistorted point num: " << cur_pcl_un_->size() << endl;
}
