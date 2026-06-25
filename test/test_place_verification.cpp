#include "fast_livo/place/place_verification_offline_runner.h"
#include "fast_livo/submap/archive_supervisor.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

using fast_livo::place::CandidateVerificationSubmap;
using fast_livo::place::PlaceCandidate;
using fast_livo::place::PlaceCandidateSubmapBuilder;
using fast_livo::place::PlaceVerificationOfflineRunner;
using fast_livo::place::VerificationConfig;
using fast_livo::place::VerificationEntry;
using fast_livo::place::VerificationRejectionReason;
using fast_livo::runtime::RuntimeState;

namespace
{
fast_livo::submap::ScanContextDescriptorType MakeDescriptor(const int rings, const int sectors)
{
  fast_livo::submap::ScanContextDescriptorType descriptor =
      fast_livo::submap::ScanContextDescriptorType::Zero(rings, sectors);
  for (int row = 0; row < rings; ++row)
  {
    for (int col = 0; col < sectors; ++col)
    {
      descriptor(row, col) = static_cast<float>((row + 1) * (col + 2));
    }
  }
  return descriptor;
}

PointCloudXYZI::ConstPtr MakeCloud(const Eigen::Vector3d &offset = Eigen::Vector3d::Zero())
{
  auto cloud = PointCloudXYZI::Ptr(new PointCloudXYZI());
  for (int i = 0; i < 24; ++i)
  {
    PointType point;
    point.x = static_cast<float>(offset.x() + 0.2 * i);
    point.y = static_cast<float>(offset.y() + 0.1 * (i % 4));
    point.z = static_cast<float>(offset.z() + 0.05 * (i % 5));
    point.intensity = static_cast<float>(i + 1);
    cloud->push_back(point);
  }
  return cloud;
}

VerificationEntry MakeVerificationEntry(const std::uint64_t keyframe_id,
                                        const std::uint64_t submap_id,
                                        const std::uint64_t epoch_id,
                                        const double stamp_sec,
                                        const double travel_distance_m,
                                        const bool committed,
                                        const bool descriptor_ready,
                                        const RuntimeState state,
                                        const fast_livo::submap::ScanContextDescriptorType &descriptor,
                                        const Eigen::Vector3d &translation = Eigen::Vector3d::Zero())
{
  VerificationEntry entry;
  entry.keyframe_id = keyframe_id;
  entry.keyframe_index = keyframe_id;
  entry.frame_num = keyframe_id;
  entry.submap_id = submap_id;
  entry.map_epoch_id = epoch_id;
  entry.stamp = rclcpp::Time(static_cast<std::int64_t>(stamp_sec * 1e9), RCL_ROS_TIME);
  entry.T_w_l = Eigen::Matrix4d::Identity();
  entry.T_w_l.block<3, 1>(0, 3) = translation;
  entry.travel_distance_m = travel_distance_m;
  entry.runtime_snapshot.state = state;
  entry.is_committed = committed;
  entry.descriptor_ready = descriptor_ready;
  entry.descriptor = descriptor;
  entry.keyframe_cloud = MakeCloud();
  return entry;
}

fast_livo::submap::ArchiveFrameInput MakeArchiveInput(const double stamp_sec,
                                                      const std::uint64_t frame_num,
                                                      const Eigen::Vector3d &translation,
                                                      const RuntimeState state,
                                                      const int feature_num = 400,
                                                      const double residual = 0.03,
                                                      const bool reliable = true)
{
  fast_livo::submap::ArchiveFrameInput input;
  input.update_time_sec = stamp_sec;
  input.frame_num = frame_num;
  input.T_w_l = Eigen::Matrix4d::Identity();
  input.T_w_l.block<3, 1>(0, 3) = translation;
  input.T_w_i = input.T_w_l;
  input.runtime_snapshot.state = state;
  input.effective_feature_num = feature_num;
  input.average_residual = residual;
  input.measurement_reliable = reliable;
  input.archive_cloud = MakeCloud();
  return input;
}
} // namespace

TEST(PlaceVerificationTest, ArchiveSnapshotBuildsCommittedVerificationEntries)
{
  fast_livo::submap::ArchiveSupervisor supervisor;
  fast_livo::submap::ArchiveConfig config;
  config.enable = true;
  config.descriptor.enable_scan_context = true;
  config.keyframe.min_translation_m = 0.2;
  supervisor.Configure(config);

  supervisor.OnLioFrame(MakeArchiveInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking));
  supervisor.OnLioFrame(MakeArchiveInput(0.5, 1, Eigen::Vector3d(0.3, 0.0, 0.0), RuntimeState::kTracking));
  supervisor.OnLioFrame(MakeArchiveInput(1.0, 2, Eigen::Vector3d(0.6, 0.0, 0.0), RuntimeState::kDegraded, 100, 0.2, false));
  supervisor.OnLioFrame(MakeArchiveInput(1.5, 3, Eigen::Vector3d(0.9, 0.0, 0.0), RuntimeState::kTracking));

  const auto entries = supervisor.BuildCommittedVerificationEntries();
  ASSERT_EQ(entries.size(), 3U);
  EXPECT_EQ(entries[0].keyframe_id, 0U);
  EXPECT_TRUE(entries[0].keyframe_cloud);
  EXPECT_TRUE(entries[0].descriptor_ready);
  EXPECT_EQ(entries[0].runtime_snapshot.state, RuntimeState::kTracking);
  EXPECT_DOUBLE_EQ(entries[0].travel_distance_m, 0.0);
  EXPECT_GT(entries[1].travel_distance_m, 0.0);
  EXPECT_GT(entries[2].travel_distance_m, entries[1].travel_distance_m);
}

TEST(PlaceVerificationTest, CandidateSubmapBuilderUsesOnlyCommittedTrackingMembers)
{
  VerificationConfig config;
  config.candidate_submap_voxel_m = 0.0;
  PlaceCandidateSubmapBuilder builder(config);

  const auto descriptor = MakeDescriptor(4, 8);
  std::vector<VerificationEntry> entries;
  entries.push_back(MakeVerificationEntry(1, 7, 0, 0.0, 0.0, true, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d::Zero()));
  entries.push_back(MakeVerificationEntry(2, 7, 0, 1.0, 1.0, true, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d(1.0, 0.0, 0.0)));
  entries.push_back(MakeVerificationEntry(3, 7, 0, 2.0, 2.0, false, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d(2.0, 0.0, 0.0)));
  entries.push_back(MakeVerificationEntry(4, 8, 0, 3.0, 3.0, true, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d(3.0, 0.0, 0.0)));

  const auto submap = builder.Build(7, entries);
  ASSERT_TRUE(submap.has_value());
  EXPECT_EQ(submap->submap_id, 7U);
  EXPECT_EQ(submap->anchor_keyframe_id, 1U);
  ASSERT_TRUE(submap->cloud);
  EXPECT_FALSE(submap->cloud->empty());
  EXPECT_EQ(submap->keyframe_ids.size(), 2U);
}

TEST(PlaceVerificationTest, OfflineRunnerProducesVerifiedAndSeedEligibleCandidate)
{
  const auto strong = MakeDescriptor(4, 8);
  auto weak = fast_livo::submap::ScanContextDescriptorType::Zero(4, 8);

  std::vector<VerificationEntry> entries;
  entries.push_back(MakeVerificationEntry(1, 10, 0, 0.0, 0.0, true, true, RuntimeState::kTracking, strong, Eigen::Vector3d::Zero()));
  entries.push_back(MakeVerificationEntry(2, 20, 0, 10.0, 5.0, true, true, RuntimeState::kTracking, weak, Eigen::Vector3d(5.0, 0.0, 0.0)));
  entries.push_back(MakeVerificationEntry(30, 30, 0, 30.0, 10.0, true, true, RuntimeState::kTracking, strong, Eigen::Vector3d::Zero()));

  fast_livo::place::RetrievalConfig retrieval_config;
  retrieval_config.top_k = 5;
  retrieval_config.min_separation_keyframes = 1;
  retrieval_config.min_separation_sec = 0.0;
  retrieval_config.min_travel_distance_m = 1.0;

  VerificationConfig verification_config;
  verification_config.descriptor_min_score = 0.8;
  verification_config.candidate_submap_voxel_m = 0.0;
  verification_config.icp_max_correspondence_distance = 2.0;
  verification_config.icp_max_iterations = 80;
  verification_config.icp_transformation_epsilon = 1e-8;
  verification_config.icp_euclidean_fitness_epsilon = 1e-8;
  verification_config.verification_max_fitness = 0.05;
  verification_config.verification_max_rmse = 0.25;
  verification_config.verification_max_translation_correction_m = 0.5;
  verification_config.verification_max_yaw_correction_deg = 10.0;
  verification_config.relocalization_seed_min_descriptor_score = 0.95;
  verification_config.relocalization_seed_max_fitness = 0.05;
  verification_config.relocalization_seed_max_rmse = 0.25;
  verification_config.relocalization_seed_max_translation_correction_m = 0.5;
  verification_config.relocalization_seed_max_yaw_correction_deg = 10.0;

  PlaceVerificationOfflineRunner runner(retrieval_config, verification_config);
  const auto result = runner.Run(entries);

  EXPECT_EQ(result.summary.committed_keyframes_total, 3U);
  EXPECT_EQ(result.summary.query_count, 3U);
  EXPECT_GT(result.summary.verified_query_count, 0U);
  EXPECT_GT(result.summary.verified_candidate_count, 0U);
  EXPECT_GT(result.summary.relocalization_seed_query_count, 0U);
  EXPECT_GT(result.summary.relocalization_seed_candidate_count, 0U);
  EXPECT_GT(result.summary.rejection_descriptor_gate, 0U);

  bool found_verified = false;
  bool found_seed = false;
  for (const auto &query : result.queries)
  {
    for (const auto &candidate : query.verified_candidates)
    {
      found_verified = true;
      if (candidate.relocalization_seed_eligible)
      {
        found_seed = true;
      }
    }
  }
  EXPECT_TRUE(found_verified);
  EXPECT_TRUE(found_seed);
}

TEST(PlaceVerificationTest, OfflineRunnerIsDeterministicForSameCommittedSnapshot)
{
  const auto descriptor = MakeDescriptor(4, 8);
  std::vector<VerificationEntry> entries;
  entries.push_back(MakeVerificationEntry(1, 1, 0, 0.0, 0.0, true, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d::Zero()));
  entries.push_back(MakeVerificationEntry(40, 2, 0, 40.0, 8.0, true, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d::Zero()));
  entries.push_back(MakeVerificationEntry(80, 3, 0, 80.0, 16.0, true, true, RuntimeState::kTracking, descriptor, Eigen::Vector3d::Zero()));

  fast_livo::place::RetrievalConfig retrieval_config;
  retrieval_config.top_k = 2;
  retrieval_config.min_separation_keyframes = 20;
  retrieval_config.min_separation_sec = 10.0;
  retrieval_config.min_travel_distance_m = 5.0;

  VerificationConfig verification_config;
  verification_config.candidate_submap_voxel_m = 0.0;
  verification_config.icp_max_correspondence_distance = 2.0;
  verification_config.verification_max_fitness = 0.05;
  verification_config.verification_max_rmse = 0.25;
  verification_config.verification_max_translation_correction_m = 0.5;
  verification_config.verification_max_yaw_correction_deg = 10.0;

  const auto temp_root = std::filesystem::temp_directory_path() / "fast_livo_place_verification_determinism_test";
  const auto run_a_dir = temp_root / "run_a";
  const auto run_b_dir = temp_root / "run_b";
  std::filesystem::remove_all(temp_root);
  std::filesystem::create_directories(run_a_dir);
  std::filesystem::create_directories(run_b_dir);

  auto verification_a = verification_config;
  auto verification_b = verification_config;
  verification_a.output_dir = run_a_dir.string();
  verification_b.output_dir = run_b_dir.string();

  PlaceVerificationOfflineRunner runner_a(retrieval_config, verification_a);
  PlaceVerificationOfflineRunner runner_b(retrieval_config, verification_b);
  const auto result_a = runner_a.Run(entries);
  const auto result_b = runner_b.Run(entries);
  runner_a.WriteReports(result_a);
  runner_b.WriteReports(result_b);

  auto read_file = [](const std::filesystem::path &path) {
    std::ifstream in(path);
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
  };

  EXPECT_EQ(read_file(run_a_dir / "verification_summary.txt"),
            read_file(run_b_dir / "verification_summary.txt"));
  EXPECT_EQ(read_file(run_a_dir / "verification_candidates.csv"),
            read_file(run_b_dir / "verification_candidates.csv"));
}
