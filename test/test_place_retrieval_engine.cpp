#include "fast_livo/place/place_retrieval_database.h"
#include "fast_livo/place/place_retrieval_engine.h"
#include "fast_livo/place/place_retrieval_offline_runner.h"
#include "fast_livo/submap/archive_supervisor.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

using fast_livo::place::PlaceCandidate;
using fast_livo::place::PlaceEntry;
using fast_livo::place::PlaceQueryResult;
using fast_livo::place::PlaceRejectionReason;
using fast_livo::place::PlaceRetrievalDatabase;
using fast_livo::place::PlaceRetrievalEngine;
using fast_livo::place::RetrievalConfig;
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
      descriptor(row, col) = static_cast<float>((row + 1) * 10 + col + 1);
    }
  }
  return descriptor;
}

fast_livo::submap::ScanContextDescriptorType MakeDistinctShiftDescriptor(const int rings, const int sectors)
{
  fast_livo::submap::ScanContextDescriptorType descriptor =
      fast_livo::submap::ScanContextDescriptorType::Zero(rings, sectors);
  for (int col = 0; col < sectors; ++col)
  {
    descriptor(col % rings, col) = static_cast<float>(col + 1);
  }
  return descriptor;
}

fast_livo::submap::ScanContextDescriptorType ShiftColumnsRight(
    const fast_livo::submap::ScanContextDescriptorType &descriptor,
    const int shift)
{
  fast_livo::submap::ScanContextDescriptorType shifted = descriptor;
  const int cols = descriptor.cols();
  for (int col = 0; col < cols; ++col)
  {
    shifted.col(col) = descriptor.col((col - shift + cols) % cols);
  }
  return shifted;
}

PlaceEntry MakeEntry(const std::uint64_t keyframe_id,
                     const std::uint64_t keyframe_index,
                     const double stamp_sec,
                     const double travel_distance_m,
                     const bool committed,
                     const bool descriptor_ready,
                     const RuntimeState state,
                     const fast_livo::submap::ScanContextDescriptorType &descriptor,
                     const std::uint64_t submap_id = 0,
                     const std::uint64_t epoch_id = 0)
{
  PlaceEntry entry;
  entry.keyframe_id = keyframe_id;
  entry.keyframe_index = keyframe_index;
  entry.frame_num = keyframe_index;
  entry.submap_id = submap_id;
  entry.map_epoch_id = epoch_id;
  entry.stamp = rclcpp::Time(static_cast<std::int64_t>(stamp_sec * 1e9), RCL_ROS_TIME);
  entry.T_w_l = Eigen::Matrix4d::Identity();
  entry.T_w_l(0, 3) = travel_distance_m;
  entry.travel_distance_m = travel_distance_m;
  entry.runtime_snapshot.state = state;
  entry.is_committed = committed;
  entry.descriptor_ready = descriptor_ready;
  entry.descriptor = descriptor;
  return entry;
}

const PlaceCandidate *FindCandidate(const std::vector<PlaceCandidate> &candidates, const std::uint64_t keyframe_id)
{
  for (const auto &candidate : candidates)
  {
    if (candidate.candidate_keyframe_id == keyframe_id)
    {
      return &candidate;
    }
  }
  return nullptr;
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
  auto cloud = PointCloudXYZI::Ptr(new PointCloudXYZI());
  for (int i = 0; i < 8; ++i)
  {
    PointType point;
    point.x = static_cast<float>(translation.x() + 0.5 * i);
    point.y = static_cast<float>(translation.y() + 0.2 * (i % 3));
    point.z = static_cast<float>(0.1 * i);
    point.intensity = 1.0f;
    cloud->push_back(point);
  }
  input.archive_cloud = cloud;
  return input;
}
} // namespace

TEST(PlaceRetrievalEngineTest, EmptyDatabaseReturnsEmptyCandidates)
{
  RetrievalConfig config;
  PlaceRetrievalDatabase database;
  PlaceRetrievalEngine engine(config);
  const auto query = MakeEntry(1, 1, 100.0, 10.0, true, true, RuntimeState::kTracking, MakeDescriptor(4, 8));

  const auto result = engine.Query(query, database);
  EXPECT_TRUE(result.accepted_top_k.empty());
  EXPECT_TRUE(result.rejected_debug.empty());
}

TEST(PlaceRetrievalEngineTest, DatabaseFiltersInvalidEntries)
{
  PlaceRetrievalDatabase database;
  const auto descriptor = MakeDescriptor(4, 8);
  database.AddCommittedEntry(MakeEntry(1, 1, 0.0, 0.0, true, true, RuntimeState::kTracking, descriptor));
  database.AddCommittedEntry(MakeEntry(2, 2, 1.0, 1.0, false, true, RuntimeState::kTracking, descriptor));
  database.AddCommittedEntry(MakeEntry(3, 3, 2.0, 2.0, true, false, RuntimeState::kTracking, descriptor));
  database.AddCommittedEntry(MakeEntry(4, 4, 3.0, 3.0, true, true, RuntimeState::kDegraded, descriptor));

  ASSERT_EQ(database.Size(), 1U);
  EXPECT_EQ(database.Entries().front().keyframe_id, 1U);
}

TEST(PlaceRetrievalEngineTest, SelfCandidateIsRejected)
{
  RetrievalConfig config;
  config.min_separation_keyframes = 0;
  config.min_separation_sec = 0.0;
  config.min_travel_distance_m = 0.0;
  PlaceRetrievalDatabase database;
  const auto descriptor = MakeDescriptor(4, 8);
  const auto query = MakeEntry(10, 10, 20.0, 10.0, true, true, RuntimeState::kTracking, descriptor);
  database.AddCommittedEntry(query);
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  EXPECT_TRUE(result.accepted_top_k.empty());
  const auto *rejected = FindCandidate(result.rejected_debug, 10);
  ASSERT_NE(rejected, nullptr);
  EXPECT_EQ(rejected->rejection_reason, PlaceRejectionReason::kSelf);
}

TEST(PlaceRetrievalEngineTest, TemporalGateRejectsNearNeighbor)
{
  RetrievalConfig config;
  config.min_separation_keyframes = 20;
  config.min_separation_sec = 10.0;
  config.min_travel_distance_m = 0.0;
  PlaceRetrievalDatabase database;
  const auto descriptor = MakeDescriptor(4, 8);
  const auto query = MakeEntry(100, 100, 100.0, 50.0, true, true, RuntimeState::kTracking, descriptor);
  const auto near = MakeEntry(120, 110, 105.0, 70.0, true, true, RuntimeState::kTracking, descriptor);
  database.AddCommittedEntry(near);
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  EXPECT_TRUE(result.accepted_top_k.empty());
  const auto *rejected = FindCandidate(result.rejected_debug, 120);
  ASSERT_NE(rejected, nullptr);
  EXPECT_EQ(rejected->rejection_reason, PlaceRejectionReason::kTemporalGate);
}

TEST(PlaceRetrievalEngineTest, TravelGateUsesAccumulatedTravelDifference)
{
  RetrievalConfig config;
  config.min_separation_keyframes = 1;
  config.min_separation_sec = 0.0;
  config.min_travel_distance_m = 5.0;
  PlaceRetrievalDatabase database;
  const auto descriptor = MakeDescriptor(4, 8);
  const auto query = MakeEntry(10, 10, 100.0, 10.0, true, true, RuntimeState::kTracking, descriptor);
  auto candidate = MakeEntry(50, 50, 200.0, 12.0, true, true, RuntimeState::kTracking, descriptor);
  candidate.T_w_l(0, 3) = 100.0; // Large Euclidean offset should not bypass travel gate.
  database.AddCommittedEntry(candidate);
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  EXPECT_TRUE(result.accepted_top_k.empty());
  const auto *rejected = FindCandidate(result.rejected_debug, 50);
  ASSERT_NE(rejected, nullptr);
  EXPECT_EQ(rejected->rejection_reason, PlaceRejectionReason::kTravelGate);
}

TEST(PlaceRetrievalEngineTest, FarCommittedMatchIsAcceptedAndSorted)
{
  RetrievalConfig config;
  config.top_k = 2;
  config.min_separation_keyframes = 10;
  config.min_separation_sec = 5.0;
  config.min_travel_distance_m = 5.0;
  PlaceRetrievalDatabase database;
  const auto descriptor = MakeDescriptor(4, 8);
  const auto weak_descriptor = descriptor * 0.5f;
  const auto query = MakeEntry(100, 100, 100.0, 20.0, true, true, RuntimeState::kTracking, descriptor, 3, 7);
  database.AddCommittedEntry(MakeEntry(10, 10, 10.0, 0.0, true, true, RuntimeState::kTracking, descriptor, 1, 2));
  database.AddCommittedEntry(MakeEntry(11, 11, 11.0, 0.0, true, true, RuntimeState::kTracking, weak_descriptor, 2, 3));
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  ASSERT_EQ(result.accepted_top_k.size(), 2U);
  EXPECT_EQ(result.accepted_top_k[0].candidate_keyframe_id, 10U);
  EXPECT_EQ(result.accepted_top_k[1].candidate_keyframe_id, 11U);
  EXPECT_EQ(result.accepted_top_k[0].candidate_submap_id, 1U);
  EXPECT_EQ(result.accepted_top_k[0].candidate_epoch_id, 2U);
}

TEST(PlaceRetrievalEngineTest, TieBreakUsesCandidateKeyframeId)
{
  RetrievalConfig config;
  config.top_k = 2;
  config.min_separation_keyframes = 1;
  config.min_separation_sec = 0.0;
  config.min_travel_distance_m = 0.0;
  PlaceRetrievalDatabase database;
  const auto descriptor = MakeDescriptor(4, 8);
  const auto query = MakeEntry(100, 100, 100.0, 20.0, true, true, RuntimeState::kTracking, descriptor);
  database.AddCommittedEntry(MakeEntry(9, 9, 10.0, 0.0, true, true, RuntimeState::kTracking, descriptor));
  database.AddCommittedEntry(MakeEntry(8, 8, 10.0, 0.0, true, true, RuntimeState::kTracking, descriptor));
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  ASSERT_EQ(result.accepted_top_k.size(), 2U);
  EXPECT_EQ(result.accepted_top_k[0].candidate_keyframe_id, 8U);
  EXPECT_EQ(result.accepted_top_k[1].candidate_keyframe_id, 9U);
}

TEST(PlaceRetrievalEngineTest, ShiftAndYawHintArePredictable)
{
  RetrievalConfig config;
  config.top_k = 1;
  config.min_separation_keyframes = 1;
  config.min_separation_sec = 0.0;
  config.min_travel_distance_m = 0.0;
  PlaceRetrievalDatabase database;
  const auto base = MakeDistinctShiftDescriptor(4, 8);
  const int expected_shift = 3;
  // Under the retrieval convention, best_sector_shift is the positive cyclic
  // column offset applied to the candidate when aligning it to the query.
  const auto shifted = ShiftColumnsRight(base, expected_shift);
  const auto query = MakeEntry(20, 20, 20.0, 20.0, true, true, RuntimeState::kTracking, base);
  database.AddCommittedEntry(MakeEntry(1, 1, 1.0, 0.0, true, true, RuntimeState::kTracking, shifted));
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  ASSERT_EQ(result.accepted_top_k.size(), 1U);
  EXPECT_EQ(result.accepted_top_k[0].best_sector_shift, expected_shift);
  EXPECT_DOUBLE_EQ(result.accepted_top_k[0].yaw_hint_deg, expected_shift * 45.0);
}

TEST(PlaceRetrievalEngineTest, DescriptorDimensionMismatchIsRejected)
{
  RetrievalConfig config;
  config.min_separation_keyframes = 1;
  config.min_separation_sec = 0.0;
  config.min_travel_distance_m = 0.0;
  PlaceRetrievalDatabase database;
  const auto query = MakeEntry(1, 1, 1.0, 1.0, true, true, RuntimeState::kTracking, MakeDescriptor(4, 8));
  database.AddCommittedEntry(MakeEntry(2, 2, 2.0, 10.0, true, true, RuntimeState::kTracking, MakeDescriptor(5, 8)));
  PlaceRetrievalEngine engine(config);

  const auto result = engine.Query(query, database);
  EXPECT_TRUE(result.accepted_top_k.empty());
  const auto *rejected = FindCandidate(result.rejected_debug, 2);
  ASSERT_NE(rejected, nullptr);
  EXPECT_EQ(rejected->rejection_reason, PlaceRejectionReason::kDescriptorDimensionMismatch);
}

TEST(PlaceRetrievalEngineTest, DatabaseInsertionOrderDoesNotAffectResults)
{
  RetrievalConfig config;
  config.top_k = 2;
  config.min_separation_keyframes = 1;
  config.min_separation_sec = 0.0;
  config.min_travel_distance_m = 0.0;
  const auto query = MakeEntry(100, 100, 100.0, 30.0, true, true, RuntimeState::kTracking, MakeDescriptor(4, 8));
  const auto descriptor_a = MakeDescriptor(4, 8);
  const auto descriptor_b = descriptor_a * 0.8f;

  PlaceRetrievalDatabase db_a;
  db_a.AddCommittedEntry(MakeEntry(20, 20, 20.0, 10.0, true, true, RuntimeState::kTracking, descriptor_b));
  db_a.AddCommittedEntry(MakeEntry(10, 10, 10.0, 0.0, true, true, RuntimeState::kTracking, descriptor_a));

  PlaceRetrievalDatabase db_b;
  db_b.AddCommittedEntry(MakeEntry(10, 10, 10.0, 0.0, true, true, RuntimeState::kTracking, descriptor_a));
  db_b.AddCommittedEntry(MakeEntry(20, 20, 20.0, 10.0, true, true, RuntimeState::kTracking, descriptor_b));

  PlaceRetrievalEngine engine(config);
  const auto result_a = engine.Query(query, db_a);
  const auto result_b = engine.Query(query, db_b);
  ASSERT_EQ(result_a.accepted_top_k.size(), result_b.accepted_top_k.size());
  for (std::size_t i = 0; i < result_a.accepted_top_k.size(); ++i)
  {
    EXPECT_EQ(result_a.accepted_top_k[i].candidate_keyframe_id, result_b.accepted_top_k[i].candidate_keyframe_id);
    EXPECT_DOUBLE_EQ(result_a.accepted_top_k[i].score, result_b.accepted_top_k[i].score);
  }
}

TEST(PlaceRetrievalEngineTest, ArchiveSnapshotBuildsCleanCommittedEntries)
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

  const auto entries = supervisor.BuildCommittedPlaceEntries();
  ASSERT_EQ(entries.size(), 3U);
  EXPECT_EQ(entries[0].keyframe_id, 0U);
  EXPECT_EQ(entries[1].keyframe_id, 1U);
  EXPECT_EQ(entries[2].keyframe_id, 3U);
  EXPECT_TRUE(entries[0].descriptor_ready);
  EXPECT_TRUE(entries[0].is_committed);
  EXPECT_EQ(entries[0].runtime_snapshot.state, RuntimeState::kTracking);
  EXPECT_DOUBLE_EQ(entries[0].travel_distance_m, 0.0);
  EXPECT_GT(entries[1].travel_distance_m, 0.0);
  EXPECT_GT(entries[2].travel_distance_m, entries[1].travel_distance_m);
}

TEST(PlaceRetrievalEngineTest, OfflineRunnerIsDeterministicForSameCommittedSnapshot)
{
  const auto descriptor = MakeDescriptor(4, 8);
  std::vector<PlaceEntry> entries;
  entries.push_back(MakeEntry(10, 10, 10.0, 0.0, true, true, RuntimeState::kTracking, descriptor, 1, 0));
  entries.push_back(MakeEntry(40, 40, 40.0, 6.0, true, true, RuntimeState::kTracking, descriptor, 2, 0));
  entries.push_back(MakeEntry(80, 80, 80.0, 12.0, true, true, RuntimeState::kTracking, descriptor, 3, 0));

  RetrievalConfig config;
  config.top_k = 2;
  config.min_separation_keyframes = 20;
  config.min_separation_sec = 10.0;
  config.min_travel_distance_m = 5.0;

  const auto temp_root = std::filesystem::temp_directory_path() / "fast_livo_place_retrieval_determinism_test";
  const auto run_a_dir = temp_root / "run_a";
  const auto run_b_dir = temp_root / "run_b";
  std::filesystem::remove_all(temp_root);
  std::filesystem::create_directories(run_a_dir);
  std::filesystem::create_directories(run_b_dir);

  auto config_a = config;
  config_a.output_dir = run_a_dir.string();
  auto config_b = config;
  config_b.output_dir = run_b_dir.string();

  fast_livo::place::PlaceRetrievalOfflineRunner runner_a(config_a);
  fast_livo::place::PlaceRetrievalOfflineRunner runner_b(config_b);

  const auto result_a = runner_a.Run(entries);
  const auto result_b = runner_b.Run(entries);
  runner_a.WriteReports(result_a);
  runner_b.WriteReports(result_b);

  auto read_file = [](const std::filesystem::path &path) {
    std::ifstream in(path);
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
  };

  EXPECT_EQ(read_file(run_a_dir / "retrieval_summary.txt"),
            read_file(run_b_dir / "retrieval_summary.txt"));
  EXPECT_EQ(read_file(run_a_dir / "retrieval_candidates.csv"),
            read_file(run_b_dir / "retrieval_candidates.csv"));
}
