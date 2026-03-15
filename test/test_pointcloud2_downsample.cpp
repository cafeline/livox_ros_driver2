#include <gtest/gtest.h>

#include <vector>

#include "comm/comm.h"
#include "pointcloud2_downsample.h"

namespace livox_ros {
namespace {

StoragePacket MakePacket(std::size_t point_count) {
  StoragePacket pkg;
  pkg.base_time = 1000;
  pkg.points_num = static_cast<uint32_t>(point_count);
  pkg.points.reserve(point_count);

  for (std::size_t i = 0; i < point_count; ++i) {
    PointXyzlt p;
    p.x = static_cast<float>(i);
    p.y = static_cast<float>(i + 1);
    p.z = static_cast<float>(i + 2);
    p.intensity = static_cast<float>(i + 10);
    p.tag = static_cast<uint8_t>(i);
    p.line = static_cast<uint8_t>(i % 4);
    p.offset_time = pkg.base_time + i;
    pkg.points.push_back(p);
  }

  return pkg;
}

TEST(Pointcloud2Downsample, KeepAllWhenStepIsOne) {
  const StoragePacket pkg = MakePacket(5);
  const auto out = BuildDownsampledLivoxPoints(pkg, 1, 0);

  ASSERT_EQ(out.size(), 5u);
  EXPECT_FLOAT_EQ(out[0].x, 0.0f);
  EXPECT_FLOAT_EQ(out[4].x, 4.0f);
}

TEST(Pointcloud2Downsample, KeepEverySecondPointWhenStepIsTwo) {
  const StoragePacket pkg = MakePacket(5);
  const auto out = BuildDownsampledLivoxPoints(pkg, 2, 0);

  ASSERT_EQ(out.size(), 3u);
  EXPECT_FLOAT_EQ(out[0].x, 0.0f);
  EXPECT_FLOAT_EQ(out[1].x, 2.0f);
  EXPECT_FLOAT_EQ(out[2].x, 4.0f);
}

TEST(Pointcloud2Downsample, TreatZeroStepAsOne) {
  const StoragePacket pkg = MakePacket(4);
  const auto out = BuildDownsampledLivoxPoints(pkg, 0, 0);

  ASSERT_EQ(out.size(), 4u);
  EXPECT_EQ(NormalizeDownsampleStep(0), 1u);
}

TEST(Pointcloud2Downsample, RespectPointsNumLimit) {
  StoragePacket pkg = MakePacket(5);
  pkg.points_num = 3;

  const auto out = BuildDownsampledLivoxPoints(pkg, 1, 0);

  ASSERT_EQ(out.size(), 3u);
  EXPECT_FLOAT_EQ(out[2].x, 2.0f);
}

TEST(Pointcloud2Downsample, LimitByMaxPointCount) {
  const StoragePacket pkg = MakePacket(10);
  const auto out = BuildDownsampledLivoxPoints(pkg, 1, 4);

  ASSERT_EQ(out.size(), 4u);
  EXPECT_FLOAT_EQ(out[0].x, 0.0f);
  EXPECT_FLOAT_EQ(out[1].x, 3.0f);
  EXPECT_FLOAT_EQ(out[2].x, 6.0f);
  EXPECT_FLOAT_EQ(out[3].x, 9.0f);
}

TEST(Pointcloud2Downsample, KeepAllWhenUnderMaxPointCount) {
  const StoragePacket pkg = MakePacket(5);
  const auto out = BuildDownsampledLivoxPoints(pkg, 1, 10);

  ASSERT_EQ(out.size(), 5u);
  EXPECT_FLOAT_EQ(out[4].x, 4.0f);
}

TEST(Pointcloud2Downsample, SatisfyMaxPointCountEvenWhenStepIsSmall) {
  const StoragePacket pkg = MakePacket(10);
  const auto out = BuildDownsampledLivoxPoints(pkg, 2, 4);

  ASSERT_EQ(out.size(), 4u);
  EXPECT_FLOAT_EQ(out[0].x, 0.0f);
  EXPECT_FLOAT_EQ(out[1].x, 3.0f);
  EXPECT_FLOAT_EQ(out[2].x, 6.0f);
  EXPECT_FLOAT_EQ(out[3].x, 9.0f);
}

}  // namespace
}  // namespace livox_ros
