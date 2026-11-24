#include <gtest/gtest.h>

#include "map_builder/imu_processor.h"

namespace
{
class SnapshotImu : public testing::Test
{
protected:
  Config config;
  std::shared_ptr<IESKF> filter = std::make_shared<IESKF>();

  void initialize(IMUProcessor & processor)
  {
    SyncPackage initial;
    double time = 1.0;
    initial.imus.emplace_back(V3D(0.0, 0.0, 9.81), V3D::Zero(), time);
    initial.cloud_start_time = initial.cloud_end_time = time;
    ASSERT_TRUE(processor.initialize(initial));
  }

  SyncPackage snapshot(double time, std::initializer_list<double> imu_times)
  {
    SyncPackage scan;
    scan.cloud_start_time = scan.cloud_end_time = time;
    scan.cloud = std::make_shared<CloudType>();
    PointType point;
    point.x = 2.0f;
    point.y = 3.0f;
    point.z = 4.0f;
    point.curvature = 0.0f;
    scan.cloud->push_back(point);
    for (double imu_time : imu_times) {
      scan.imus.emplace_back(V3D(2.0, 0.0, 9.81), V3D::Zero(), imu_time);
    }
    return scan;
  }
};

TEST_F(SnapshotImu, PropagatesToScanTimeWithoutMovingPoints)
{
  config.imu_init_num = 1;
  IMUProcessor processor(config, filter);
  ASSERT_NO_FATAL_FAILURE(initialize(processor));
  auto scan = snapshot(2.0, {1.0, 1.25, 1.5, 1.75});
  processor.undistort(scan);

  EXPECT_NEAR(filter->x().v.x(), 2.0, 1e-9);
  EXPECT_GT(filter->x().t_wi.x(), 0.0);
  EXPECT_FLOAT_EQ(scan.cloud->front().x, 2.0f);
  EXPECT_FLOAT_EQ(scan.cloud->front().y, 3.0f);
  EXPECT_FLOAT_EQ(scan.cloud->front().z, 4.0f);
}

TEST_F(SnapshotImu, DoesNotRepeatPropagationWithoutNewImuSamples)
{
  config.imu_init_num = 1;
  IMUProcessor processor(config, filter);
  ASSERT_NO_FATAL_FAILURE(initialize(processor));
  auto first = snapshot(1.5, {1.0, 1.25});
  auto second = snapshot(1.75, {});
  processor.undistort(first);
  processor.undistort(second);

  EXPECT_NEAR(filter->x().v.x(), 1.5, 1e-9);
}
}  // namespace
