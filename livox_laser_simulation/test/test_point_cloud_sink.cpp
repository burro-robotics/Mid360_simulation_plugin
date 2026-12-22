#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "livox_laser_simulation/point_cloud_sink.h"

namespace {

using ignition::math::Vector3f;

TEST(PointCloudSinkTest, DeliveryReceivesStampAndPoints) {
    const std::string sensor = "world::robot::deliver";
    double got_stamp = -1.0;
    std::vector<Vector3f> got_points;
    livox_laser_simulation::RegisterPointCloudSink(
        sensor, [&](double stamp_s, const std::vector<Vector3f>& points) {
            got_stamp = stamp_s;
            got_points = points;
        });

    const std::vector<Vector3f> expected = {Vector3f(1.0F, 2.0F, 3.0F), Vector3f(-4.0F, 0.5F, 0.0F)};
    EXPECT_TRUE(livox_laser_simulation::DeliverPointCloud(sensor, 12.5, expected));
    EXPECT_DOUBLE_EQ(got_stamp, 12.5);
    ASSERT_EQ(got_points.size(), expected.size());
    EXPECT_EQ(got_points[0], expected[0]);
    EXPECT_EQ(got_points[1], expected[1]);

    livox_laser_simulation::UnregisterPointCloudSink(sensor);
}

TEST(PointCloudSinkTest, UnregisterStopsDelivery) {
    const std::string sensor = "world::robot::unregister";
    int calls = 0;
    livox_laser_simulation::RegisterPointCloudSink(
        sensor, [&](double, const std::vector<Vector3f>&) { ++calls; });
    livox_laser_simulation::UnregisterPointCloudSink(sensor);

    EXPECT_FALSE(livox_laser_simulation::DeliverPointCloud(sensor, 1.0, {}));
    EXPECT_EQ(calls, 0);
}

TEST(PointCloudSinkTest, ReregisterReplacesEarlierCallback) {
    const std::string sensor = "world::robot::replace";
    int first_calls = 0;
    int second_calls = 0;
    livox_laser_simulation::RegisterPointCloudSink(
        sensor, [&](double, const std::vector<Vector3f>&) { ++first_calls; });
    livox_laser_simulation::RegisterPointCloudSink(
        sensor, [&](double, const std::vector<Vector3f>&) { ++second_calls; });

    EXPECT_TRUE(livox_laser_simulation::DeliverPointCloud(sensor, 2.0, {}));
    EXPECT_EQ(first_calls, 0);
    EXPECT_EQ(second_calls, 1);

    livox_laser_simulation::UnregisterPointCloudSink(sensor);
}

TEST(PointCloudSinkTest, ResetCallsHookAndChecksPresence) {
    const std::string sensor = "world::robot::reset";
    EXPECT_FALSE(livox_laser_simulation::ResetSensor("world::robot::unknown"));

    int resets = 0;
    livox_laser_simulation::RegisterSensorReset(sensor, [&] { ++resets; });
    EXPECT_TRUE(livox_laser_simulation::ResetSensor(sensor));
    EXPECT_EQ(resets, 1);

    livox_laser_simulation::UnregisterSensorReset(sensor);
    EXPECT_FALSE(livox_laser_simulation::ResetSensor(sensor));
    EXPECT_EQ(resets, 1);
}

TEST(PointCloudSinkTest, SelfUnregisterDuringDeliveryDoesNotDeadlock) {
    const std::string sensor = "world::robot::reentrant";
    int calls = 0;
    livox_laser_simulation::RegisterPointCloudSink(
        sensor, [&](double, const std::vector<Vector3f>&) {
            ++calls;
            livox_laser_simulation::UnregisterPointCloudSink(sensor);
        });

    EXPECT_TRUE(livox_laser_simulation::DeliverPointCloud(sensor, 3.0, {}));
    EXPECT_FALSE(livox_laser_simulation::DeliverPointCloud(sensor, 4.0, {}));
    EXPECT_EQ(calls, 1);
}

}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
