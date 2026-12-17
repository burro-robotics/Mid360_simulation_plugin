#pragma once

#include <functional>
#include <string>
#include <vector>

#include <ignition/math/Vector3.hh>

namespace livox_laser_simulation {

/// One sweep: sim time of capture [s] and the hit points in the sensor frame. Rays with no return are dropped.
using PointCloudSink = std::function<void(double stamp_s, const std::vector<ignition::math::Vector3f>& points)>;

/// In-process delivery for sensors loaded with <ros_enabled>false</ros_enabled>, keyed by the sensor's scoped
/// name. Everything runs on the thread that steps the sensors.
void RegisterPointCloudSink(const std::string& sensor_scoped_name, PointCloudSink sink);
void UnregisterPointCloudSink(const std::string& sensor_scoped_name);

/// Called by the plugin. No-op when nothing is registered for the sensor.
void DeliverPointCloud(
    const std::string& sensor_scoped_name, double stamp_s, const std::vector<ignition::math::Vector3f>& points);

/// The plugin registers how to restart its scan pattern; ResetSensor calls it.
void RegisterSensorReset(const std::string& sensor_scoped_name, std::function<void()> reset);
void UnregisterSensorReset(const std::string& sensor_scoped_name);

/// @return false if no sensor with that name registered a reset.
bool ResetSensor(const std::string& sensor_scoped_name);

}  // namespace livox_laser_simulation
