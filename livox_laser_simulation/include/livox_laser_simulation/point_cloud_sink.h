#pragma once

#include <functional>
#include <string>
#include <vector>

#include <ignition/math/Vector3.hh>

namespace livox_laser_simulation {

/// One sweep: sim time of capture [s] and the hit points in the sensor frame. Rays with no return are dropped.
using PointCloudCallback = std::function<void(double stamp_s, const std::vector<ignition::math::Vector3f>& points)>;

/// In-process delivery for sensors loaded with <ros_enabled>false</ros_enabled>, keyed by the sensor's scoped
/// name. Registration and unregistration are thread-safe; callbacks run on whichever thread steps the sensor.
void RegisterPointCloudSink(const std::string& sensor_scoped_name, PointCloudCallback callback);
void UnregisterPointCloudSink(const std::string& sensor_scoped_name);

/// Called by the plugin.
/// @return false if no sink is registered for that sensor.
bool DeliverPointCloud(
    const std::string& sensor_scoped_name, double stamp_s, const std::vector<ignition::math::Vector3f>& points);

/// Restarts a sensor's scan pattern.
using SensorResetCallback = std::function<void()>;

/// The plugin registers how to restart its scan pattern; ResetSensor calls it.
void RegisterSensorReset(const std::string& sensor_scoped_name, SensorResetCallback callback);
void UnregisterSensorReset(const std::string& sensor_scoped_name);

/// @return false if no sensor with that name registered a reset.
bool ResetSensor(const std::string& sensor_scoped_name);

}  // namespace livox_laser_simulation
