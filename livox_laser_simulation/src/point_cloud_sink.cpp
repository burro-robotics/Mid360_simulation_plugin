#include "livox_laser_simulation/point_cloud_sink.h"

#include <mutex>
#include <unordered_map>

namespace livox_laser_simulation
{
namespace
{

/// One per process: it lives in a shared library that both the plugin and the embedding program link.
/// Function-local so it is built on first use, whichever side gets here first.
struct Registry
{
    std::mutex mutex;  ///< Guards both maps. Never held while calling a callback.
    std::unordered_map<std::string, PointCloudCallback> sinks;
    std::unordered_map<std::string, SensorResetCallback> resets;
};

Registry& Instance()
{
    static Registry registry;
    return registry;
}

/// Copies the callback out under the lock, so the caller runs it unlocked and it may register or unregister.
/// Each map holds at most one callback per sensor scoped name. Empty if nothing is registered under name.
template <typename CallbackBySensor>
typename CallbackBySensor::mapped_type Find(CallbackBySensor& callback_by_sensor, const std::string& name)
{
    std::lock_guard<std::mutex> lock(Instance().mutex);
    const auto it = callback_by_sensor.find(name);
    return it == callback_by_sensor.end() ? typename CallbackBySensor::mapped_type{} : it->second;
}

}  // namespace

void RegisterPointCloudSink(const std::string& sensor_scoped_name, PointCloudCallback callback)
{
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().sinks[sensor_scoped_name] = std::move(callback);
}

void UnregisterPointCloudSink(const std::string& sensor_scoped_name)
{
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().sinks.erase(sensor_scoped_name);
}

bool DeliverPointCloud(
    const std::string& sensor_scoped_name, double stamp_s, const std::vector<ignition::math::Vector3f>& points)
{
    const PointCloudCallback callback = Find(Instance().sinks, sensor_scoped_name);
    if (!callback)
    {
        return false;
    }
    callback(stamp_s, points);
    return true;
}

void RegisterSensorReset(const std::string& sensor_scoped_name, SensorResetCallback callback)
{
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().resets[sensor_scoped_name] = std::move(callback);
}

void UnregisterSensorReset(const std::string& sensor_scoped_name)
{
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().resets.erase(sensor_scoped_name);
}

bool ResetSensor(const std::string& sensor_scoped_name)
{
    const SensorResetCallback callback = Find(Instance().resets, sensor_scoped_name);
    if (!callback)
    {
        return false;
    }
    callback();
    return true;
}

}  // namespace livox_laser_simulation
