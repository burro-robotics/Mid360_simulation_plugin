#include "livox_laser_simulation/point_cloud_sink.h"

#include <mutex>
#include <unordered_map>

namespace livox_laser_simulation {
namespace {

/// One per process: it lives in a shared library that both the plugin and the embedding program link.
/// Function-local so it is built on first use, whichever side gets here first.
struct Registry {
    std::mutex mutex;  ///< Guards both maps. Never held while calling a callback.
    std::unordered_map<std::string, PointCloudSink> sinks;
    std::unordered_map<std::string, std::function<void()>> resets;
};

Registry& Instance() {
    static Registry registry;
    return registry;
}

/// Copies the callback out under the lock, so the caller runs it unlocked and it may register or unregister.
/// Empty if nothing is registered under name.
template <typename Callbacks>
typename Callbacks::mapped_type Find(Callbacks& callbacks, const std::string& name) {
    std::lock_guard<std::mutex> lock(Instance().mutex);
    const auto it = callbacks.find(name);
    return it == callbacks.end() ? typename Callbacks::mapped_type{} : it->second;
}

}  // namespace

void RegisterPointCloudSink(const std::string& sensor_scoped_name, PointCloudSink sink) {
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().sinks[sensor_scoped_name] = std::move(sink);
}

void UnregisterPointCloudSink(const std::string& sensor_scoped_name) {
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().sinks.erase(sensor_scoped_name);
}

bool DeliverPointCloud(
    const std::string& sensor_scoped_name, double stamp_s, const std::vector<ignition::math::Vector3f>& points) {
    const PointCloudSink sink = Find(Instance().sinks, sensor_scoped_name);
    if (!sink) {
        return false;
    }
    sink(stamp_s, points);
    return true;
}

void RegisterSensorReset(const std::string& sensor_scoped_name, std::function<void()> reset) {
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().resets[sensor_scoped_name] = std::move(reset);
}

void UnregisterSensorReset(const std::string& sensor_scoped_name) {
    std::lock_guard<std::mutex> lock(Instance().mutex);
    Instance().resets.erase(sensor_scoped_name);
}

bool ResetSensor(const std::string& sensor_scoped_name) {
    const std::function<void()> reset = Find(Instance().resets, sensor_scoped_name);
    if (!reset) {
        return false;
    }
    reset();
    return true;
}

}  // namespace livox_laser_simulation
