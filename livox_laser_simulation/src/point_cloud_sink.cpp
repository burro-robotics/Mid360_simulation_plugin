#include "livox_laser_simulation/point_cloud_sink.h"

#include <unordered_map>

namespace livox_laser_simulation {
namespace {

std::unordered_map<std::string, PointCloudSink>& Sinks() {
    static std::unordered_map<std::string, PointCloudSink> sinks;
    return sinks;
}

std::unordered_map<std::string, std::function<void()>>& Resets() {
    static std::unordered_map<std::string, std::function<void()>> resets;
    return resets;
}

}  // namespace

void RegisterPointCloudSink(const std::string& sensor_scoped_name, PointCloudSink sink) {
    Sinks()[sensor_scoped_name] = std::move(sink);
}

void UnregisterPointCloudSink(const std::string& sensor_scoped_name) { Sinks().erase(sensor_scoped_name); }

void DeliverPointCloud(
    const std::string& sensor_scoped_name, double stamp_s, const std::vector<ignition::math::Vector3f>& points) {
    const auto it = Sinks().find(sensor_scoped_name);
    if (it != Sinks().end()) {
        it->second(stamp_s, points);
    }
}

void RegisterSensorReset(const std::string& sensor_scoped_name, std::function<void()> reset) {
    Resets()[sensor_scoped_name] = std::move(reset);
}

void UnregisterSensorReset(const std::string& sensor_scoped_name) { Resets().erase(sensor_scoped_name); }

bool ResetSensor(const std::string& sensor_scoped_name) {
    const auto it = Resets().find(sensor_scoped_name);
    if (it == Resets().end()) {
        return false;
    }
    it->second();
    return true;
}

}  // namespace livox_laser_simulation
