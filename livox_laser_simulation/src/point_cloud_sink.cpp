#include "livox_laser_simulation/point_cloud_sink.h"

#include <mutex>
#include <unordered_map>

namespace livox_laser_simulation {
namespace {

std::mutex& Mutex() {
    static std::mutex mutex;
    return mutex;
}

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
    std::lock_guard<std::mutex> lock(Mutex());
    Sinks()[sensor_scoped_name] = std::move(sink);
}

void UnregisterPointCloudSink(const std::string& sensor_scoped_name) {
    std::lock_guard<std::mutex> lock(Mutex());
    Sinks().erase(sensor_scoped_name);
}

bool DeliverPointCloud(
    const std::string& sensor_scoped_name, double stamp_s, const std::vector<ignition::math::Vector3f>& points) {
    PointCloudSink sink;
    {
        std::lock_guard<std::mutex> lock(Mutex());
        const auto it = Sinks().find(sensor_scoped_name);
        if (it == Sinks().end() || !it->second) {
            return false;
        }
        sink = it->second;
    }
    sink(stamp_s, points);
    return true;
}

void RegisterSensorReset(const std::string& sensor_scoped_name, std::function<void()> reset) {
    std::lock_guard<std::mutex> lock(Mutex());
    Resets()[sensor_scoped_name] = std::move(reset);
}

void UnregisterSensorReset(const std::string& sensor_scoped_name) {
    std::lock_guard<std::mutex> lock(Mutex());
    Resets().erase(sensor_scoped_name);
}

bool ResetSensor(const std::string& sensor_scoped_name) {
    std::function<void()> reset;
    {
        std::lock_guard<std::mutex> lock(Mutex());
        const auto it = Resets().find(sensor_scoped_name);
        if (it == Resets().end() || !it->second) {
            return false;
        }
        reset = it->second;
    }
    reset();
    return true;
}

}  // namespace livox_laser_simulation
