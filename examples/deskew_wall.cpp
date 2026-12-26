// Synthetic scan through the same C++ plugin as the ROS nodelet.
#include "lidar_preprocessing_pipeline/dtypes/point_types.hpp"
#include "lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using Point = lidar_point_types::LivoxPoint;
using Plugin = lidar_preprocessing_plugins::PointCloudDeskewPlugin<Point>;
using Cloud = Plugin::PointCloud;
using Context = lidar_preprocessing_plugins::plugins_context_data::PreprocessContext;
using Params = lidar_preprocessing_plugins::PreprocessingPluginParams;
using Clock = std::chrono::steady_clock;

constexpr double mid = 100.0;  // arbitrary non-zero epoch in seconds
constexpr int columns = 101;
constexpr int rings = 32;
constexpr double wall = 10.0;
constexpr double gravity = 9.80665;
constexpr double rate = 0.9;
constexpr double acceleration = 12.0;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

Cloud sweep() {
    Cloud input;
    for (int i = 0; i < columns; ++i) {
        const double t = (i - 50) * 0.001;
        const double yaw = rate * t + 0.5 * acceleration * t * t;
        const double azimuth = 9.0 * t;
        // Intersect a ray in the world frame with x = 10. Store the hit in
        // the instantaneous sensor frame. No integration code generates truth.
        const double horizontal = wall / std::cos(azimuth + yaw);
        for (int r = 0; r < rings; ++r) {
            Point p{};
            p.x = horizontal * std::cos(azimuth);
            p.y = horizontal * std::sin(azimuth);
            p.z = horizontal * std::tan((r - 15.5) * 0.008);
            p.timestamp = std::round((mid + t) * 1e9); // Livox nanoseconds
            p.line = static_cast<std::uint8_t>(r);
            input.push_back(p);
        }
    }
    return input;
}

Context samples(double lag) {
    Context ctx;
    ctx.sweep_ref_time = mid + 0.05;
    // Extra samples at both ends keep coverage valid even with a shifted clock.
    for (int i = -15; i <= 15; ++i) {
        const double t = i * 0.005;
        lidar_preprocessing_plugins::plugins_context_data::ImuSample s;
        s.stamp = mid + t + lag;
        s.dt = 0.005;
        s.ang_vel.z() = rate + acceleration * t;
        s.lin_accel.z() = gravity;
        ctx.imu_samples.push_back(s);
    }
    return ctx;
}

double rmse_mm(const Cloud& cloud) {
    require(cloud.size() == columns * rings, "unexpected point count");
    double sum = 0;
    for (const auto& point : cloud) {
        const double error = point.x - wall;
        sum += error * error;
    }
    return 1000 * std::sqrt(sum / cloud.size());
}

void check_interpolation() {
    // Test the start, interior and end of one IMU interval separately.
    auto ctx = samples(0);
    for (auto& s : ctx.imu_samples) s.ang_vel.z() = 1.0f;
    lidar_preprocessing_utils::ImuIntegrator imu(Params{}.imu_integrator_params);
    const std::vector<double> stamps{mid, mid + 0.0025, mid + 0.005};
    const auto out = imu.integrate(mid, stamps, 1, ctx.imu_samples);
    require(out.success && out.poses.size() == stamps.size(), "IMU coverage failed");
    for (std::size_t i = 0; i < stamps.size(); ++i) {
        const auto& pose = out.poses[i];
        const double yaw = std::atan2(pose(1,0), pose(0,0));
        require(std::abs(yaw - (stamps[i] - mid)) < 1e-6, "orientation integrated past point time");
    }
}

Cloud correct(const Cloud& input, const Context& ctx, double* micros = nullptr) {
    Params params;
    params.pointcloud_deskew_params.enabled = true;
    Plugin plugin;
    plugin.initialize(params);
    Cloud output;
    const auto start = Clock::now();
    plugin.process(ctx, input, output);
    if (micros) *micros = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    return output;
}
} // namespace

int main() {
    try {
        const auto input = sweep();
        const auto aligned = samples(0.0);
        const auto sync = correct(input, aligned);
        const auto late = correct(input, samples(0.010));
        const double raw_error = rmse_mm(input);
        const double sync_error = rmse_mm(sync);
        const double late_error = rmse_mm(late);
        std::cerr << std::fixed << std::setprecision(5)
                  << "Points " << input.size() << " | RMSE to x=10 m (mm) | raw " << raw_error
                  << " | synced " << sync_error << " | IMU +10 ms " << late_error << '\n';
        check_interpolation();
        require(raw_error > 50 && sync_error < 0.1, "wall correction outside tolerance");
        require(late_error > 5 && late_error < raw_error, "timing control outside tolerance");
        require(sync.header.stamp == 100000000ULL, "PCL reference stamp must be in microseconds");
        auto incomplete = aligned;
        incomplete.imu_samples.resize(10);
        require(correct(input, incomplete).empty(), "missing IMU coverage must reject the scan");

        std::vector<double> timings;
        for (int i = 0; i < 101; ++i) {
            double elapsed = 0;
            const auto output = correct(input, aligned, &elapsed);
            require(output.size() == input.size(), "incomplete timing run");
            timings.push_back(elapsed);
        }
        std::sort(timings.begin(), timings.end());
        std::cerr << "Plugin process only, 101 fresh scans (us) | median " << timings[50]
                  << " | p95 " << timings[95] << '\n';
        std::cout << "time_ms,raw_mm,synced_mm,late_mm\n" << std::setprecision(10);
        // Pure yaw gives the same horizontal error for every ring in a column.
        for (int i = 0; i < columns; ++i) {
            std::cout << i - 50;
            for (const auto* cloud : {&input, &sync, &late})
                std::cout << ',' << 1000.0 * ((*cloud)[i * rings].x - wall);
            std::cout << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
