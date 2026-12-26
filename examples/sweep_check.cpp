// A moving sensor approaches a fixed wall. Each input field is assigned in
// its native unit. The independent Python check reconstructs truth by ID.
#include "lidar_preprocessing_pipeline/plugins/gravity_align_plugin.hpp"
#include "lidar_preprocessing_pipeline/plugins/livox_tag_filter_plugin.hpp"
#include "lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.hpp"
#include "lidar_preprocessing_pipeline/utils/processing.hpp"
#include "lidar_preprocessing_pipeline/utils/sweep_time.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace {
using namespace lidar_point_types;
namespace plugins = lidar_preprocessing_plugins;
namespace timing = lidar_preprocessing_utils::sweep_time;
using Context = plugins::plugins_context_data::PreprocessContext;
using Params = plugins::PreprocessingPluginParams;
using lidar_preprocessing_utils::apply_stage;
using lidar_preprocessing_utils::compact_returns;
constexpr double epoch = 42.0;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

Context imu() {
    Context ctx;
    ctx.sweep_ref_time = epoch + 0.1;
    for (int ms = 0; ms <= 100; ms += 5) {
        plugins::plugins_context_data::ImuSample s;
        s.stamp = epoch + ms / 1000.0;
        s.dt = ms ? 0.005 : 0;
        s.lin_accel << 4, 0, 9.80665f;
        ctx.imu_samples.push_back(s);
    }
    return ctx;
}

template<class Point>
pcl::PointCloud<Point> sweep() {
    pcl::PointCloud<Point> cloud;
    cloud.header.stamp = 42100000;
    // Reversed columns exercise the same ordering step as the callback.
    for (int i = 100; i >= 0; --i) {
        const double t = i / 1000.0;
        for (int r = 0; r < 8; ++r) {
            Point p{};
            p.x = 10.0 - 2.0 * t * t;
            p.y = (r - 3.5) * 0.11;
            p.z = (i - 50) * 0.003;
            p.intensity = 1 + 8 * i + r;  // stable ID, independent of point time
            if constexpr (std::is_same_v<Point, LivoxPoint>)
                p.timestamp = 42000000000.0 + i * 1000000.0;
            else if constexpr (std::is_same_v<Point, OusterPoint>)
                p.t = i * 1000000u;
            else
                p.time = static_cast<float>(t);
            cloud.push_back(p);
        }
    }
    return cloud;
}

template<class Point>
void check_epoch() {
    // ROS-style seconds and per-point clocks round differently at large epochs.
    constexpr double seconds = 1700000000.0;
    for (int phase : {0, 2, 35, 250}) {
        Context ctx;
        ctx.sweep_ref_time = seconds + (phase + 101) * 0.001;
        ctx.imu_samples.resize(2);
        ctx.imu_samples.front().stamp = seconds + phase * 0.001;
        ctx.imu_samples.back().stamp = ctx.sweep_ref_time;
        pcl::PointCloud<Point> scan;
        for (int us : {0, 50500, 101000}) {
            Point pt{};
            if constexpr (std::is_same_v<Point, LivoxPoint>)
                pt.timestamp = static_cast<double>(1700000000000000000LL + phase * 1000000 + us * 1000);
            else if constexpr (std::is_same_v<Point, OusterPoint>)
                pt.t = us * 1000;
            else
                pt.time = static_cast<float>(us * 1e-6);
            scan.push_back(pt);
        }
        require(timing::prepare(ctx, scan), "large epoch rejected a covered sweep");
        const auto times = timing::columns(ctx, scan);
        require(times.size() == 3 && times.front() >= ctx.imu_samples.front().stamp &&
                times.back() == ctx.sweep_ref_time, "timestamps escaped the IMU window");
        ctx.imu_samples.front().stamp = seconds + (phase * 1000 + 1) * 1e-6;
        require(!timing::prepare(ctx, scan), "one microsecond gap hidden by rounding");
    }
}

template<class Point>
void check(const char* name) {
    check_epoch<Point>();
    using Cloud = pcl::PointCloud<Point>;
    auto raw = sweep<Point>();
    const auto ctx = imu();
    require(timing::prepare(ctx, raw), "covered sweep rejected");
    Params p;
    p.pointcloud_deskew_params.enabled = true;
    p.gravity_align_params.enabled = true;
    plugins::PointCloudDeskewPlugin<Point> deskew;
    plugins::GravityAlignPlugin<Point> gravity;
    deskew.initialize(p);
    gravity.initialize(p);
    Cloud out = raw, scratch;
    apply_stage(deskew, ctx, out, scratch);
    apply_stage(gravity, ctx, out, scratch);
    compact_returns(raw, out, true);
    require(out.size() == 808 && raw.size() == out.size(), "return count changed");
    for (std::size_t i = 0; i < out.size(); ++i) {
        const auto& a = raw[i];
        const auto& b = out[i];
        require(a.intensity == b.intensity, "point identity changed");
        std::cout << name << ',' << b.intensity << ',' << a.x << ',' << b.x << ','
                  << b.y << ',' << b.z << ',' << out.header.stamp << '\n';
    }

    auto moved = out;
    auto early = ctx;
    early.imu_samples.front().stamp += 1e-6;
    auto late = ctx;
    late.imu_samples.pop_back();
    require(!timing::prepare(early, raw) && !timing::prepare(late, raw), "missing IMU edge accepted");
    gravity.process(late, raw, out);
    require(out.empty(), "gravity accepted partial coverage");
    deskew.process(early, raw, out);
    require(out.empty(), "deskew accepted partial coverage");

    // A constant roll rate would hide an incorrect integration window.
    auto roll = ctx;
    for (auto& s : roll.imu_samples) s.ang_vel.x() = 0.4 + 4 * (s.stamp - epoch);
    gravity.process(roll, raw, out);
    Eigen::Quaternionf q;
    require(gravity.last_alignment(q), "missing gravity alignment");
    const auto R = q.toRotationMatrix();
    // Integral of 0.4 + 4t from 0 to 50 ms.
    require(std::abs(std::atan2(R(2, 1), R(1, 1)) - 0.025) < 1e-6, "wrong roll reference");

    auto invalid = raw;
    invalid[8].y = std::numeric_limits<float>::quiet_NaN();
    compact_returns(invalid, moved, true);
    require(moved.size() == 807, "non-finite position survived");
    Cloud empty;
    require(!timing::prepare(ctx, empty), "empty input accepted");
    Cloud same;
    same.push_back(raw[0]);
    same.push_back(raw[1]);
    require(!timing::prepare(ctx, same), "missing time span accepted");
}

void check_livox() {
    auto raw = sweep<LivoxPoint>();
    const auto ctx = imu();
    require(timing::prepare(ctx, raw), "Livox input rejected");
    // Empty the entire last time column. Its time still defines the header.
    for (std::size_t i = 800; i < 808; ++i) raw[i].x = raw[i].y = raw[i].z = 0;
    Params p;
    p.pointcloud_deskew_params.enabled = true;
    p.livox_tag_filter_params.enabled = true;
    p.livox_tag_filter_params.remove_high_confidence_noise = true;
    plugins::PointCloudDeskewPlugin<LivoxPoint> deskew;
    deskew.initialize(p);
    pcl::PointCloud<LivoxPoint> corrected, filtered;
    deskew.process(ctx, raw, corrected);
    compact_returns(raw, corrected, true);
    require(corrected.size() == 800 && corrected.header.stamp == 42050000, "missing returns shifted the scan");
    for (auto& pt : corrected.points) pt.tag = 1;
    plugins::LivoxTagFilterPlugin<LivoxPoint> tags;
    tags.initialize(p);
    apply_stage(tags, ctx, corrected, filtered);
    require(corrected.empty(), "noise-only scan survived");
    raw[100].timestamp = std::numeric_limits<double>::quiet_NaN();
    require(!timing::prepare(ctx, raw), "invalid point time accepted");
}
} // namespace

int main() {
    try {
        std::cout << "sensor,id,raw_x_m,x_m,y_m,z_m,stamp_us\n" << std::setprecision(10);
        check<LivoxPoint>("Livox");
        check<VelodynePoint>("Velodyne");
        check<OusterPoint>("Ouster");
        check_livox();
    } catch (const std::exception& error) {
        std::cerr << "Sweep check failed: " << error.what() << '\n';
        return 1;
    }
}
