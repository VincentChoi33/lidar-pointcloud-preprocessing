#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <vector>

#include <pcl/point_cloud.h>

#include "lidar_preprocessing_pipeline/dtypes/point_types.hpp"
#include "lidar_preprocessing_pipeline/dtypes/preprocess_context.hpp"

namespace lidar_preprocessing_utils
{
namespace sweep_time
{
using Context = lidar_preprocessing_plugins::plugins_context_data::PreprocessContext;

// Compare acquisition times without adding an epoch to small relative offsets.
template<typename PointT>
double seconds(const PointT &point)
{
    return lidar_point_types::PointTimeAccessor<PointT>::time_seconds(point, 0.0);
}

// Half the spacing to the adjacent representable value. Work in the
// stored type, before converting a point field to seconds.
template<typename Scalar>
double half_step(Scalar value)
{
    const auto x = std::abs(value);
    return 0.5 * (std::nextafter(x, std::numeric_limits<Scalar>::infinity()) - x);
}

// The header denotes the last acquisition. Never trim the sweep and then
// move its new last point to the original header time.
template<typename PointT>
double stamp(const PointT &point, const PointT &last, const Context &context)
{
    const double end = context.sweep_ref_time;
    double lag;
    if constexpr (std::is_same_v<PointT, lidar_point_types::LivoxPoint>)
        lag = (last.timestamp - point.timestamp) * 1e-9;  // subtract before scaling epoch nanoseconds
    else
        lag = seconds(last) - seconds(point);

    const double t = end - lag;
    const double first = context.imu_samples.front().stamp;
    if (t >= first)
        return t;

    // Compare durations before subtracting the lag from a large epoch.
    // Snap only where the start is indistinguishable from the IMU boundary
    // at the precision of these four stored timestamps.
    double uncertainty = half_step(end) + half_step(first);
    if constexpr (std::is_same_v<PointT, lidar_point_types::LivoxPoint>)
        uncertainty += (half_step(point.timestamp) + half_step(last.timestamp)) * 1e-9;
    else if constexpr (std::is_same_v<PointT, lidar_point_types::VelodynePoint>)
        uncertainty += half_step(point.time) + half_step(last.time);
    // Ouster stores integer nanoseconds.
    return lag > uncertainty && lag - (end - first) <= uncertainty ? first : t;
}

template<typename PointT>
bool covered(const Context &context, const pcl::PointCloud<PointT> &sorted)
{
    if (sorted.empty() || context.imu_samples.size() < 2)
        return false;
    const double end = context.sweep_ref_time;
    const double start = stamp(sorted.points.front(), sorted.points.back(), context);
    // Two distinct acquisition times are required for a sweep.
    return end < static_cast<double>(std::numeric_limits<std::int64_t>::max()) / 1e6 &&
           start >= 0.0 && start < end &&
           context.imu_samples.front().stamp <= start && context.imu_samples.back().stamp >= end;
}

template<typename PointT>
bool prepare(const Context &context, pcl::PointCloud<PointT> &cloud)
{
    // NaNs would violate the ordering required by sort.
    for (const auto &point: cloud.points)
        if (!std::isfinite(seconds(point)))
            return false;

    std::stable_sort(cloud.points.begin(), cloud.points.end(),
                     [](const auto &a, const auto &b) { return seconds(a) < seconds(b); });
    cloud.width = static_cast<std::uint32_t>(cloud.size());
    cloud.height = 1;
    return covered(context, cloud);
}

// Both IMU plugins use the same distinct time columns. The deskew transform
// also needs the half-open point range belonging to each column.
template<typename PointT>
std::vector<double> columns(const Context &context, const pcl::PointCloud<PointT> &sorted,
                            std::vector<std::size_t> *offsets = nullptr)
{
    if (!covered(context, sorted))
        return {};

    std::vector<double> times;
    times.reserve(sorted.size());
    if (offsets)
    {
        offsets->clear();
        offsets->reserve(sorted.size() + 1);
    }
    for (std::size_t i = 0; i < sorted.size(); ++i)
    {
        const double t = stamp(sorted.points[i], sorted.points.back(), context);
        if (!std::isfinite(t) || (!times.empty() && t < times.back()))
            return {};
        if (times.empty() || t != times.back())
        {
            times.push_back(t);
            if (offsets)
                offsets->push_back(i);
        }
    }
    if (offsets)
        offsets->push_back(sorted.size());
    return times;
}
}  // namespace sweep_time
}  // namespace lidar_preprocessing_utils
