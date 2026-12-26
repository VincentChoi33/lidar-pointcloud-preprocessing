#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <pcl/point_cloud.h>

#include "lidar_preprocessing_pipeline/dtypes/point_types.hpp"
#include "lidar_preprocessing_pipeline/plugins/plugin_interface.hpp"

namespace lidar_preprocessing_utils
{
// Every enabled stage owns its result, including an empty cloud.
// Disabled plugins explicitly copy their input.
template<typename PointT>
void apply_stage(const lidar_preprocessing_plugins::ILidarPreProcessingPlugin<PointT> &plugin,
                 const lidar_preprocessing_plugins::plugins_context_data::PreprocessContext &context,
                 pcl::PointCloud<PointT> &working, pcl::PointCloud<PointT> &scratch)
{
    plugin.process(context, working, scratch);
    working.swap(scratch);
    scratch.clear();
}

// Deskew and gravity preserve the order and count of the time-sorted input.
// Keep empty time columns until both poses are computed, then test the raw
// coordinates before any spatial filter can mix returns or change their order.
template<typename PointT>
void compact_returns(const pcl::PointCloud<PointT> &raw, pcl::PointCloud<PointT> &corrected, bool livox_filter)
{
    if (corrected.size() != raw.size())
    {
        corrected.clear();
        return;
    }

    const auto finite = [](const PointT &p) {
        return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    };
    std::size_t keep = 0;
    for (std::size_t i = 0; i < raw.size(); ++i)
    {
        const auto &p = raw.points[i];
        if (!finite(p) || !finite(corrected.points[i]))
            continue;
        if constexpr (std::is_same_v<PointT, lidar_point_types::LivoxPoint>)
        {
            // A missing return at the sensor origin can move under deskew.
            if (livox_filter && p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
                continue;
        }
        if (keep != i)
            corrected.points[keep] = corrected.points[i];
        ++keep;
    }

    if (keep != corrected.size())
    {
        corrected.points.resize(keep);
        corrected.width = static_cast<std::uint32_t>(keep);
        corrected.height = 1;
    }
}
}  // namespace lidar_preprocessing_utils
