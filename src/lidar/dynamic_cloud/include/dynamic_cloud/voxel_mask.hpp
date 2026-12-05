#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace srm_radar
{
    /* ----------------三维网格整型偏移量---------------- */
    struct GridOffset
    {
        int32_t dx = 0;
        int32_t dy = 0;
        int32_t dz = 0;
    };

    /* ----------------预膨胀三维定长字节数组背景掩膜---------------- */
    class VoxelMask
    {
    public:
        /* ----------------构建静态背景球形膨胀三维数组---------------- */
        void build(
            const pcl::PointCloud<pcl::PointXYZ>& map_cloud,
            float voxel_size,
            float clear_radius,
            float roi_x_min,
            float roi_x_max,
            float roi_y_min,
            float roi_y_max,
            float roi_z_min,
            float roi_z_max)
        {
            voxel_size_ = std::max(0.02f, voxel_size);
            inv_voxel_ = 1.0f / voxel_size_;
            const float radius = std::max(voxel_size_, clear_radius);
            const float radius_sq = radius * radius;

            origin_x_ = roi_x_min;
            origin_y_ = roi_y_min;
            origin_z_ = roi_z_min;

            /* ----------------按地面 ROI 尺寸一次性分配连续字节数组---------------- */
            nx_ = std::max(1, static_cast<int32_t>(std::ceil((roi_x_max - roi_x_min) * inv_voxel_)) + 1);
            ny_ = std::max(1, static_cast<int32_t>(std::ceil((roi_y_max - roi_y_min) * inv_voxel_)) + 1);
            nz_ = std::max(1, static_cast<int32_t>(std::ceil((roi_z_max - roi_z_min) * inv_voxel_)) + 1);

            const size_t total_cells =
                static_cast<size_t>(nx_) *
                static_cast<size_t>(ny_) *
                static_cast<size_t>(nz_);
            grid_.assign(total_cells, 0U);
            masked_count_ = 0U;

            if (map_cloud.empty())
            {
                return;
            }

            /* ----------------预计算单个地图点的球形邻域体素偏移表---------------- */
            const int32_t r_cells = static_cast<int32_t>(std::ceil(radius * inv_voxel_));
            std::vector<GridOffset> offsets;
            const size_t cube_side = static_cast<size_t>(2 * r_cells + 1);
            offsets.reserve(cube_side * cube_side * cube_side);

            for (int32_t dx = -r_cells; dx <= r_cells; ++dx)
            {
                for (int32_t dy = -r_cells; dy <= r_cells; ++dy)
                {
                    for (int32_t dz = -r_cells; dz <= r_cells; ++dz)
                    {
                        const float dist_sq =
                            static_cast<float>(dx * dx + dy * dy + dz * dz) *
                            voxel_size_ * voxel_size_;
                        if (dist_sq <= radius_sq)
                        {
                            offsets.push_back({dx, dy, dz});
                        }
                    }
                }
            }

            /* ----------------仅对可能触及 ROI 的地图点执行球形涂黑---------------- */
            const float pad_x_min = roi_x_min - radius;
            const float pad_x_max = roi_x_max + radius;
            const float pad_y_min = roi_y_min - radius;
            const float pad_y_max = roi_y_max + radius;
            const float pad_z_min = roi_z_min - radius;
            const float pad_z_max = roi_z_max + radius;

            for (const auto& pt : map_cloud.points)
            {
                if (std::isfinite(pt.x) == false ||
                    std::isfinite(pt.y) == false ||
                    std::isfinite(pt.z) == false)
                {
                    continue;
                }

                const bool near_roi =
                    (pt.x >= pad_x_min && pt.x <= pad_x_max) &&
                    (pt.y >= pad_y_min && pt.y <= pad_y_max) &&
                    (pt.z >= pad_z_min && pt.z <= pad_z_max);
                if (near_roi == false)
                {
                    continue;
                }

                const int32_t ix = static_cast<int32_t>(std::floor((pt.x - origin_x_) * inv_voxel_));
                const int32_t iy = static_cast<int32_t>(std::floor((pt.y - origin_y_) * inv_voxel_));
                const int32_t iz = static_cast<int32_t>(std::floor((pt.z - origin_z_) * inv_voxel_));

                for (const auto& off : offsets)
                {
                    const int32_t tx = ix + off.dx;
                    const int32_t ty = iy + off.dy;
                    const int32_t tz = iz + off.dz;
                    const bool inside =
                        (tx >= 0 && tx < nx_) &&
                        (ty >= 0 && ty < ny_) &&
                        (tz >= 0 && tz < nz_);
                    if (inside)
                    {
                        const size_t idx = to_flat_index(tx, ty, tz);
                        if (grid_[idx] == 0U)
                        {
                            grid_[idx] = 1U;
                            ++masked_count_;
                        }
                    }
                }
            }
        }

        /* ----------------一步数组下标查表判定点是否落在背景禁区---------------- */
        bool is_background(float x, float y, float z) const noexcept
        {
            if (std::isfinite(x) == false ||
                std::isfinite(y) == false ||
                std::isfinite(z) == false)
            {
                return true;
            }

            const int32_t ix = static_cast<int32_t>(std::floor((x - origin_x_) * inv_voxel_));
            const int32_t iy = static_cast<int32_t>(std::floor((y - origin_y_) * inv_voxel_));
            const int32_t iz = static_cast<int32_t>(std::floor((z - origin_z_) * inv_voxel_));
            const bool inside =
                (ix >= 0 && ix < nx_) &&
                (iy >= 0 && iy < ny_) &&
                (iz >= 0 && iz < nz_);
            if (inside == false)
            {
                return true;
            }
            return grid_[to_flat_index(ix, iy, iz)] == 1U;
        }

        /* ----------------返回已标记的背景细体素总数---------------- */
        size_t size() const noexcept
        {
            return masked_count_;
        }

    private:
        /* ----------------三维格子坐标展平为一维数组下标---------------- */
        size_t to_flat_index(int32_t ix, int32_t iy, int32_t iz) const noexcept
        {
            return (static_cast<size_t>(iz) * static_cast<size_t>(ny_) + static_cast<size_t>(iy)) *
                   static_cast<size_t>(nx_) + static_cast<size_t>(ix);
        }

        float voxel_size_ = 0.05f;
        float inv_voxel_ = 20.0f;
        float origin_x_ = 0.0f;
        float origin_y_ = 0.0f;
        float origin_z_ = 0.0f;
        int32_t nx_ = 0;
        int32_t ny_ = 0;
        int32_t nz_ = 0;
        size_t masked_count_ = 0U;
        std::vector<uint8_t> grid_;
    };
}
