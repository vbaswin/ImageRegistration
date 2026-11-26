#pragma once

// Voxel-grid helpers on x-fastest arrays: v[(z * ny + y) * nx + x].
// All results are independent of the thread count.

#include <cstdint>
#include <vector>

namespace ImageRegistration {
namespace vol {

// Squared Euclidean distance (mm^2) from every voxel to the nearest voxel with
// feature != 0; spacing in mm per axis. Voxels with no feature anywhere get a
// very large value (1e30).
void distanceSquared(const std::vector<uint8_t>& feature, const int n[3], const double spacing[3],
                     std::vector<float>& out);

// 6-connected components of mask != 0. labels: 0 = background, 1..K.
// sizes[k] = voxel count of component k (sizes[0] unused). Deterministic:
// components are numbered in scan order.
int components6(const std::vector<uint8_t>& mask, const int n[3], std::vector<int32_t>& labels,
                std::vector<int64_t>& sizes);

// In-place binary dilation by a box of half-widths r[3] voxels.
void dilateBox(std::vector<uint8_t>& v, const int n[3], const int r[3]);

}  // namespace vol
}  // namespace ImageRegistration
