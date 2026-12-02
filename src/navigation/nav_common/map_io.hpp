#pragma once
#include "data/nav_ds.hpp"
#include <filesystem>

namespace pure::navigation {
// Static XYZ or XYZI text maps in map coordinates, with at least five points.
// The reader accepts blank lines and full-line # comments. Sequence/timestamps
// are not serialized by this format. Invalid/nonfinite points are rejected.
core::PointCloudMap readPointMap(const std::filesystem::path& path);
// Write via a unique sibling temporary file and atomic rename. A failed write
// leaves the destination unchanged; this is not a power-loss durability guarantee.
void writePointMap(const std::filesystem::path& path, const core::PointCloudMap& map);
} // namespace pure::navigation
