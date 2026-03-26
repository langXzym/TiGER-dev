#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 标记网格内部点（1）和外部点（0）
 * @param[in] surfMesh 需要标记的网格
 * @param[in] volMesh 需要标记的网格
 * @param[out] marks 标记数组，1为网格内部点，0为网格外部点
 */
Tiger_API void markInternalPoints(const TiGER::SurfaceMesh &surfMesh,
                                  const TiGER::VolumeMesh &volMesh,
                                  std::vector<int> &marks);

} // namespace TiGER
