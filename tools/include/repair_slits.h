#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 狭缝修复
 * @param[in, out] surfMesh 需要修复狭缝的面网格
 */
Tiger_API void repairSlits(TiGER::SurfaceMesh &surfMesh);

} // namespace TiGER