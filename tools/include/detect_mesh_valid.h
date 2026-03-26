#pragma once

#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 检测当前表面网格是否有效
 * @param[in] mesh 表面网格对象
 * @return bool 是否有效
 */
Tiger_API bool detectMeshValid(const TiGER::SurfaceMesh &mesh);

} // namespace TiGER