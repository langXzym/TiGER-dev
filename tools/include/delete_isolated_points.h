#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 删除表面网格中的孤立顶点，更新面索引
 * @param[in, out] mesh 表面网格对象(将被修改)
 * @note 会同时清理包含悬挂顶点的边
 */
Tiger_API void deleteIsolatedPoints(TiGER::SurfaceMesh &mesh);
} // namespace TiGER
