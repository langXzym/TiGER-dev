#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 删除面网格中的悬挂点
 * @param[in, out] surfMesh 需要删除悬挂点的面网格
 * @param[in] eps 容差
 * @return int 删除的悬挂点数量
 */
Tiger_API void deleteHangingPoints(TiGER::SurfaceMesh &surfMesh, double eps = 3E-3);
}