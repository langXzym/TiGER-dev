#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 删除表面网格中的悬挂面片
 * @param[in, out] mesh 表面网格对象(将被修改)
 * @note 会级联删除相邻的可能悬挂面片（悬挂面片是指至少有一条边不被其他面片共享的面片）
 */
Tiger_API void deleteHangingFaces(TiGER::SurfaceMesh &mesh);
} // namespace TiGER
