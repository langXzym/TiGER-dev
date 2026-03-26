#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 删除表⾯⽹格中指定ID的⾯⽚
 * @param[in] faceID 要删除的面片ID
 * @param[in, out] mesh 表面网格对象(将被修改)
 * @note 删除面片后会自动删除悬挂点
 */
Tiger_API void deleteFaces(TiGER::SurfaceMesh &mesh, int faceID);
} // namespace TiGER
