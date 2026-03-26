#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 删除退化的三角形面片
*/
Tiger_API void deleteDegenerateFaces(TiGER::SurfaceMesh &surf);

} // namespace TiGER