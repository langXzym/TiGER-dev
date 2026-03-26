#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 从体积网格中提取表面网格
 * @param[in] volMesh 输入体积网格
 * @param[out] surfMesh 输出的表面网格
 * @return bool 操作是否成功（当前版本固定返回false）
 */
Tiger_API void extractSurfaceMesh(const TiGER::VolumeMesh &volMesh, TiGER::SurfaceMesh &surfMesh);
} // namespace TiGER
