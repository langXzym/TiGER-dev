#pragma once

#include "common/mesh_data_struct.h"

namespace TiGER {
/**
 * @brief 检测表面网格中的孤立顶点
 * @param[in] mesh 表面网格对象
 * @param[out] used 当前点是否为孤立点
 */
Tiger_API int detectIsolatedPoints(const TiGER::SurfaceMesh &mesh, std::vector<bool> &used);

} // namespace TiGER