#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {
/**
 * @brief 检测表面网格中的法向量朝外的面
 * @param[in] surfMesh 输入表面网格
 * @param[out] facets 法向量朝外的面的面ID
 * @note 三角形ID范围为[0, surMesh.tris.size()),
 * 四边形面ID范围为[surMesh.tris.size(), surMesh.tris.size() + surMesh.quads.size())
 */
Tiger_API void detectOutwardFacets(const TiGER::SurfaceMesh &surfMesh, std::vector<int> &facets);

/**
 * @brief 检测表面网格中的法向量朝外的面
 * @param[in] surfMesh 输入表面网格
 * @param[out] facets 返回一个bool数组，true表示改面法向朝外
 */
Tiger_API void detectOutwardFacets(const TiGER::SurfaceMesh &surfMesh, std::vector<bool> &isOutward);
} // namespace TiGER
