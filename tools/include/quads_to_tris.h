#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

#include <unordered_map>

namespace TiGER {

/**
 * @brief 将含四边形的表面网格转换为全三角形网格
 * @param[in] quadsMesh 输入四边形网格
 * @param[out] trisMesh 输出三角形网格（自动继承坐标并清空四边形数据）
 * @param[out] qToT 映射表：四边形索引 -> (三角形索引1, 三角形索引2)
 */
Tiger_API void convertQuadsToTris(const SurfaceMesh &quadsMesh,
                                  SurfaceMesh &trisMesh,
                                  std::unordered_map<int, std::pair<int, int>> &qToT);

} // namespace TiGER
