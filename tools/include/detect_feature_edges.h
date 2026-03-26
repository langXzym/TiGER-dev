#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 检测表面网格中的特征边
 * @param[in] mesh 输入表面网格
 * @param[in] angle 特征边判定角度阈值(度)
 * @param[out] featureEdge 输出的特征边集合
 * @warning
 * 输⼊的surfaceMesh必须包含有效拓扑结构，⻆度阈值应在0-180度之间，会清空并重新填充featureEdge容器
 */
Tiger_API void detectFeatureEdges(const TiGER::SurfaceMesh &mesh,
                                  double angle,
                                  std::vector<std::vector<int>> &featureEdge);
} // namespace TiGER
