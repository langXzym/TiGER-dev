#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 查找表面网格中的特征边
 * @param[in] mesh 输入的表面网格
 * @param[out] featureEdge 输出的特征边集合
 * @warning 会修改surfaceMesh的regions属性，特征角度应在0-180度之间，网格应保证流形性(除边界外)
 */
Tiger_API void getFeatureEdges(const SurfaceMesh &mesh,
                               std::vector<std::array<int, 2>> &featureEdge);
/**
 * @brief 获取两个特征面之间的特征边
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 * @param[in] featureFace0 第一个特征面的区域ID
 * @param[in] featureFace1 第二个特征面的区域ID
 */
Tiger_API void getFeatureEdges(TiGER::SurfaceMesh &mesh, int featureFace0, int featureFace1);

/**
 * @brief 获取指定特征面的特征边
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 * @param[in] featureFace 特征面的区域ID
 */
Tiger_API void getFeatureEdges(TiGER::SurfaceMesh &mesh, int featureFace);

/**
 * @brief 提取非流形边作为特征边
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 */
Tiger_API void getFeatureEdges(TiGER::SurfaceMesh &mesh);

/**
 * @brief 根据二面角提取特征边
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 * @param[in] angle 二面角阈值（度）
 */
Tiger_API void getFeatureEdges(TiGER::SurfaceMesh &mesh, double angle);
} // namespace TiGER
