#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 面片分类算法，基于特征角度将网格面片划分为不同区域
 * @param[in, out] mesh 输入输出的表面网格对象
 * @param[in] featureAngle 特征角度阈值(度)，用于判定是否属于同一区域
 * @note 同时支持三角形和四边形混合网格且非流形边(连接面片数≠2)不会触发区域合并
 * @warning 会修改surfaceMesh的regions属性，特征角度应在0-180度之间，网格应保证流形性(除边界外)
 */
Tiger_API void classifyFacets(TiGER::SurfaceMesh &mesh, double featureAngle = 30.0);
} // namespace TiGER
