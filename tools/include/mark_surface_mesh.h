#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"

namespace TiGER {

/**
 * @brief 为输出面网格添加ID属性（基于输入网格的属性映射）
 * @param[in] input 输入面网格（包含原始顶点、面片和属性信息）
 * @param[out] output 输出面网格（将添加属性信息）
 */
Tiger_API void markSurfaceMesh(const TiGER::SurfaceMesh &input, TiGER::SurfaceMesh &output);

/**
 * @brief 为输出面网格添加ID属性（基于几何表面投影）
 * @param[in] input 输入几何体（包含几何表面信息）
 * @param[out] output 输出面网格（将添加属性信息）
 */
Tiger_API void markSurfaceMesh(const TiGER::Geometry &input, TiGER::SurfaceMesh &output);

/**
 * @brief 为输出面网格添加带优先级的ID属性
 * @param[in] input 输入面网格，包含顶点坐标、三角形面片和属性标记
 * @param[in] mp 优先级映射表，定义各surface_id的优先级
 * @param[in] eps 初始搜索半径，用于邻近面片搜索
 * @param[in] flag 匹配策略标志，false表示最近距离模式，true表示优先级模式
 * @param[out] output 输出面网格，将接收计算得到的属性标记
 */
Tiger_API void markSurfaceMesh(const TiGER::SurfaceMesh &input,
                               TiGER::SurfaceMesh &output,
                               std::map<int, int> &mp,
                               double eps,
                               bool flag);

/**
 * @brief 快速为输出面网格添加ID属性（基于聚类采样）
 * @param[in] input 输入面网格，包含顶点坐标、三角形面片和属性标记
 * @param[in] theta 特征边检测阈值（角度阈值）
 * @param[in] scale 聚类采样比例
 * @param[in] minClusterSize 最小聚类大小
 * @param[in] height 三角形采样高度
 * @param[out] output 输出面网格，将接收计算得到的属性标记
 */
Tiger_API void markSurfaceMesh(const TiGER::SurfaceMesh &input,
                               TiGER::SurfaceMesh &output,
                               double theta,
                               double scale,
                               int minClusterSize,
                               int height);

Tiger_API void markSurfaceMeshOptimized(const SurfaceMesh &input, SurfaceMesh &output);
} // namespace TiGER
