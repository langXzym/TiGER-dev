#pragma once
#ifndef _TIGER_TETRAHEDRAL_H_
#define _TIGER_TETRAHEDRAL_H_
#include <array>
#include <functional>
#include <iostream>
#include <map>
#include <unordered_map>
#include <set>
#include <string>
#include <vector>

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "sizing_func/sizing_field_interface.h"
#include "tetgrid_dt/tetrahedral_mesh_parameters.h"
namespace TiGER {
enum AttributeType {
    point_id = 0,
    sizing_value,
    surface_id,
    color,
    point_normal,
    facet_normal
};

/**
 * @brief 体网格生成模块命名空间
 */
namespace tetrahedral_mesh {
/**
 * @brief 生成四面体网格
 * @param[in] surface_mesh 输入的面网格（全三角形网格）
 * @param[in] args 输入的控制参数
 * @param[out] volume_mesh 输出的四面体网格
 * @param[in] func 尺寸场
 * @note 基于Delaunay三角剖分算法生成符合几何边界的四面体网格​
 */
Tiger_API void TetGrid_DT(const SurfaceMesh &surface_mesh,
                          const TetrahedraParameters &args,
                          VolumeMesh &volume_mesh,
                          const SizingFunction &func);

/**
 * @brief 生成四面体网格
 * @param[in] surface_mesh 输入的面网格（四边形网格或混合网格）
 * @param[in] args 输入的控制参数
 * @param[out] volume_mesh 输出的四面体网格
 * @param[in] func 尺寸场
 * @note 适用于输入为四边形网格或混合网格生成四面体网格的场景
 */
Tiger_API void TQGrid_TetGrid_DT(const SurfaceMesh &surface_mesh,
                                 const TetrahedraParameters &args,
                                 VolumeMesh &volume_mesh,
                                 const SizingFunction &func);

/**
 * @brief 四面体网格优化
 * @param[in] volume_mesh_in 输入的四面体网格
 * @param[in] args 优化的相关参数
 * @param[out] volume_mesh_out 优化后的四面体网格
 * @param[in] func 尺寸场
 * @note 基于各向异性尺寸场优化四面体网格​​
 */
Tiger_API void TetGrid_Opt(const VolumeMesh &volume_mesh_in,
                           const TetrahedraParameters &args,
                           VolumeMesh &volume_mesh_out,
                           const std::function<std::array<double, 9>(std::array<double, 3>)> &func);

Tiger_API void TetGrid_Opt_pSize(const VolumeMesh& volume_mesh_in, const TetrahedraParameters& args,
                                 VolumeMesh& volume_mesh_out, const SizingFunction& func);

/**
 * @brief 四面体网格自适应加密
 * @param[in] volume_mesh_in 输入的四面体网格​​
 * @param[in] args 输入的控制参数
 * @param[out] volume_mesh_out 自适应加密后的四面体网格
 * @param[out] addVertex 加密后新增的顶点列表​​
 * @param[in] refine_tet_id ​需要加密的四面体ID列表
 * @param[in] GrowRatio 加密增长率​​
 * @param[in] AdpType 自适应类型
 * @note 对四面体网格进行动态自适应加密处理​​
 */
Tiger_API void TetGrid_Adaptation(const VolumeMesh &volume_mesh_in,
                                  const TetrahedraParameters &args,
                                  VolumeMesh &volume_mesh_out,
                                  std::vector<std::array<double, 4>> &addVertex,
                                  std::vector<int> refine_tri_id,
                                  std::vector<int> refine_tet_id,
                                  double GrowRatio,
                                  int AdpType);

Tiger_API void TetGrid_SizeControl(const VolumeMesh& volume_mesh_in, const TetrahedraParameters& args,
                                   VolumeMesh& volume_mesh_out, double lamasize,
                                   std::unordered_map<int, double>& facetSize, 
                                   std::unordered_map<int, int>& facetNum,
                                   std::unordered_map<int, double>& elementSize,
                                   std::unordered_map<int, int>& elementNum);

Tiger_API void getVersion(int& version, int& release_debug);
} // namespace tetrahedral_mesh
} // namespace TiGER
#endif // _TIGER_TETRAHEDRAL_H_
