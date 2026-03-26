#pragma once

#include <array>
#include <vector>

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "dsurf_tgrid_bet/tmeshsurf_repair_parameters.h"

namespace TiGER {
namespace discrete_geometry_repair {
/**
 * @brief 修复脏离散三角形网格，得到水密的无自相交的面网格
 * @param[in] surf_in 输入的三角形表面网格，可能包含裂缝、自交或非流形区域
 * @param[in] args 处理参数，包括修复的细节控制，例如迭代次数、容差等
 * @param[out] surf_out 经过修复的三角形表面网格，确保其水密性并去除自相交部分
 * @note
 * - 该函数用于修复不完整或不规则的离散三角形网格，使其成为水密的、无自交的有效面网格。
 * - 处理过程中，利用输入参数 `args` 设定的修复策略来优化网格质量，保证其符合几何连续性要求。
 */
Tiger_API void TGrid_Repair(const SurfaceMesh &surf_in,
                            TMeshSurfParameter &args,
                            SurfaceMesh &surf_out);


/// @brief 用于存储表面网格中相交信息的结构体。
/// 该结构体保存在相交检测过程中发现的相交三角形数据。
struct IntersectionInfo {
    /// 参与相交的三角形索引列表。
    std::vector<int> int_tris;

    /// 相交三角形对列表。每对包含两个三角形索引，
    /// 表示一个相交的三角形对。
    std::vector<std::array<int, 2>> int_pairs;
};

/**
 * @brief 检查给定表面网格中的自相交情况。
 *
 * 该函数分析输入的表面网格，检测其中的自相交，并将结果填充到
 * 提供的 [IntersectionInfo] tmeshsurf_repair.h#L24-L27 结构体中。
 *
 * @param[in] surf_in 输入的待检测相交的表面网格。
 * @param[out] int_info 输出参数，包含检测到的相交三角形及其对。
 */
Tiger_API void TGrid_IntersectionCheck(const SurfaceMesh& surf_in, IntersectionInfo& int_info);
} // namespace discrete_geometry_repair
} // namespace TiGER
