#pragma once

#include <array>
#include <vector>

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "tgrid_lobr/tmeshsurf_opt_parameters.h"

namespace TiGER {
namespace discretize_surface_remesh {
/**
 * @brief 修复脏离散三角形网格，得到水密的无自相交的面网格
 * @param[in] surf_in 输入的三角形网格，表示需要优化的原始网格
 * @param[in] args 控制参数，包含重网格化操作的配置选项
 * @param[out] surf_out 优化后的三角形网格，对输入网格进行重网格化后得到的结果
 * @note
 * 该函数用于对曲面网格进行优化和重网格化，支持硬约束和软约束边。通过输入的网格以及相应的控制参数，执行网格的优化操作。优化后的网格保持指定的边界约束，生成更加均匀且适合后续计算的网格结构。
 */
Tiger_API void TGrid_Opt(const SurfaceMesh &surf_in,
                         TMeshSurfRemeshParameter &args,
                         SurfaceMesh &surf_out);

} // namespace discretize_surface_remesh
} // namespace TiGER
