#pragma once

#include "./boundary_layer_mesh_parameters.h"
#include "common/alias.h"
#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"
#include "tetgrid_dt/tetrahedral_mesh_parameters.h"
#include <array>
#include <vector>

namespace TiGER {
namespace ptgrid{

/**
 * @brief 生成以棱柱体为主、含少量过渡单元（四面体和金字塔）的混合网格
 * @param[in] boundary_mesh 输入表面网格，包含：
 * - 顶点坐标 `surface_mesh.coords`
 * - 拓扑连接关系 `surface_mesh.tris`
 * - 区域ID信息 `surface_mesh.regions`
 * @param[in] surfaces 表示对称平面的几何表面，此列表中的每个表面对应于在 `args`
 * 中的相同位置指定的对称平面
 * @param[in] args 边界层生成控制参数
 * @param[out] vol_mesh 输出体网格，包含：
 * - 棱柱单元 `prisms`
 * - 少量四面体单元 `tetras`
 * - 金字塔过渡单元 `pyramids`
 * @param[out] out_boundary_mesh
 * 输出边界层的表面网格，这个表面网格不包含最顶层的三角形网格，有最底层三棱柱的底面三角形网格（以及四边形网格，如果有对称面不长边界层的话）
 * @param[out] tris_boundary_mesh
 * 输出边界层最顶层的三角形网格，但是由于这里的网格可能高度会根据尺寸变化，所以高低并不一致，如果需要使用，需要处理这些边界层的高度差
 * @param[out] tris_boundary_point_l2g 从 `tris_boundary_mesh` 中的局部点映射到全局点
 * @note 生成具有少量过渡元素（包括四面体和金字塔）的棱柱网格
 */
Tiger_API void PGrid_ALM(const SurfaceMesh &boundary_mesh,
                         const std::vector<std::shared_ptr<TiGER::GeometrySurface>> &surfaces,
                         const ALMBoundaryLayerParameters &args,
                         VolumeMesh &vol_mesh,
                         SurfaceMesh &out_boundary_mesh,
                         SurfaceMesh &tris_boundary_mesh,
                         std::vector<int> &tris_boundary_point_l2g);

/**
 * @brief 生成棱柱-四面体-金字塔混合网格
 * @param[in] boundary_mesh 输入表面网格，需包含：
 * - 顶点坐标 `surface_mesh.coords`
 * - 三角形拓扑连接 `surface_mesh.tris`
 * - 表面区域标识 `surface_mesh.regions`
 * @param[in] surfaces 对称平面几何集合，每个表面对应`args`中同位置的对称平面参数
 * @param[out] vol_mesh 输出体网格，包含：
 * - 棱柱单元 `prisms`（边界层区域）
 * - 四面体单元 `tetras`（复杂几何区域）
 * - 金字塔单元 `pyramids`（过渡连接层）
 * @param[out] out_boundary_mesh 输出的修正表面网格（用于后续边界条件施加）
 * @note
 * - 生成由棱柱、四面体和金字塔元素组成的混合网格
 * - 该函数内部首先调用了VGrid_createPrismaticMesh(boundary_mesh, surfaces, args, bdvol_mesh,
 * out_boundary_mesh, tris_boundary_mesh， l2g);
 * - 接着调用了tetrahedral_mesh::TetGrid_DT(tris_boundary_mesh, args, tetra_mesh, func);
 * 其中尺寸场func为 SizingFunction func = [](const double& x, const double& y, const double& z)
 * {return std::numeric_limits<double>::max();};
 */
Tiger_API void PTGrid_ALM(const SurfaceMesh &boundary_mesh,
                          const std::vector<std::shared_ptr<TiGER::GeometrySurface>> &surfaces,
                          const HybridParameters &args,
                          VolumeMesh &vol_mesh,
                          SurfaceMesh &out_boundary_mesh);

/**
 * @brief 优化体网格
 * @param[in, out] mesh 需要优化的体网格
 * @note 优化体网格，提高单元质量和网格结构
 */
Tiger_API void PTGrid_Opt(VolumeMesh &mesh);

/**
 * @brief 生成以六面体为主、含少量四面体和金字塔过渡单元的混合网格
 * @param[in] boundary_mesh 输入表面网格，包含：
 * - 顶点坐标 `surface_mesh.coords`
 * - 三角形拓扑关系 `surface_mesh.tris`
 * - 表面区域标识 `surface_mesh.regions`
 * @param[in] boundary_conditions 边界条件，默认为 `WALL`
 * @param[in] surfaces 表示对称平面的几何表面。此列表中的每个表面对应于在 `args`
 * 中的相同位置指定的对称平面
 * @param[in] args 输入参数，定义边界层的属性
 * @param[out] vol_mesh 输出体积网格，包含：
 * - 六面体单元 `hexs`
 * - 四面体单元 `tetras`
 * - 金字塔单元 `pyramids`
 * @param[out] out_boundary_mesh 输出修改后的表面网格
 * @note 生成以六面体为主的网格，并带有少量四面体和金字塔单元用于过渡
 */
Tiger_API void HexGrid_ALM(const SurfaceMesh &boundary_mesh,
                           const std::vector<BoundaryCondition> &boundary_conditions,
                           const std::vector<GeometrySurface> &surfaces,
                           const ALMBoundaryLayerParameters &args,
                           VolumeMesh &vol_mesh,
                           SurfaceMesh &out_boundary_mesh);


Tiger_API void PGrid_FullLayer(const SurfaceMesh &boundary_mesh,
                               const std::vector<std::shared_ptr<TiGER::GeometrySurface>> &surfaces,
                               const FullBoundaryLayerParameters &args,
                               VolumeMesh &vol_mesh,
                               SurfaceMesh &out_boundary_mesh,
                               SurfaceMesh &tris_boundary_mesh,
                               std::vector<int> &tris_boundary_point_l2g);
} // namespace ptgrid
} // namespace TiGER
