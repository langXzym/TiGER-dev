#pragma once

/**
 * @file surface_mesh_utils.hpp
 * @brief 面网格生成 API 辅助工具函数
 *
 * 本文件声明并提供四种面网格算法的接口，以及面内/面间相交检测接口。
 * 所有实现目前为框架骨架（stub），具体逻辑待后续完善（标有 TODO）。
 */

#include "geometry_intersection_utils.hpp"
#include "tiger.h"

#include <iostream>
#include <memory>
#include <unordered_map>
#include <vector>

namespace surface_mesh_utils {

// ============================================================
// 参数结构体
// ============================================================

/**
 * @brief 面网格生成 API 的控制参数
 */
struct SurfaceMeshAPIParams {
    int    max_scale_retries = 0;    ///< 调小尺寸场重试次数，默认 0（不重试）
    double scale_factor      = 0.7;  ///< 每次缩小尺寸场的比例
    double merge_tol         = 1e-6; ///< mergeMesh 时的容差
};

// ============================================================
// 相交检测接口
// ============================================================

/**
 * @brief 面内相交检测：检测单个曲面的面网格是否存在自相交
 *
 * @param mesh 单个曲面的面网格
 * @return true = 合法（无自相交），false = 存在自相交
 *
 * @note TODO: 调用 TiGER 面内相交检测 API 实现具体逻辑
 */
inline bool check_face_self_intersection(const TiGER::SurfaceMesh& mesh)
{
    if (mesh.tris.empty()) return false;
    TiGER::discrete_geometry_repair::IntersectionInfo int_info;
    TiGER::discrete_geometry_repair::TGrid_IntersectionCheck(mesh, int_info);
    return int_info.int_pairs.empty();
}

/**
 * @brief 边界线自相交检测：检测单个曲面绕环后的边界线网格是否存在自相交
 *
 * @param boundaries 单个曲面的边界线网格列表
 * @param tol        线段判交容差
 * @return true = 合法（无自相交），false = 存在线段交叉或重叠
 */
inline bool check_boundary_self_intersection(const std::vector<TiGER::LineMesh>& boundaries,
                                             const double tol = 1e-8)
{
    if (boundaries.empty()) return false;

    const std::vector<geometry_intersection_utils::SegmentRef> segments =
        geometry_intersection_utils::collect_segments(boundaries);
    if (segments.empty()) return false;

    for (std::size_t i = 0; i < segments.size(); ++i) {
        for (std::size_t j = i + 1; j < segments.size(); ++j) {
            if (geometry_intersection_utils::segments_intersect_improperly(
                    segments[i], segments[j], tol)) {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief 总面相交检测：检测合并后的总面网格是否存在面间相交
 *
 * @param mesh 合并后的总面网格
 * @return true = 合法（无面间相交），false = 存在面间相交
 *
 * @note TODO: 调用 TiGER 面相交检测 API 实现具体逻辑
 */
inline bool check_total_intersection(const TiGER::SurfaceMesh& mesh)
{
    if (mesh.tris.empty()) return false;
    // 直接调用 TiGER 面相交检测 API
    TiGER::discrete_geometry_repair::IntersectionInfo int_info;
    TiGER::discrete_geometry_repair::TGrid_IntersectionCheck(mesh, int_info);
    // 若检测到相交三角形对，则认为存在面间相交
    return int_info.int_pairs.empty();
}

// ============================================================
// 四种面网格生成算法接口（含调用框架，具体参数调优待完善）
// ============================================================

/**
 * @brief 算法 1 - AFT：使用前沿推进法（AFT）生成面网格
 *
 * @param surface    几何曲面对象
 * @param boundaries 曲面边界线网格列表
 * @param size_fn    尺寸场函数
 * @param out        [out] 输出面网格
 * @return true = 成功生成非空网格，false = 失败
 */
inline bool try_aft(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>&       boundaries,
    const TiGER::SizingFunction&              size_fn,
    TiGER::SurfaceMesh&                       out)
{
    out = TiGER::SurfaceMesh{};
    try {
        TiGER::IsotropicSurfaceParametersTri iso_args;
        TiGER::discretize_surface::PSurf_TGrid_AFT(
            surface, boundaries, iso_args, size_fn, out);
    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

/**
 * @brief 算法 2 - DT + Remesh：使用 PSurf_TGrid_STL（DT法）生成初始面网格，再用 TGrid_Opt 重网格化
 *
 * @param surface    几何曲面对象
 * @param boundaries 曲面边界线网格列表
 * @param size_fn    尺寸场函数
 * @param out        [out] 输出面网格
 * @return true = 成功，false = 失败
 */
inline bool try_dt_remesh(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>&       boundaries,
    const TiGER::SizingFunction&              size_fn,
    TiGER::SurfaceMesh&                       out)
{
    out = TiGER::SurfaceMesh{};
    try {
        // Step 1: DT 离散（PSurf_TGrid_STL 使用 DT2D 进行参数空间三角化）
        TiGER::DtSingleSurfaceParameters dts_args;
        TiGER::SurfaceMesh dt_mesh;
        TiGER::discretize_surface::PSurf_TGrid_STL(
            surface, boundaries, dts_args, size_fn, dt_mesh);
        if (dt_mesh.tris.empty()) return false;

        // Step 2: TGrid_Opt 重网格化（参考 ship_utils::reMesh 的参数配置）
        TiGER::TMeshSurfRemeshParameter remesh_args;
        remesh_args.settremesh_b_extern_sizefield(true); // 启用外部尺寸场
        remesh_args.size_function = size_fn;             // 传入尺寸场
        // remesh_args.settremesh_eps(1e-5);
        // remesh_args.settremesh_feature_angle_(180);
        // remesh_args.settremesh_split_num(2);
        // remesh_args.settremesh_max_pass(10);
        TiGER::discretize_surface_remesh::TGrid_Opt(dt_mesh, remesh_args, out);
    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

/**
 * @brief 算法 3 - STL + Remesh：使用 tessellateGeometry 生成的全局粗 STL，提取指定曲面部分，再用 TGrid_Opt 重网格化
 *
 * @param full_stl_mesh  由 tessellateGeometry 生成的全模型 STL 面网格（regions 对应曲面索引）
 * @param surf_idx       当前曲面在 Geometry.surfaces_ 中的索引
 * @param size_fn        尺寸场函数
 * @param out            [out] 输出面网格
 * @return true = 成功，false = 失败
 */
inline bool try_stl_remesh(
    const TiGER::SurfaceMesh&  full_stl_mesh,
    int                        surf_idx,
    const TiGER::SizingFunction& size_fn,
    TiGER::SurfaceMesh&        out)
{
    out = TiGER::SurfaceMesh{};
    try {
        // Step 1: STL 离散（PSurf_TGrid_STL 接受嵌套的边界列表）
        // TiGER::DtSingleSurfaceParameters stl_args;
        // std::vector<std::vector<TiGER::LineMesh>> nested_bnd = {boundaries};
        // TiGER::SurfaceMesh stl_mesh;
        // TiGER::discretize_surface::PSurf_TGrid_STL(
        //     surface, nested_bnd, stl_args, size_fn, stl_mesh);
        // if (stl_mesh.tris.empty()) return false;

        // // Step 2: TGrid_Opt 重网格化
        // TiGER::TMeshSurfRemeshParameter remesh_args;
        // remesh_args.settremesh_b_extern_sizefield(true);
        // remesh_args.size_function = size_fn;
        // remesh_args.settremesh_eps(1e-5);
        // remesh_args.settremesh_feature_angle_(180);
        // remesh_args.settremesh_split_num(2);
        // remesh_args.settremesh_max_pass(10);
        // TiGER::discretize_surface_remesh::TGrid_Opt(per_surf_mesh, remesh_args, out);
    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

/**
 * @brief 算法 4 - Hole Filling + Remesh：修复漏洞/自交后再重网格化
 *
 * 策略：先用 STL 法生成粗网格，再用 TGrid_Repair 修复（填孔/去自交），
 * 最后用 TGrid_Opt 进行平滑优化。
 *
 * @param surface    几何曲面对象
 * @param boundaries 曲面边界线网格列表
 * @param size_fn    尺寸场函数
 * @param out        [out] 输出面网格
 * @return true = 成功，false = 失败
 *
 * @note TODO: 调优 TGrid_Repair 和 TGrid_Opt 参数
 */
inline bool try_hole_filling_remesh(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>&       boundaries,
    const TiGER::SizingFunction&              size_fn,
    TiGER::SurfaceMesh&                       out)
{
    out = TiGER::SurfaceMesh{};
    try {
        // Step 1: 先用 STL 法生成粗网格（作为 TGrid_Repair 的输入）
        TiGER::DtSingleSurfaceParameters stl_args;
        TiGER::SurfaceMesh rough_mesh;
        TiGER::discretize_surface::PSurf_TGrid_STL(
            surface, boundaries, stl_args, size_fn, rough_mesh);
        if (rough_mesh.tris.empty()) return false;

        // Step 2: Hole Filling / 修复自交（TGrid_Repair）
        TiGER::TMeshSurfParameter repair_args;
        TiGER::SurfaceMesh repaired_mesh;
        TiGER::discrete_geometry_repair::TGrid_Repair(
            rough_mesh, repair_args, repaired_mesh);
        if (repaired_mesh.tris.empty()) return false;

        // Step 3: Remesh 优化
        TiGER::TMeshSurfRemeshParameter remesh_args;
        TiGER::discretize_surface_remesh::TGrid_Opt(repaired_mesh, remesh_args, out);
        // TODO: 根据尺寸场配置 remesh 参数
    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

} // namespace surface_mesh_utils
