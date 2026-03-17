#pragma once

/**
 * @file surface_mesh_utils.hpp
 * @brief 面网格生成 API 辅助工具函数
 *
 * 本文件声明并提供四种面网格算法的接口，以及面内/面间相交检测接口。
 * 所有实现目前为框架骨架（stub），具体逻辑待后续完善（标有 TODO）。
 */

#include "endpoint_loop_detect.hpp"
#include "tiger.h"

#include <direct.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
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
    int    max_scale_retries = 2;    ///< 调小尺寸场重试次数，默认 0（不重试）
    double scale_factor      = 0.7;  ///< 每次缩小尺寸场的比例
    double merge_tol         = 1e-6; ///< mergeMesh 时的容差
};

struct AutoSizingEstimate {
    double bbox_diag = 0.0;
    double curve_complexity = 1.0;
    double surface_complexity = 1.0;
    double complexity_scale = 1.0;
    double target_size = 1e-3;
};

inline double estimate_model_diag(TiGER::Geometry& geometry)
{
    TiGER::SizingFunction huge_fn =
        [](const double&, const double&, const double&) { return 1e18; };

    std::array<double, 3> lo = {1e300, 1e300, 1e300};
    std::array<double, 3> hi = {-1e300, -1e300, -1e300};

    TiGER::CurveParameters curve_args;
    for (int i = 0; i < static_cast<int>(geometry.curves_.size()); ++i) {
        TiGER::LineMesh tmp;
        TiGER::discretize_curve::PCurve_LGrid_Legacy(
            geometry.curves_[i], huge_fn, curve_args, tmp);
        for (const auto& pt : tmp.coord) {
            for (int d = 0; d < 3; ++d) {
                lo[d] = std::min(lo[d], pt[d]);
                hi[d] = std::max(hi[d], pt[d]);
            }
        }
    }

    const double dx = hi[0] - lo[0];
    const double dy = hi[1] - lo[1];
    const double dz = hi[2] - lo[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

inline AutoSizingEstimate estimate_auto_sizing(TiGER::Geometry& geometry)
{
    AutoSizingEstimate estimate;
    estimate.bbox_diag = estimate_model_diag(geometry);
    estimate.curve_complexity = std::sqrt(
        std::max(1.0, static_cast<double>(geometry.curves_.size()) / 200.0));
    estimate.surface_complexity = std::sqrt(
        std::max(1.0, static_cast<double>(geometry.surfaces_.size()) / 100.0));
    estimate.complexity_scale = std::min(
        8.0,
        std::max(estimate.curve_complexity, estimate.surface_complexity));
    estimate.target_size = std::max(
        estimate.bbox_diag / (100.0 * estimate.complexity_scale),
        1e-3);
    return estimate;
}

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
 * @brief 边界线自相交检测：将边界线段投影到曲面 UV 参数平面，用 2D 叉积检测是否存在自相交
 *
 * @param surface    几何曲面对象（用于 3D→UV 投影）
 * @param boundaries 单个曲面的边界线网格列表
 * @param proj_eps   投影迭代容差
 * @param tol        2D 线段判交容差
 * @return true = 合法（无自相交），false = 存在线段交叉或重叠
 */
inline bool check_boundary_self_intersection(
    const std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>&             boundaries,
    const double                                    proj_eps = 1e-6,
    const double                                    tol      = 1e-8)
{
    if (!surface || !surface->projectFunction) return true;
    if (boundaries.empty()) return true;

    using UV = std::array<double, 2>;
    struct UVSeg { UV uv0; UV uv1; };

    // 获取 UV 域中心作为投影初值 hint
    UV hint_center = {0.0, 0.0};
    if (surface->getUVScaleFunction) {
        const auto scale = surface->getUVScaleFunction(); // {umin, umax, vmin, vmax}
        hint_center = {(scale[0] + scale[1]) * 0.5, (scale[2] + scale[3]) * 0.5};
    }

    // 收集所有线段并投影到 UV 平面。
    // 对每条 LineMesh 逐点做连续投影链：上一个点的 UV 结果作为下一个点的 hint，
    // prev_uv 跨 LineMesh 延续，避免每次从全局固定初值出发。
    // 这解决了 UV 域不包含原点时固定 hint={0,0} 导致投影偏差的问题。
    std::vector<UVSeg> segments;
    UV prev_uv = hint_center;
    for (const auto& lm : boundaries) {
        if (lm.coord.size() < 2) continue;

        // 先对本条 LineMesh 所有点做顺序投影，缓存结果
        std::vector<UV> uv_cache(lm.coord.size());
        for (std::size_t k = 0; k < lm.coord.size(); ++k) {
            surface->projectFunction(lm.coord[k], proj_eps, prev_uv, uv_cache[k]);
            prev_uv = uv_cache[k]; // 连续传递
        }

        if (!lm.segments.empty()) {
            for (const auto& seg : lm.segments) {
                const int i0 = seg[0], i1 = seg[1];
                if (i0 < 0 || i1 < 0 ||
                    i0 >= static_cast<int>(lm.coord.size()) ||
                    i1 >= static_cast<int>(lm.coord.size()) ||
                    i0 == i1) continue;
                segments.push_back({uv_cache[i0], uv_cache[i1]});
            }
        } else {
            for (std::size_t k = 1; k < lm.coord.size(); ++k)
                segments.push_back({uv_cache[k - 1], uv_cache[k]});
        }
    }
    if (segments.size() < 2) return true;

    // 2D 叉积：(b - a) × (p - a)
    auto cross2d = [](const UV& a, const UV& b, const UV& p) -> double {
        return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    };
    // 两点是否近似相同
    auto same_pt = [&](const UV& a, const UV& b) -> bool {
        const double dx = a[0] - b[0], dy = a[1] - b[1];
        return dx * dx + dy * dy <= tol * tol;
    };
    // 点 p 是否在线段 [a, b] 内部（排除端点）
    auto on_seg = [&](const UV& a, const UV& b, const UV& p) -> bool {
        if (same_pt(p, a) || same_pt(p, b)) return false;
        return std::min(a[0], b[0]) <= p[0] && p[0] <= std::max(a[0], b[0]) &&
               std::min(a[1], b[1]) <= p[1] && p[1] <= std::max(a[1], b[1]);
    };

    for (std::size_t i = 0; i < segments.size(); ++i) {
        for (std::size_t j = i + 1; j < segments.size(); ++j) {
            const auto& s1 = segments[i];
            const auto& s2 = segments[j];

            // 跳过共享端点的线段（相邻段合法相交）
            if (same_pt(s1.uv0, s2.uv0) || same_pt(s1.uv0, s2.uv1) ||
                same_pt(s1.uv1, s2.uv0) || same_pt(s1.uv1, s2.uv1))
                continue;

            const double d1 = cross2d(s2.uv0, s2.uv1, s1.uv0);
            const double d2 = cross2d(s2.uv0, s2.uv1, s1.uv1);
            const double d3 = cross2d(s1.uv0, s1.uv1, s2.uv0);
            const double d4 = cross2d(s1.uv0, s1.uv1, s2.uv1);

            // 严格相交：两端点分别在对方直线两侧
            if (((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
                ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)))
                return false;

            // 退化相交：端点落在另一线段内部
            if (std::fabs(d1) <= tol && on_seg(s2.uv0, s2.uv1, s1.uv0)) return false;
            if (std::fabs(d2) <= tol && on_seg(s2.uv0, s2.uv1, s1.uv1)) return false;
            if (std::fabs(d3) <= tol && on_seg(s1.uv0, s1.uv1, s2.uv0)) return false;
            if (std::fabs(d4) <= tol && on_seg(s1.uv0, s1.uv1, s2.uv1)) return false;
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

    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

// ============================================================
// 内外环识别
// ============================================================

/// 环的拓扑类型
enum class LoopType {
    Outer,   ///< 外环（面的外部轮廓，绕向与 UV 正方向一致）
    Inner,   ///< 内环（孔洞轮廓，绕向与外环相反）
    Unknown  ///< 无法判断（环节点数 < 3，或曲面不支持投影）
};

/**
 * @brief 在 UV 参数平面上识别内外环
 *
 * 对 detect_loops 返回的每个拓扑环，将 loops_lm[li].coord（已按绕环顺序
 * 排列的 3D 点序列）用连续投影链投影到曲面 UV 平面，用 Shoelace 公式计算
 * 有符号面积。UV 面积绝对值最大的环为外环，其余均为内环（孔洞）。
 *
 * 适用前提：
 *   - readGeometry 保证单面最多一层嵌套（1 个外环 + 若干孔洞）。
 *   - detect_loops 已返回 ok=true（loops_segments 已填充）。
 *
 * @param res      detect_loops 的结果（含 loops_segments）
 * @param surface  几何曲面（用于 3D->UV 投影）
 * @param proj_eps 投影迭代容差
 * @return 与 res.loops_lm 等长的类型列表；为空时返回空列表
 */
inline std::vector<LoopType> classify_loop_orientations(
    const endpoint_loop_detect::LoopDetectionResult&      res,
    const std::shared_ptr<TiGER::GeometrySurface>&  surface,
    double                                          proj_eps = 1e-6)
{
    const int n_loops = static_cast<int>(res.loops_lm.size());
    std::vector<LoopType> types(n_loops, LoopType::Unknown);

    if (!surface || !surface->projectFunction || n_loops == 0)
        return types;

    // UV 域中心作为首个投影 hint
    std::array<double, 2> hint_center = {0.0, 0.0};
    if (surface->getUVScaleFunction) {
        const auto scale = surface->getUVScaleFunction();
        hint_center = {(scale[0] + scale[1]) * 0.5, (scale[2] + scale[3]) * 0.5};
    }

    std::vector<double> signed_areas(n_loops, 0.0);
    for (int li = 0; li < n_loops; ++li) {
        const auto& lm = res.loops_lm[li];
        if (static_cast<int>(lm.coord.size()) < 3) continue;

        // 连续投影链：每个节点用前一节点的 UV 结果作 hint
        std::vector<std::array<double, 2>> uvs;
        uvs.reserve(lm.coord.size());
        std::array<double, 2> cur_hint = hint_center;
        for (const auto& pt : lm.coord) {
            std::array<double, 2> uv = {};
            surface->projectFunction(pt, proj_eps, cur_hint, uv);
            uvs.push_back(uv);
            cur_hint = uv;
        }

        // Shoelace 公式计算有符号面积
        double area = 0.0;
        const int m = static_cast<int>(uvs.size());
        for (int k = 0; k < m; ++k) {
            const auto& p0 = uvs[k];
            const auto& p1 = uvs[(k + 1) % m];
            area += p0[0] * p1[1] - p1[0] * p0[1];
        }
        signed_areas[li] = area * 0.5;
    }

    // 面积绝对值最大的环为外环，其余为内环（孔洞）。
    int outer_idx = 0;
    for (int li = 1; li < n_loops; ++li) {
        if (std::fabs(signed_areas[li]) > std::fabs(signed_areas[outer_idx]))
            outer_idx = li;
    }

    for (int li = 0; li < n_loops; ++li) {
        if (static_cast<int>(res.loops_lm[li].coord.size()) < 3) {
            types[li] = LoopType::Unknown;
            continue;
        }
        types[li] = (li == outer_idx) ? LoopType::Outer : LoopType::Inner;
    }
    return types;
}

/**
 * @brief 离散单条曲线，并自动补全 segments = {0,1},{1,2},...,{n-2,n-1}
 *
 * PCurve_LGrid_Legacy 只填充 coord，不填充 segments。
 * coord 本身按线上顺序排列，因此可直接逐段连接。
 *
 * @param curve   几何曲线对象
 * @param size_fn 尺寸场函数
 * @param out     [out] 输出线网格（coord + segments 均已填充）
 */
inline void discretize_curve(
    const std::shared_ptr<TiGER::GeometryCurve>& curve,
    const TiGER::SizingFunction&                 size_fn,
    TiGER::CurveParameters&                      cv_args,
    TiGER::LineMesh&                             out)
{
    TiGER::discretize_curve::PCurve_LGrid_Legacy(curve, size_fn, cv_args, out);

    const int n = static_cast<int>(out.coord.size());
    out.segments.clear();
    out.segments.reserve(n > 1 ? n - 1 : 0);
    for (int k = 0; k + 1 < n; ++k)
        out.segments.push_back({k, k + 1});
}

} // namespace surface_mesh_utils
