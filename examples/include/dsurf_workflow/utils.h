#pragma once

/**
 * @file utils.h
 * @brief 表面网格生成工作流辅助工具
 */

#include "dsurf_workflow/endpoint_loop_detect.h"
#include "tiger.h"
#include "psurf_tgrid_aft.h"
#include "dsurf_tgrid_bet.h"

#include <cmath>
#include <algorithm>
#include <vector>
#include <array>
#include <memory>
#include <iostream>

namespace TiGER {
namespace dsurf_workflow {
namespace utils {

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

inline bool check_total_intersection(const TiGER::SurfaceMesh& mesh)
{
    if (mesh.tris.empty()) return false;
    TiGER::discrete_geometry_repair::IntersectionInfo int_info;
    TiGER::discrete_geometry_repair::TGrid_IntersectionCheck(mesh, int_info);
    return int_info.int_pairs.empty();
}

/**
 * @brief 边界线自相交检测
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

    std::vector<UVSeg> segments;
    UV prev_uv = hint_center;
    for (const auto& lm : boundaries) {
        if (lm.coord.size() < 2) continue;

        std::vector<UV> uv_cache(lm.coord.size());
        for (std::size_t k = 0; k < lm.coord.size(); ++k) {
            surface->projectFunction(lm.coord[k], proj_eps, prev_uv, uv_cache[k]);
            prev_uv = uv_cache[k];
        }
        for (std::size_t k = 1; k < lm.coord.size(); ++k)
            segments.push_back({uv_cache[k - 1], uv_cache[k]});
        
    }
    if (segments.size() < 2) return true;

    auto cross2d = [](const UV& a, const UV& b, const UV& p) -> double {
        return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    };
    auto same_pt = [&](const UV& a, const UV& b) -> bool {
        const double dx = a[0] - b[0], dy = a[1] - b[1];
        return dx * dx + dy * dy <= tol * tol;
    };
    auto on_seg = [&](const UV& a, const UV& b, const UV& p) -> bool {
        if (same_pt(p, a) || same_pt(p, b)) return false;
        return std::min(a[0], b[0]) <= p[0] && p[0] <= std::max(a[0], b[0]) &&
               std::min(a[1], b[1]) <= p[1] && p[1] <= std::max(a[1], b[1]);
    };

    for (std::size_t i = 0; i < segments.size(); ++i) {
        for (std::size_t j = i + 1; j < segments.size(); ++j) {
            const auto& s1 = segments[i];
            const auto& s2 = segments[j];

            if (same_pt(s1.uv0, s2.uv0) || same_pt(s1.uv0, s2.uv1) ||
                same_pt(s1.uv1, s2.uv0) || same_pt(s1.uv1, s2.uv1))
                continue;

            const double d1 = cross2d(s2.uv0, s2.uv1, s1.uv0);
            const double d2 = cross2d(s2.uv0, s2.uv1, s1.uv1);
            const double d3 = cross2d(s1.uv0, s1.uv1, s2.uv0);
            const double d4 = cross2d(s1.uv0, s1.uv1, s2.uv1);

            if (((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
                ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)))
                return false;

            if (std::fabs(d1) <= tol && on_seg(s2.uv0, s2.uv1, s1.uv0)) return false;
            if (std::fabs(d2) <= tol && on_seg(s2.uv0, s2.uv1, s1.uv1)) return false;
            if (std::fabs(d3) <= tol && on_seg(s1.uv0, s1.uv1, s2.uv0)) return false;
            if (std::fabs(d4) <= tol && on_seg(s1.uv0, s1.uv1, s2.uv1)) return false;
        }
    }
    return true;
}

inline bool try_aft(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>&       boundaries,
    const TiGER::SizingFunction&              size_fn,
    TiGER::IsotropicSurfaceParametersTri      iso_args,
    TiGER::SurfaceMesh&                       out)
{
    out = TiGER::SurfaceMesh{};
    try {
        TiGER::discretize_surface::PSurf_TGrid_AFT(
            surface, boundaries, iso_args, size_fn, out);
    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

inline bool try_dt_remesh(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>&       boundaries,
    const TiGER::SizingFunction&              size_fn,
    TiGER::DtSingleSurfaceParameters          dts_args,
    TiGER::SurfaceMesh&                       out)
{
    out = TiGER::SurfaceMesh{};
    try {
        TiGER::discretize_surface::PSurf_TGrid_STL(
            surface, boundaries, dts_args, size_fn, out);
        if (out.tris.empty()) return false; 
    } catch (...) {
        out = TiGER::SurfaceMesh{};
        return false;
    }
    return !out.tris.empty();
}

enum class LoopType {
    Outer,
    Inner,
    Unknown
};

inline std::vector<LoopType> classify_loop_orientations(
    const TiGER::dsurf_workflow::endpoint_loop_detect::LoopDetectionResult&      res,
    const std::shared_ptr<TiGER::GeometrySurface>&  surface,
    double                                          proj_eps = 1e-6)
{
    const int n_loops = static_cast<int>(res.loops_lm.size());
    std::vector<LoopType> types(n_loops, LoopType::Unknown);

    if (!surface || !surface->projectFunction || n_loops == 0)
        return types;

    std::array<double, 2> hint_center = {0.0, 0.0};
    if (surface->getUVScaleFunction) {
        const auto scale = surface->getUVScaleFunction();
        hint_center = {(scale[0] + scale[1]) * 0.5, (scale[2] + scale[3]) * 0.5};
    }

    std::vector<double> signed_areas(n_loops, 0.0);
    for (int li = 0; li < n_loops; ++li) {
        const auto& lm = res.loops_lm[li];
        if (static_cast<int>(lm.coord.size()) < 3) continue;

        std::vector<std::array<double, 2>> uvs;
        uvs.reserve(lm.coord.size());
        std::array<double, 2> cur_hint = hint_center;
        for (const auto& pt : lm.coord) {
            std::array<double, 2> uv = {};
            surface->projectFunction(pt, proj_eps, cur_hint, uv);
            uvs.push_back(uv);
            cur_hint = uv;
        }

        double area = 0.0;
        const int m = static_cast<int>(uvs.size());
        for (int k = 0; k < m; ++k) {
            const auto& p0 = uvs[k];
            const auto& p1 = uvs[(k + 1) % m];
            area += p0[0] * p1[1] - p1[0] * p0[1];
        }
        signed_areas[li] = area * 0.5;
    }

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

} // namespace utils
} // namespace dsurf_workflow
} // namespace TiGER
