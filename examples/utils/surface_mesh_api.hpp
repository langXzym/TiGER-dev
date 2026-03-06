#pragma once

#include "endpoint_dedup.hpp"
#include "tiger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mesh_api {

struct SurfaceMeshAPIParameters {
    TiGER::readModelParameters read_params;
    TiGER::CurveParameters curve_params;

    TiGER::IsotropicSurfaceParametersTri aft_params;
    TiGER::IsotropicSurfaceParametersTri dt_params;
    TiGER::DtSingleSurfaceParameters stl_params;

    int max_algo_attempts = 3;
    int max_size_retries = 3;
    double size_shrink_factor = 0.7;

    double merge_tol = 1e-6;
    double intersect_eps = 1e-9;

    bool verbose = false;
};

namespace detail {

struct LoopInfo {
    std::vector<int> node_ids;
    double signed_area = 0.0;
    bool is_outer = false;
};

struct SingleSurfaceResult {
    bool ok = false;
    std::string message;
    TiGER::SurfaceMesh mesh;
};

inline void append_log(std::ostringstream& oss, const std::string& msg, bool verbose)
{
    if (verbose) {
        oss << msg << "\n";
    }
}

inline std::vector<TiGER::LineMesh> collect_boundary(const TiGER::Geometry& geo,
                                                      int surf_id,
                                                      const std::vector<TiGER::LineMesh>& segments)
{
    std::vector<TiGER::LineMesh> boundary;
    if (surf_id < 0 || surf_id >= static_cast<int>(geo.topo_surf_to_curves_.size())) {
        return boundary;
    }

    const std::vector<int>& curve_ids = geo.topo_surf_to_curves_[surf_id];
    boundary.reserve(curve_ids.size());
    for (std::size_t i = 0; i < curve_ids.size(); ++i) {
        const int cid = curve_ids[i];
        if (cid >= 0 && cid < static_cast<int>(segments.size())) {
            boundary.push_back(segments[cid]);
        }
    }
    return boundary;
}

inline bool degree_check(const endpoint_dedup::LoopDetectionResult& res,
                         std::string& err_msg,
                         std::vector<int>* bad_points)
{
    std::vector<int> degree(res.dedup.canonical_coords.size(), 0);
    for (std::size_t i = 0; i < res.topo.size(); ++i) {
        const int a = res.topo[i].x();
        const int b = res.topo[i].y();
        if (a < 0 || b < 0 || a >= static_cast<int>(degree.size()) || b >= static_cast<int>(degree.size())) {
            err_msg = "topology edge index out of range";
            return false;
        }
        degree[a] += 1;
        degree[b] += 1;
    }

    std::vector<int> bad;
    for (int i = 0; i < static_cast<int>(degree.size()); ++i) {
        if (degree[i] == 0 || (degree[i] % 2) != 0) {
            bad.push_back(i);
        }
    }

    if (!bad.empty()) {
        std::ostringstream oss;
        oss << "invalid node degree at canonical points: ";
        for (std::size_t i = 0; i < bad.size(); ++i) {
            const int id = bad[i];
            const std::array<double, 3>& p = res.dedup.canonical_coords[id];
            oss << "[id=" << id << ",deg=" << degree[id]
                << ",xyz=(" << p[0] << "," << p[1] << "," << p[2] << ")]";
            if (i + 1 < bad.size()) {
                oss << "; ";
            }
        }
        err_msg = oss.str();
        if (bad_points != NULL) {
            *bad_points = bad;
        }
        return false;
    }
    return true;
}

inline bool project_to_uv(const std::shared_ptr<TiGER::GeometrySurface>& surface,
                          const std::array<double, 3>& xyz,
                          std::array<double, 2>& uv)
{
    if (!surface || !surface->projectFunction) {
        return false;
    }
    try {
        const std::array<double, 2> hint = {0.0, 0.0};
        surface->projectFunction(xyz, 1e-10, hint, uv);
        return true;
    } catch (...) {
        return false;
    }
}

inline double signed_area_2d(const std::vector<std::array<double, 2> >& poly)
{
    if (poly.size() < 3) {
        return 0.0;
    }
    double area2 = 0.0;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const std::size_t j = (i + 1) % poly.size();
        area2 += poly[i][0] * poly[j][1] - poly[j][0] * poly[i][1];
    }
    return 0.5 * area2;
}

inline bool classify_loops(const endpoint_dedup::LoopDetectionResult& res,
                           const std::shared_ptr<TiGER::GeometrySurface>& surface,
                           std::vector<LoopInfo>& loop_infos,
                           std::string& err_msg)
{
    if (res.loops.empty()) {
        err_msg = "no loops for classification";
        return false;
    }

    loop_infos.clear();
    loop_infos.reserve(res.loops.size());

    int outer_idx = -1;
    double max_abs_area = -1.0;

    for (std::size_t i = 0; i < res.loops.size(); ++i) {
        LoopInfo info;
        info.node_ids = res.loops[i];

        std::vector<std::array<double, 2> > uv_poly;
        uv_poly.reserve(info.node_ids.size());
        for (std::size_t k = 0; k < info.node_ids.size(); ++k) {
            const int nid = info.node_ids[k];
            if (nid < 0 || nid >= static_cast<int>(res.dedup.canonical_coords.size())) {
                err_msg = "loop node id out of range";
                return false;
            }
            std::array<double, 2> uv = {0.0, 0.0};
            if (!project_to_uv(surface, res.dedup.canonical_coords[nid], uv)) {
                err_msg = "surface projection failed during loop classification";
                return false;
            }
            uv_poly.push_back(uv);
        }

        info.signed_area = signed_area_2d(uv_poly);
        const double abs_area = std::fabs(info.signed_area);
        if (abs_area > max_abs_area) {
            max_abs_area = abs_area;
            outer_idx = static_cast<int>(i);
        }

        loop_infos.push_back(info);
    }

    if (outer_idx < 0) {
        err_msg = "failed to determine outer loop";
        return false;
    }

    for (std::size_t i = 0; i < loop_infos.size(); ++i) {
        loop_infos[i].is_outer = (static_cast<int>(i) == outer_idx);
    }
    return true;
}

inline long long edge_key(int a, int b)
{
    if (a > b) {
        std::swap(a, b);
    }
    return (static_cast<long long>(a) << 32) | static_cast<unsigned int>(b);
}

inline std::vector<std::vector<TiGER::LineMesh> > build_stl_boundary(
    const endpoint_dedup::LoopDetectionResult& res,
    const std::vector<LoopInfo>& loop_infos,
    const std::vector<TiGER::LineMesh>& sf_boundary)
{
    std::vector<std::vector<TiGER::LineMesh> > groups;
    if (loop_infos.empty()) {
        return groups;
    }

    std::map<long long, std::vector<int> > edge_to_lm;
    int edge_pos = 0;
    for (int lm_i = 0; lm_i < static_cast<int>(sf_boundary.size()); ++lm_i) {
        const int a = res.dedup.canonical_id[2 * lm_i];
        const int b = res.dedup.canonical_id[2 * lm_i + 1];
        if (a == b) {
            continue;
        }
        const long long key = edge_key(a, b);
        edge_to_lm[key].push_back(lm_i);
        edge_pos += 1;
    }

    (void)edge_pos;

    std::vector<bool> used(sf_boundary.size(), false);

    auto build_group = [&](const LoopInfo& li) {
        std::vector<TiGER::LineMesh> group;
        const std::vector<int>& ids = li.node_ids;
        if (ids.size() < 2) {
            return group;
        }

        for (std::size_t i = 0; i < ids.size(); ++i) {
            const int a = ids[i];
            const int b = ids[(i + 1) % ids.size()];
            const long long key = edge_key(a, b);
            std::map<long long, std::vector<int> >::iterator it = edge_to_lm.find(key);
            if (it == edge_to_lm.end()) {
                continue;
            }
            for (std::size_t k = 0; k < it->second.size(); ++k) {
                const int lm_idx = it->second[k];
                if (lm_idx >= 0 && lm_idx < static_cast<int>(used.size()) && !used[lm_idx]) {
                    group.push_back(sf_boundary[lm_idx]);
                    used[lm_idx] = true;
                    break;
                }
            }
        }
        return group;
    };

    int outer_loop_idx = -1;
    for (std::size_t i = 0; i < loop_infos.size(); ++i) {
        if (loop_infos[i].is_outer) {
            outer_loop_idx = static_cast<int>(i);
            break;
        }
    }

    if (outer_loop_idx >= 0) {
        groups.push_back(build_group(loop_infos[outer_loop_idx]));
    }
    for (std::size_t i = 0; i < loop_infos.size(); ++i) {
        if (static_cast<int>(i) == outer_loop_idx) {
            continue;
        }
        groups.push_back(build_group(loop_infos[i]));
    }

    return groups;
}

inline bool mesh_has_tris(const TiGER::SurfaceMesh& mesh)
{
    return !mesh.tris.empty() && !mesh.coords.empty();
}

inline TiGER::SurfaceMesh try_aft(std::shared_ptr<TiGER::GeometrySurface>& surface,
                                  const std::vector<TiGER::LineMesh>& sf_boundary,
                                  const TiGER::SizingFunction& sizing_func,
                                  const SurfaceMeshAPIParameters& params)
{
    TiGER::SurfaceMesh mesh;
    TiGER::discretize_surface::PSurf_TGrid_AFT(surface, sf_boundary, params.aft_params, sizing_func, mesh);
    return mesh;
}

inline TiGER::SurfaceMesh try_dt_remesh(std::shared_ptr<TiGER::GeometrySurface>& surface,
                                        const std::vector<TiGER::LineMesh>& sf_boundary,
                                        const TiGER::SizingFunction& sizing_func,
                                        const SurfaceMeshAPIParameters& params)
{
    TiGER::SurfaceMesh mesh;
    TiGER::discretize_surface::PSurf_TGrid_Quadtree(surface, sf_boundary, params.dt_params, sizing_func, mesh);
    return mesh;
}

inline TiGER::SurfaceMesh try_stl_remesh(std::shared_ptr<TiGER::GeometrySurface>& surface,
                                         const std::vector<TiGER::LineMesh>& sf_boundary,
                                         const endpoint_dedup::LoopDetectionResult& loop_res,
                                         const std::vector<LoopInfo>& loop_infos,
                                         const TiGER::SizingFunction& sizing_func,
                                         const SurfaceMeshAPIParameters& params)
{
    TiGER::SurfaceMesh mesh;
    std::vector<std::vector<TiGER::LineMesh> > stl_boundary = build_stl_boundary(loop_res, loop_infos, sf_boundary);
    if (!stl_boundary.empty() && !stl_boundary[0].empty()) {
        TiGER::discretize_surface::PSurf_TGrid_STL(surface, stl_boundary, params.stl_params, sizing_func, mesh);
    }
    return mesh;
}

inline TiGER::SurfaceMesh try_hole_filling_stub(std::shared_ptr<TiGER::GeometrySurface>&,
                                                const std::vector<TiGER::LineMesh>&,
                                                const TiGER::SizingFunction&)
{
    return TiGER::SurfaceMesh();
}

inline bool bbox_overlap_2d(const std::array<double, 2>& a0,
                            const std::array<double, 2>& a1,
                            const std::array<double, 2>& b0,
                            const std::array<double, 2>& b1,
                            double eps)
{
    const double aminx = std::min(a0[0], a1[0]) - eps;
    const double amaxx = std::max(a0[0], a1[0]) + eps;
    const double aminy = std::min(a0[1], a1[1]) - eps;
    const double amaxy = std::max(a0[1], a1[1]) + eps;

    const double bminx = std::min(b0[0], b1[0]) - eps;
    const double bmaxx = std::max(b0[0], b1[0]) + eps;
    const double bminy = std::min(b0[1], b1[1]) - eps;
    const double bmaxy = std::max(b0[1], b1[1]) + eps;

    return !(amaxx < bminx || bmaxx < aminx || amaxy < bminy || bmaxy < aminy);
}

inline double orient2d(const std::array<double, 2>& a,
                       const std::array<double, 2>& b,
                       const std::array<double, 2>& c)
{
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

inline bool on_segment_open(const std::array<double, 2>& a,
                            const std::array<double, 2>& b,
                            const std::array<double, 2>& p,
                            double eps)
{
    const bool in_box = (std::min(a[0], b[0]) - eps <= p[0] && p[0] <= std::max(a[0], b[0]) + eps &&
                         std::min(a[1], b[1]) - eps <= p[1] && p[1] <= std::max(a[1], b[1]) + eps);
    if (!in_box) {
        return false;
    }
    const double dpa = std::sqrt((p[0] - a[0]) * (p[0] - a[0]) + (p[1] - a[1]) * (p[1] - a[1]));
    const double dpb = std::sqrt((p[0] - b[0]) * (p[0] - b[0]) + (p[1] - b[1]) * (p[1] - b[1]));
    return dpa > eps && dpb > eps;
}

inline bool segment_intersection_excluding_shared_endpoints(
    int a_id,
    int b_id,
    int c_id,
    int d_id,
    const std::array<double, 2>& a,
    const std::array<double, 2>& b,
    const std::array<double, 2>& c,
    const std::array<double, 2>& d,
    double eps)
{
    if (a_id == c_id || a_id == d_id || b_id == c_id || b_id == d_id) {
        return false;
    }

    const double d1 = orient2d(c, d, a);
    const double d2 = orient2d(c, d, b);
    const double d3 = orient2d(a, b, c);
    const double d4 = orient2d(a, b, d);

    if (((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) &&
        ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))) {
        return true;
    }

    if (std::fabs(d1) <= eps && on_segment_open(c, d, a, eps)) {
        return true;
    }
    if (std::fabs(d2) <= eps && on_segment_open(c, d, b, eps)) {
        return true;
    }
    if (std::fabs(d3) <= eps && on_segment_open(a, b, c, eps)) {
        return true;
    }
    if (std::fabs(d4) <= eps && on_segment_open(a, b, d, eps)) {
        return true;
    }

    return false;
}

inline bool intersect_check(const TiGER::SurfaceMesh& merged, double eps)
{
    if (merged.tris.empty() || merged.coords.empty()) {
        return false;
    }

    std::vector<std::array<int, 2> > edges;
    edges.reserve(merged.tris.size() * 3);
    for (std::size_t i = 0; i < merged.tris.size(); ++i) {
        const std::array<int, 3>& t = merged.tris[i];
        edges.push_back({t[0], t[1]});
        edges.push_back({t[1], t[2]});
        edges.push_back({t[2], t[0]});
    }

    std::vector<std::array<double, 2> > pts2(merged.coords.size());
    for (std::size_t i = 0; i < merged.coords.size(); ++i) {
        // Use XY projection as a light-weight global check.
        pts2[i][0] = merged.coords[i][0];
        pts2[i][1] = merged.coords[i][1];
    }

    for (std::size_t i = 0; i < edges.size(); ++i) {
        const int a_id = edges[i][0];
        const int b_id = edges[i][1];
        if (a_id < 0 || b_id < 0 || a_id >= static_cast<int>(pts2.size()) || b_id >= static_cast<int>(pts2.size())) {
            continue;
        }

        const std::array<double, 2>& a = pts2[a_id];
        const std::array<double, 2>& b = pts2[b_id];

        for (std::size_t j = i + 1; j < edges.size(); ++j) {
            const int c_id = edges[j][0];
            const int d_id = edges[j][1];
            if (c_id < 0 || d_id < 0 || c_id >= static_cast<int>(pts2.size()) || d_id >= static_cast<int>(pts2.size())) {
                continue;
            }

            const std::array<double, 2>& c = pts2[c_id];
            const std::array<double, 2>& d = pts2[d_id];

            if (!bbox_overlap_2d(a, b, c, d, eps)) {
                continue;
            }

            if (segment_intersection_excluding_shared_endpoints(a_id, b_id, c_id, d_id, a, b, c, d, eps)) {
                return false;
            }
        }
    }

    return true;
}

inline SingleSurfaceResult try_generate_single_surface(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    std::vector<TiGER::LineMesh>& sf_boundary,
    const TiGER::SizingFunction& sizing_func,
    const SurfaceMeshAPIParameters& params)
{
    SingleSurfaceResult out;

    endpoint_dedup::LoopDetectionResult loop_res = endpoint_dedup::detect_loops(sf_boundary);
    if (!loop_res.ok) {
        out.message = std::string("detect_loops failed: ") + loop_res.message;
        return out;
    }

    std::string degree_err;
    if (!degree_check(loop_res, degree_err, NULL)) {
        out.message = std::string("degree_check failed: ") + degree_err;
        return out;
    }

    std::vector<LoopInfo> loop_infos;
    std::string classify_err;
    if (!classify_loops(loop_res, surface, loop_infos, classify_err)) {
        out.message = std::string("classify_loops failed: ") + classify_err;
        return out;
    }

    const int algo_count = std::max(1, std::min(params.max_algo_attempts, 3));
    for (int algo_idx = 0; algo_idx < algo_count; ++algo_idx) {
        TiGER::SurfaceMesh mesh;
        try {
            if (algo_idx == 0) {
                mesh = try_aft(surface, sf_boundary, sizing_func, params);
            } else if (algo_idx == 1) {
                mesh = try_dt_remesh(surface, sf_boundary, sizing_func, params);
            } else if (algo_idx == 2) {
                mesh = try_stl_remesh(surface, sf_boundary, loop_res, loop_infos, sizing_func, params);
            }
        } catch (...) {
            // Continue fallback pipeline when lower-level API throws.
        }

        if (mesh_has_tris(mesh)) {
            out.ok = true;
            out.message = "surface meshing succeeded";
            out.mesh = mesh;
            return out;
        }
    }

    if (params.max_algo_attempts > 3) {
        // Placeholder hook. Currently not counted as algorithm failure.
        (void)try_hole_filling_stub(surface, sf_boundary, sizing_func);
    }

    out.message = "all enabled algorithms failed on this surface";
    return out;
}

} // namespace detail

inline TiGER::SurfaceMesh generateSurfaceMesh(const std::string& model_path,
                                              const TiGER::SizingFunction& sizing_func,
                                              const SurfaceMeshAPIParameters& params = SurfaceMeshAPIParameters())
{
    TiGER::Geometry geo;
    TiGER::readGeometry(model_path, geo, params.read_params);

    if (geo.surfaces_.empty() || geo.curves_.empty()) {
        throw std::runtime_error("generateSurfaceMesh: geometry has no surfaces or curves");
    }

    std::ostringstream all_log;

    for (int retry = 0; retry <= params.max_size_retries; ++retry) {
        const double factor = std::pow(params.size_shrink_factor, static_cast<double>(retry));
        TiGER::SizingFunction scaled_sizing = [=](const double& x, const double& y, const double& z) {
            return std::max(1e-12, factor * sizing_func(x, y, z));
        };

        std::vector<TiGER::LineMesh> segments(geo.curves_.size());
        for (int i = 0; i < static_cast<int>(geo.curves_.size()); ++i) {
            TiGER::discretize_curve::PCurve_LGrid_Legacy(geo.curves_[i], scaled_sizing, params.curve_params, segments[i]);
        }

        std::vector<TiGER::SurfaceMesh> surface_meshes;
        surface_meshes.reserve(geo.surfaces_.size());

        int ok_faces = 0;
        for (int sid = 0; sid < static_cast<int>(geo.surfaces_.size()); ++sid) {
            std::vector<TiGER::LineMesh> sf_boundary = detail::collect_boundary(geo, sid, segments);
            if (sf_boundary.empty()) {
                all_log << "retry=" << retry << " face=" << sid << " boundary empty\n";
                surface_meshes.push_back(TiGER::SurfaceMesh());
                continue;
            }

            detail::SingleSurfaceResult res = detail::try_generate_single_surface(
                geo.surfaces_[sid], sf_boundary, scaled_sizing, params);

            if (!res.ok) {
                all_log << "retry=" << retry << " face=" << sid << " failed: " << res.message << "\n";
                surface_meshes.push_back(TiGER::SurfaceMesh());
            } else {
                ++ok_faces;
                surface_meshes.push_back(res.mesh);
            }
        }

        TiGER::SurfaceMesh merged;
        TiGER::mergeMesh(surface_meshes, merged, false);

        if (!merged.tris.empty() && detail::intersect_check(merged, params.intersect_eps)) {
            if (params.verbose) {
                all_log << "retry=" << retry << " success, ok_faces=" << ok_faces
                        << ", tris=" << merged.tris.size()
                        << ", merge_tol_hint=" << params.merge_tol << "\n";
            }
            return merged;
        }

        all_log << "retry=" << retry << " rejected by intersection/empty check"
                << ", ok_faces=" << ok_faces << "\n";
    }

    throw std::runtime_error(std::string("generateSurfaceMesh: all retries failed\n") + all_log.str());
}

} // namespace mesh_api
