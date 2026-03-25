#pragma once

/**
 * @file surface_mesh_api.hpp
 * @brief Surface mesh API 测试驱动的公共辅助函数。
 */

#include "endpoint_dedup.hpp"
#include "endpoint_loop_detect.hpp"
#include "surface_mesh_utils.hpp"
#include "dsurf_tgrid_bet/tmeshsurf_repair.h"
#include "tiger.h"

#include <omp.h>
#include <direct.h>

#include <algorithm>
#include <array>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace surface_mesh_utils;

/**
 * @brief 面网格生成 API 的控制参数
 */
struct SurfaceMeshArgs {
    int    max_scale_retries = 3;    ///< 调小尺寸场重试次数，默认 0（不重试）
    double scale_factor      = 0.7;  ///< 每次缩小尺寸场的比例
    double merge_tol         = 1e-6; ///< mergeMesh 时的容差

    TiGER::Geometry geometry;
    TiGER::SizingFunction size_fn;
    bool use_dt = false;
    std::ostream* log = &std::cerr;
    bool use_dedup = 0;
    int dedup_plan = 1;

    TiGER::generateStlParameters tess_args;
    TiGER::SurfaceMesh repaired_stl;
    TiGER::IsotropicSurfaceParametersTri iso_args;
    TiGER::DtSingleSurfaceParameters dts_args;
};

namespace surface_mesh_api {
class SurfaceMeshApiException : public std::runtime_error {
public:
    SurfaceMeshApiException(const std::string& reason)
        : std::runtime_error(build_message(reason))
    {
    }

private:
    static std::string build_message(const std::string& reason)
    {
        return "[API] " + reason;
    }
};

class SurfaceMeshApiRunner {
public:
    explicit SurfaceMeshApiRunner(SurfaceMeshArgs &sm_args)
        : sm_args(sm_args)
    {
        log_buf = sm_args.log;
    }

    bool generate(
        TiGER::Geometry&                                geometry,
        SurfaceMeshArgs& sm_args)
    {
        if (geometry.surfaces_.empty()) {
            (*log_buf) << "[API] Error: no surfaces found in initialized geometry.\n";
            fail("no surfaces found in initialized geometry");
        }

        (*log_buf)  << "[API] Model loaded: "
                 << geometry.curves_.size() << " curves, "
                 << geometry.surfaces_.size() << " surfaces.\n";

        TiGER::SizingManager sizing_manager;
        TiGER::SizingFunction size_fn = sm_args.size_fn;
        if (!size_fn) {
            (*log_buf) << "[API] Generating sizing function from STL bbox...\n";
            TiGER::SurfaceMesh stl;
            TiGER::generateStlParameters tessArgs;
            TiGER::tessellateGeometry(geometry, stl, tessArgs);

            double xmin, xmax, ymin, ymax, zmin, zmax;
            xmin = ymin = zmin = std::numeric_limits<double>::max();
            xmax = ymax = zmax = std::numeric_limits<double>::lowest();

            for (const auto &point : stl.coords)
            {
                xmin = xmin > point[0] ? point[0] : xmin;
                ymin = ymin > point[1] ? point[1] : ymin;
                zmin = zmin > point[2] ? point[2] : zmin;

                xmax = xmax > point[0] ? xmax : point[0];
                ymax = ymax > point[1] ? ymax : point[1];
                zmax = zmax > point[2] ? zmax : point[2];
            }

            double maxCurveLen = std::max({xmax - xmin, ymax - ymin, zmax - zmin});

            TiGER::BackGroundSourceParameters source;
            source.setsizef_backgrondmesh(stl);
            source.setsizef_curvature_type(TiGER::Bkgcurvature::DISCRETE_VORONOI);
            source.setsizef_feature_edge_type(TiGER::BkgFeatureEdge::DISCRETE_REGIONS);
            source.setsizef_backgroundmesh_regions(stl.regions);
            source.setsizef_hmax(maxCurveLen / 20.0);
            source.setsizef_hmin(maxCurveLen / 1000.0);
            auto handler = TiGER::SizingFunc::initSource(source);
            TiGER::SizingFunc::addSizingHandler(handler, sizing_manager);

            size_fn = [&sizing_manager](const double& x, const double& y, const double& z)
            {
                return TiGER::SizingFunc::getSizingValue(x, y, z, sizing_manager);
            };
        }

        double current_scale = 1.0;
        const int max_retries = sm_args.max_scale_retries;

        for (int attempt = 0; attempt <= max_retries; ++attempt) {
            if (attempt > 0) {
                current_scale *= sm_args.scale_factor;
            }

            (*log_buf) << "\n============================================================\n";
            (*log_buf) << "[API] Starting attempt " << attempt
                     << " / " << max_retries
                     << " | scale=" << current_scale << "\n";
            (*log_buf) << "============================================================\n";

            const double scale = current_scale;
            TiGER::SizingFunction scaled_fn =
                [&size_fn, scale](const double& x, const double& y, const double& z) {
                    return size_fn(x, y, z) * scale;
                };

            std::vector<TiGER::LineMesh> segments(geometry.curves_.size());
            TiGER::CurveParameters curve_args;
            for (int i = 0; i < static_cast<int>(geometry.curves_.size()); ++i) {
                discretize_curve(
                    geometry.curves_[i], scaled_fn, curve_args, segments[i]);
            }
            
            if(sm_args.use_dedup){
                auto dedup_res = sm_args.dedup_plan == 1 ? 
                endpoint_dedup::dedupe_endpoints_plan_A(segments, geometry, attempt, &(*log_buf)) :
                endpoint_dedup::dedupe_endpoints_plan_B(segments, geometry, attempt, &(*log_buf));
                bool ok = dedup_res.check_ok;
                if(!ok){
                    (*log_buf) << "[API] ------ Endpoint deduplication failed in attempt ------ " << attempt << ".\n";
                }
            }


            std::vector<std::vector<TiGER::LineMesh>> surface_boundaries(
                geometry.surfaces_.size());

            for (int i = 0; i < static_cast<int>(geometry.topo_surf_to_curves_.size()); ++i) {
                for (int curve_idx : geometry.topo_surf_to_curves_[i])
                    surface_boundaries[i].push_back(segments[curve_idx]);
            }

            bool all_ok = true;
            std::vector<TiGER::SurfaceMesh> face_meshes(geometry.surfaces_.size());
            
            for (int i = 0; i < static_cast<int>(geometry.surfaces_.size()); ++i) {
                (*log_buf) << "[API]  Face " << i
                             << " (curves=" << surface_boundaries[i].size() << ") ...\n";

                auto&       surface = geometry.surfaces_[i];
                const auto& boundary = surface_boundaries[i];
                TiGER::SurfaceMesh& mesh = face_meshes[i];
                bool face_ok = false;

                if (!face_ok) {
                    TiGER::SurfaceMesh aft_out;
                    if (!try_aft(surface, boundary, scaled_fn, sm_args.iso_args, aft_out)) {
                        (*log_buf) << "[API]   Face " << i << " AFT: meshing failed.\n";
                    }
                    face_ok = true;
                    mesh = aft_out;
                }

                if (!face_ok && sm_args.use_dt) {
                    TiGER::SurfaceMesh dt_out;
                    if (!try_dt_remesh(surface, boundary, scaled_fn, sm_args.dts_args, dt_out)) {
                        (*log_buf) << "[API]   Face " << i << " DT+Remesh: meshing failed.\n";
                    }
                    face_ok = true;
                    mesh = dt_out;
                 }

                if (!face_ok) {
                    (*log_buf) << "[API]   Face " << i << " ALL algorithms failed.\n";
                    all_ok = false;
                    break;
                }
            }
            if (all_ok) {
                TiGER::SurfaceMesh merged;
                TiGER::mergeMesh(face_meshes, merged);
                (*log_buf) << "[API] Merged mesh: " << merged.tris.size() << " triangles.\n";

                if (check_total_intersection(merged)) {
                    (*log_buf) << "[API] Total intersection check passed.\n";
                    return true;
                }
                (*log_buf) << "[API] Total intersection check failed.\n";
            } else {
                (*log_buf) << "[API] Some faces could not be meshed.\n";
            }
        }

        current_scale = 1.0; // reset scale for diagnostics
        (*log_buf) << "[API] Failed to generate mesh after " << max_retries << " attempts.\n";
        (*log_buf) << "[API] Starting fallback: STL (tessellateGeometry) + Remesh with rescaling.\n";
        for(int attempt = 0; attempt <= max_retries; ++attempt){
            if (attempt > 0) {
                current_scale *= sm_args.scale_factor;
            }

            (*log_buf) << "\n============================================================\n";
            (*log_buf) << "[API] Starting |STL + Remesh| attempt " << attempt
                     << " / " << max_retries
                     << " | scale=" << current_scale << "\n";
            (*log_buf) << "============================================================\n";

            const double scale = current_scale;
            TiGER::SizingFunction scaled_fn =
                [&size_fn, scale](const double& x, const double& y, const double& z) {
                    return size_fn(x, y, z) * scale;
                };
            TiGER::SurfaceMesh stl_mesh;
            TiGER::generateStlParameters tess_args = sm_args.tess_args;
            // TiGER::tessellateGeometry(geometry, stl_mesh, sm_args.tess_args);//会报错
            TiGER::tessellateGeometry(geometry, stl_mesh, tess_args);//不报错，神秘
            
            (*log_buf) << "[API] Calling TGrid_Repair to fix STL mesh...\n";
            TiGER::TMeshSurfParameter repair_args;
            repair_args.settmesh_round(false);
            TiGER::SurfaceMesh repaired_stl = sm_args.repaired_stl;
            try {
                TiGER::discrete_geometry_repair::TGrid_Repair(stl_mesh, repair_args, repaired_stl);
                if (!repaired_stl.tris.empty()) {
                    stl_mesh = repaired_stl;
                    (*log_buf) << "[API] TGrid_Repair succeeded.\n";
                }
            } catch (...) {
                (*log_buf) << "[API] Exception in TGrid_Repair caught. Proceeding with original STL mesh.\n";
            }

            if (check_total_intersection(stl_mesh)) {
                (*log_buf) << "[API] Intersection check passed.\n";
                return true;
            } else {
                (*log_buf) << "[API] Intersection check failed.\n";
                if (attempt < max_retries) {
                    (*log_buf) << "[API] Moving to next attempt.\n";
                    continue;
                } else {
                    (*log_buf) << "[API] All attempts exhausted; fallback intersection check failed.\n";
                    fail("all attempts exhausted; fallback intersection check failed");
                }
            }
        }

        (*log_buf) << "[API] Unexpected termination: retry loop exited without success.\n";
        fail("unexpected termination in retry loop");
    }

public:
    SurfaceMeshArgs sm_args;
    std::ostream* log_buf;

    [[noreturn]] void fail(const std::string& reason)
    {
        throw SurfaceMeshApiException(reason);
    }

    inline void dump_loop_fail_diag(
    int                                        attempt,
    int                                        face_idx,
    const std::vector<TiGER::LineMesh>&        boundary,
    const endpoint_loop_detect::LoopDetectionResult& res)
{
    const auto& coords = res.canonical_coords;

    auto dump_id_sequence = [&](const std::vector<int>& ids, const char* indent) {
        (*log_buf) << indent << "canonical_ids=[";
        for (int i = 0; i < static_cast<int>(ids.size()); ++i) {
            if (i > 0)
                (*log_buf) << " -> ";
            (*log_buf) << ids[i];
        }
        (*log_buf) << "]\n";
    };

    (*log_buf) << "\n============================================================\n";
    (*log_buf) << "Surface Mesh Preprocess Diagnostic Log\n";
    (*log_buf) << "============================================================\n";
    (*log_buf) << "Attempt: " << attempt << "\n";
    (*log_buf) << "Face Index: " << face_idx << "\n";
    (*log_buf) << "Failure Reason: " << res.message << "\n";
    (*log_buf) << "Canonical Node Count: " << coords.size() << "\n";

    (*log_buf) << "\n1. Canonical Node Map (count=" << coords.size() << ")\n";
    // for (int node_id = 0; node_id < static_cast<int>(coords.size()); ++node_id) {
    //     const auto& p = coords[node_id];
    //     (*log_buf) << "  node[" << node_id << "] = ("
    //              << p[0] << "," << p[1] << "," << p[2] << ")\n";
    // }

    (*log_buf) << "\n2. Raw Boundaries (count=" << boundary.size() << ")\n";
    for (int k = 0; k < static_cast<int>(boundary.size()); ++k) {
        const auto& ids = res.canonical_id_map[k];
        (*log_buf) << "  boundary[" << k << "] points=" << ids.size() << "\n";
        dump_id_sequence(ids, "    ");
    }

    (*log_buf) << "\n3. Detected Loops (count=" << res.loops.size() << ")\n";
    for (int li = 0; li < static_cast<int>(res.loops.size()); ++li) {
        const auto& loop = res.loops[li];
        (*log_buf) << "  loop[" << li << "] points=" << loop.size() << "\n";
        dump_id_sequence(loop, "    ");
    }

    (*log_buf) << "\n4. Dangling Chains (count=" << res.dangling_chains.size() << ")\n";
    for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
        const auto& chain = res.dangling_chains[ci];
        (*log_buf) << "  chain[" << ci << "] points=" << chain.size() << "\n";
        dump_id_sequence(chain, "    ");
    }

    (*log_buf) << "\n5. Duplicate Topology Edges Dropped During Graph Build (count="
                << res.duplicate_topo_edges.size() << ")\n";
    for (int di = 0; di < static_cast<int>(res.duplicate_topo_edges.size()); ++di) {
        const auto& dup = res.duplicate_topo_edges[di];
        (*log_buf) << "  duplicate[" << di << "] boundary=" << dup.boundary_idx
                    << ", canonical=(" << dup.canonical_a << "," << dup.canonical_b << ")\n";
    }

    if (!res.dangling_chains.empty() && !coords.empty()) {
        struct FreeEnd { int node; int chain; };
        std::vector<FreeEnd> free_ends;
        for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
            const auto& ch = res.dangling_chains[ci];
            free_ends.push_back({ch.front(), ci});
            if (static_cast<int>(ch.size()) > 1)
                free_ends.push_back({ch.back(), ci});
        }

        (*log_buf) << "\n6. Free-End Gap Analysis\n";
        for (const auto& fe : free_ends) {
            const auto& pa = coords[fe.node];
            double      min_dist = std::numeric_limits<double>::max();
            int         nearest  = -1;

            const auto& same_chain = res.dangling_chains[fe.chain];
            for (const auto& fe2 : free_ends) {
                int j = fe2.node;
                if (j == fe.node)
                    continue;
                const auto& pb = coords[j];
                const double dx = pb[0] - pa[0];
                const double dy = pb[1] - pa[1];
                const double dz = pb[2] - pa[2];
                const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d < min_dist) {
                    min_dist = d;
                    nearest  = j;
                }
            }
            if (nearest < 0)
                continue;

            int pair_chain = -1;
            for (const auto& other : free_ends) {
                if (other.node == nearest) {
                    pair_chain = other.chain;
                    break;
                }
            }

            (*log_buf) << "  chain[" << fe.chain << "] free_end_node=" << fe.node
                        << ", nearest_node=" << nearest
                        << ", gap=" << min_dist;
            if (pair_chain >= 0)
                (*log_buf) << ", likely paired with chain[" << pair_chain << "] free end";
            (*log_buf) << "\n";
        }
    } else {
        (*log_buf) << "\n6. Free-End Gap Analysis\n";
        (*log_buf) << "  No dangling chains or canonical nodes. Analysis skipped.\n";
    }

    (*log_buf) << "[API] Face " << face_idx
                << " loop detection failed at attempt " << attempt << ": "
                << res.message << "\n";
}
};

inline bool generate_surface_mesh_api(
    TiGER::Geometry&                                geometry,
    SurfaceMeshArgs& sm_args)
{
    SurfaceMeshApiRunner runner(sm_args);
    return runner.generate(geometry, sm_args);  
}



} // namespace surface_mesh_api_test_utils
