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

namespace surface_mesh_api {
inline void save_face_meshes(
    const std::vector<TiGER::SurfaceMesh>& face_meshes,
    int                                    attempt,
    const std::string&                     output_dir = "../output")
{
    _mkdir(output_dir.c_str());
    for (int i = 0; i < static_cast<int>(face_meshes.size()); ++i) {
        if (face_meshes[i].tris.empty())
            continue;

        const std::string file_name = output_dir + "/"
            + "output_surface_face_" + std::to_string(i)
            + "_attempt_" + std::to_string(attempt) + ".vtk";
        TiGER::writeMesh(file_name, face_meshes[i]);
    }
}
inline void save_output_mesh(const TiGER::SurfaceMesh& mesh,
                             const std::string&        mesh_name,
                             const std::string&        output_dir = "../output")
{
    _mkdir(output_dir.c_str());
    const std::string output_path = output_dir + "/" + mesh_name + ".vtk";
    TiGER::writeMesh(output_path, mesh);
    std::cout << "[API] Saved output mesh to " << output_path << "\n";
}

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
    explicit SurfaceMeshApiRunner(const std::string& output_dir_ = "../output",
                                 std::ostream*                      log_buf_ptr = nullptr)
        : output_dir(output_dir_), log_buf(log_buf_ptr ? *log_buf_ptr : std::cerr)
    {
        _mkdir(output_dir_.c_str());
    }

    bool generate(
        TiGER::Geometry&                                geometry,
        const TiGER::SizingFunction&                    size_fn_in,
        const surface_mesh_utils::SurfaceMeshAPIParams& params,
        TiGER::SurfaceMesh&                             output_mesh)
    {

        if (geometry.surfaces_.empty()) {
            log_buf << "[API] Error: no surfaces found in initialized geometry.\n";
            fail("no surfaces found in initialized geometry");
        }

        log_buf  << "[API] Model loaded: "
                 << geometry.curves_.size() << " curves, "
                 << geometry.surfaces_.size() << " surfaces.\n";

        TiGER::SizingManager sizing_manager;
        TiGER::SizingFunction size_fn = size_fn_in;
        if (!size_fn) {
            log_buf << "[API] Generating sizing function from STL bbox...\n";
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
        const int max_retries = params.max_scale_retries;

        for (int attempt = 0; attempt <= max_retries; ++attempt) {
            if (attempt > 0) {
                current_scale *= params.scale_factor;
            }

            log_buf << "\n============================================================\n";
            log_buf << "[API] Starting attempt " << attempt
                     << " / " << max_retries
                     << " | scale=" << current_scale << "\n";
            log_buf << "============================================================\n";

            const double scale = current_scale;
            TiGER::SizingFunction scaled_fn =
                [&size_fn, scale](const double& x, const double& y, const double& z) {
                    return size_fn(x, y, z) * scale;
                };

            std::vector<TiGER::LineMesh> segments(geometry.curves_.size());
            TiGER::CurveParameters curve_args;
            for (int i = 0; i < static_cast<int>(geometry.curves_.size()); ++i) {
                surface_mesh_utils::discretize_curve(
                    geometry.curves_[i], scaled_fn, curve_args, segments[i]);
            }
            
            auto dedup_res = endpoint_dedup::dedupe_endpoints(segments, geometry, attempt, &log_buf);
            bool ok = dedup_res.check_ok;
            if(!ok){
                log_buf << "[API] ------ Endpoint deduplication failed in attempt ------ " << attempt << ".\n";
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
                log_buf << "[API]  Face " << i
                             << " (curves=" << surface_boundaries[i].size() << ") ...\n";

                auto&       surface = geometry.surfaces_[i];
                const auto& boundary = surface_boundaries[i];
                TiGER::SurfaceMesh& mesh = face_meshes[i];
                bool face_ok = false;

                if (!face_ok) {
                    TiGER::SurfaceMesh aft_out;
                    if (surface_mesh_utils::try_aft(surface, boundary, scaled_fn, aft_out)) {
                        if (surface_mesh_utils::check_face_self_intersection(aft_out)) {
                            mesh = aft_out;
                            face_ok = true;
                            log_buf << "[API]   Face " << i
                                     << " OK via AFT (tris=" << mesh.tris.size() << ").\n";
                        } else {
                            log_buf << "[API]   Face " << i
                                     << " AFT: intersection check failed.\n";
                        }
                    } else {
                        log_buf << "[API]   Face " << i << " AFT: meshing failed.\n";
                    }
                }

                // if (!face_ok) {
                //     TiGER::SurfaceMesh dt_out;
                //     if (surface_mesh_utils::try_dt_remesh(surface, boundary, scaled_fn, dt_out)) {
                //         if (surface_mesh_utils::check_face_self_intersection(dt_out)) {
                //             mesh = dt_out;
                //             face_ok = true;
                //             log_buf << "[API]   Face " << i
                //                      << " OK via DT+Remesh (tris=" << mesh.tris.size() << ").\n";
                //         } else {
                //             log_buf << "[API]   Face " << i
                //                      << " DT+Remesh: intersection check failed.\n";
                //         }
                //     } else {
                //         log_buf << "[API]   Face " << i << " DT+Remesh: meshing failed.\n";
                //     }
                // }

                if (!face_ok) {
                    log_buf << "[API]   Face " << i << " ALL algorithms failed.\n";
                    save_face_meshes(face_meshes, attempt, output_dir);
                    log_buf << "[API] Saved face meshes for diagnostics to " << output_dir << ".\n";
                    all_ok = false;
                    break;
                }
            }

            if (all_ok) {
                TiGER::SurfaceMesh merged;
                TiGER::mergeMesh(face_meshes, merged);
                log_buf << "[API] Merged mesh: " << merged.tris.size() << " triangles.\n";

                if (surface_mesh_utils::check_total_intersection(merged)) {
                    log_buf << "[API] Total intersection check passed.\n";
                    TiGER::writeMesh(output_dir + "/output_surface_mesh.vtk", merged);
                    log_buf << "[API] Saved merged surface mesh to " << output_dir << "/output_surface_mesh.vtk\n";
                    output_mesh = merged;
                    return true;
                }
                log_buf << "[API] Total intersection check failed.\n";
            } else {
                log_buf << "[API] Some faces could not be meshed.\n";
            }

            // log_buf << "[API] Using fallback: STL (tessellateGeometry) + Remesh for attempt " << attempt << ".\n";
            
            // TiGER::SurfaceMesh stl_mesh;
            // TiGER::generateStlParameters tess_args;
            // TiGER::tessellateGeometry(geometry, stl_mesh, tess_args);
            
            // log_buf << "[API] Calling TGrid_Repair to fix STL mesh...\n";
            // TiGER::TMeshSurfParameter repair_args;
            // repair_args.settmesh_round(false);
            // TiGER::SurfaceMesh repaired_stl;
            // try {
            //     TiGER::discrete_geometry_repair::TGrid_Repair(stl_mesh, repair_args, repaired_stl);
            //     if (!repaired_stl.tris.empty()) {
            //         stl_mesh = repaired_stl;
            //         log_buf << "[API] TGrid_Repair succeeded.\n";
            //     }
            // } catch (...) {
            //     log_buf << "[API] Exception in TGrid_Repair caught. Proceeding with original STL mesh.\n";
            // }
            
            // TiGER::TMeshSurfRemeshParameter remesh_args;
            // remesh_args.settremesh_b_extern_sizefield(true);
            // remesh_args.size_function = scaled_fn; 
            // // remesh_args.settremesh_eps(1e-5);
            // // remesh_args.settremesh_feature_angle_(180);
            // // remesh_args.settremesh_split_num(2);
            // // remesh_args.settremesh_max_pass(10);
            // TiGER::SurfaceMesh remeshed_stl;
            // try {
            //     TiGER::discretize_surface_remesh::TGrid_Opt(stl_mesh, remesh_args, remeshed_stl);
            // } catch (...) {
            //     log_buf << "[API] Exception in fallback TGrid_Opt caught.\n";
            // }
            
            // if (remeshed_stl.tris.empty()) {
            //     log_buf << "[API] Remesh failed completely.\n";
            //     if (attempt < max_retries) {
            //         log_buf << "[API] Moving to next attempt.\n";
            //         continue;
            //     } else {
            //         fail("all attempts exhausted; could not generate valid mesh");
            //     }
            // }
            // log_buf << "[API] Remesh succeeded for attempt " << attempt << ".\n";

            // if (surface_mesh_utils::check_total_intersection(remeshed_stl)) {
            //     log_buf << "[API] Intersection check passed.\n";
            //     output_mesh = remeshed_stl;
            //     TiGER::writeMesh(output_dir + "/output_surface_mesh.vtk", output_mesh);
            //     log_buf << "[API] Saved fallback surface mesh to " << output_dir << "/output_surface_mesh.vtk\n";
            //     return true;
            // } else {
            //     log_buf << "[API] Intersection check failed.\n";
            //     if (attempt < max_retries) {
            //         log_buf << "[API] Moving to next attempt.\n";
            //         continue;
            //     } else {
            //         log_buf << "[API] All attempts exhausted; fallback intersection check failed.\n";
            //         fail("all attempts exhausted; fallback intersection check failed");
            //     }
            // }
        }

        current_scale = 1.0; // reset scale for diagnostics
        log_buf << "[API] Failed to generate mesh after " << max_retries << " attempts.\n";
        log_buf << "[API] Starting fallback: STL (tessellateGeometry) + Remesh with rescaling.\n";
        for(int attempt = 0; attempt <= max_retries; ++attempt){
            if (attempt > 0) {
                current_scale *= params.scale_factor;
            }

            log_buf << "\n============================================================\n";
            log_buf << "[API] Starting |STL + Remesh| attempt " << attempt
                     << " / " << max_retries
                     << " | scale=" << current_scale << "\n";
            log_buf << "============================================================\n";

            const double scale = current_scale;
            TiGER::SizingFunction scaled_fn =
                [&size_fn, scale](const double& x, const double& y, const double& z) {
                    return size_fn(x, y, z) * scale;
                };
            TiGER::SurfaceMesh stl_mesh;
            TiGER::generateStlParameters tess_args;
            TiGER::tessellateGeometry(geometry, stl_mesh, tess_args);
            
            log_buf << "[API] Calling TGrid_Repair to fix STL mesh...\n";
            TiGER::TMeshSurfParameter repair_args;
            repair_args.settmesh_round(false);
            TiGER::SurfaceMesh repaired_stl;
            try {
                TiGER::discrete_geometry_repair::TGrid_Repair(stl_mesh, repair_args, repaired_stl);
                if (!repaired_stl.tris.empty()) {
                    stl_mesh = repaired_stl;
                    log_buf << "[API] TGrid_Repair succeeded.\n";
                }
            } catch (...) {
                log_buf << "[API] Exception in TGrid_Repair caught. Proceeding with original STL mesh.\n";
            }
            
            // TiGER::TMeshSurfRemeshParameter remesh_args;
            // remesh_args.settremesh_b_extern_sizefield(true);
            // remesh_args.size_function = scaled_fn; 
            // // remesh_args.settremesh_eps(1e-5);
            // // remesh_args.settremesh_feature_angle_(180);
            // // remesh_args.settremesh_split_num(2);
            // // remesh_args.settremesh_max_pass(10);
            // TiGER::SurfaceMesh remeshed_stl;
            // try {
            //     TiGER::discretize_surface_remesh::TGrid_Opt(stl_mesh, remesh_args, remeshed_stl);
            // } catch (...) {
            //     log_buf << "[API] Exception in fallback TGrid_Opt caught.\n";
            // }
            
            // if (remeshed_stl.tris.empty()) {
            //     log_buf << "[API] Remesh failed completely.\n";
            //     if (attempt < max_retries) {
            //         log_buf << "[API] Moving to next attempt.\n";
            //         continue;
            //     } else {
            //         fail("all attempts exhausted; could not generate valid mesh");
            //     }
            // }
            // log_buf << "[API] Remesh succeeded for attempt " << attempt << ".\n";

            if (surface_mesh_utils::check_total_intersection(stl_mesh)) {
                log_buf << "[API] Intersection check passed.\n";
                output_mesh = stl_mesh;
                TiGER::writeMesh(output_dir + "/output_surface_mesh.vtk", output_mesh);
                log_buf << "[API] Saved fallback surface mesh to " << output_dir << "/output_surface_mesh.vtk\n";
                return true;
            } else {
                log_buf << "[API] Intersection check failed.\n";
                if (attempt < max_retries) {
                    log_buf << "[API] Moving to next attempt.\n";
                    continue;
                } else {
                    log_buf << "[API] All attempts exhausted; fallback intersection check failed.\n";
                    fail("all attempts exhausted; fallback intersection check failed");
                }
            }
        }

        log_buf << "[API] Unexpected termination: retry loop exited without success.\n";
        fail("unexpected termination in retry loop");
    }

    bool generate(
        const std::string&                              model_path,
        const TiGER::SizingFunction&                    size_fn_in,
        const surface_mesh_utils::SurfaceMeshAPIParams& params,
        TiGER::SurfaceMesh&                             output_mesh)
    {
        TiGER::Geometry geometry;
        TiGER::readModelParameters args;
        TiGER::readGeometry(model_path, geometry, args);
        return generate(geometry, size_fn_in, params, output_mesh);
    }

public:
    std::string output_dir;
    std::ostream& log_buf;

    [[noreturn]] void fail(const std::string& reason)
    {
        throw SurfaceMeshApiException(reason);
    }

    bool save_face_geometry(
        const TiGER::Geometry& geometry,
        int                    face_idx,
        int                    attempt)
    {
        if (face_idx < 0 || face_idx >= static_cast<int>(geometry.surfaces_.size()))
            return false;
        if (face_idx >= static_cast<int>(geometry.topo_surf_to_curves_.size()))
            return false;

        _mkdir(output_dir.c_str());

        TiGER::Geometry face_geometry;
        face_geometry.surfaces_.push_back(geometry.surfaces_[face_idx]);

        const auto& source_curve_ids = geometry.topo_surf_to_curves_[face_idx];
        std::vector<int> local_curve_ids;
        local_curve_ids.reserve(source_curve_ids.size());
        for (int curve_idx : source_curve_ids) {
            if (curve_idx < 0 || curve_idx >= static_cast<int>(geometry.curves_.size()))
                continue;
            local_curve_ids.push_back(static_cast<int>(face_geometry.curves_.size()));
            face_geometry.curves_.push_back(geometry.curves_[curve_idx]);
        }

        face_geometry.topo_surf_to_curves_.push_back(std::move(local_curve_ids));
        face_geometry.topo_body_to_surfs_.push_back({0});
        face_geometry.topo_curve_to_surfs_.resize(face_geometry.curves_.size());
        for (auto& surf_ids : face_geometry.topo_curve_to_surfs_)
            surf_ids.push_back(0);

        const auto face_name_it = geometry.mp_face_name.find(face_idx);
        if (face_name_it != geometry.mp_face_name.end())
            face_geometry.mp_face_name[0] = face_name_it->second;

        const std::string output_path = output_dir + "/"
            + "failed_face_" + std::to_string(face_idx)
            + "_attempt_" + std::to_string(attempt) + ".step";
        const int export_code = TiGER::exportSTEP(face_geometry, output_path);
        log_buf << "[API] Exported face geometry to " << output_path
                 << " with code " << export_code << "\n";
        return true;
    }
    inline void dump_loop_fail_diag(
    std::ostream&                              log_buf,
    int                                        attempt,
    int                                        face_idx,
    const std::vector<TiGER::LineMesh>&        boundary,
    const endpoint_loop_detect::LoopDetectionResult& res)
{
    const auto& coords = res.canonical_coords;

    auto dump_id_sequence = [&](const std::vector<int>& ids, const char* indent) {
        log_buf << indent << "canonical_ids=[";
        for (int i = 0; i < static_cast<int>(ids.size()); ++i) {
            if (i > 0)
                log_buf << " -> ";
            log_buf << ids[i];
        }
        log_buf << "]\n";
    };

    log_buf << "\n============================================================\n";
    log_buf << "Surface Mesh Preprocess Diagnostic Log\n";
    log_buf << "============================================================\n";
    log_buf << "Attempt: " << attempt << "\n";
    log_buf << "Face Index: " << face_idx << "\n";
    log_buf << "Failure Reason: " << res.message << "\n";
    log_buf << "Canonical Node Count: " << coords.size() << "\n";

    log_buf << "\n1. Canonical Node Map (count=" << coords.size() << ")\n";
    // for (int node_id = 0; node_id < static_cast<int>(coords.size()); ++node_id) {
    //     const auto& p = coords[node_id];
    //     log_buf << "  node[" << node_id << "] = ("
    //              << p[0] << "," << p[1] << "," << p[2] << ")\n";
    // }

    log_buf << "\n2. Raw Boundaries (count=" << boundary.size() << ")\n";
    for (int k = 0; k < static_cast<int>(boundary.size()); ++k) {
        const auto& ids = res.canonical_id_map[k];
        log_buf << "  boundary[" << k << "] points=" << ids.size() << "\n";
        dump_id_sequence(ids, "    ");
    }

    log_buf << "\n3. Detected Loops (count=" << res.loops.size() << ")\n";
    for (int li = 0; li < static_cast<int>(res.loops.size()); ++li) {
        const auto& loop = res.loops[li];
        log_buf << "  loop[" << li << "] points=" << loop.size() << "\n";
        dump_id_sequence(loop, "    ");
    }

    log_buf << "\n4. Dangling Chains (count=" << res.dangling_chains.size() << ")\n";
    for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
        const auto& chain = res.dangling_chains[ci];
        log_buf << "  chain[" << ci << "] points=" << chain.size() << "\n";
        dump_id_sequence(chain, "    ");
    }

    log_buf << "\n5. Duplicate Topology Edges Dropped During Graph Build (count="
                << res.duplicate_topo_edges.size() << ")\n";
    for (int di = 0; di < static_cast<int>(res.duplicate_topo_edges.size()); ++di) {
        const auto& dup = res.duplicate_topo_edges[di];
        log_buf << "  duplicate[" << di << "] boundary=" << dup.boundary_idx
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

        log_buf << "\n6. Free-End Gap Analysis\n";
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

            log_buf << "  chain[" << fe.chain << "] free_end_node=" << fe.node
                        << ", nearest_node=" << nearest
                        << ", gap=" << min_dist;
            if (pair_chain >= 0)
                log_buf << ", likely paired with chain[" << pair_chain << "] free end";
            log_buf << "\n";
        }
    } else {
        log_buf << "\n6. Free-End Gap Analysis\n";
        log_buf << "  No dangling chains or canonical nodes. Analysis skipped.\n";
    }

    log_buf << "[API] Face " << face_idx
                << " loop detection failed at attempt " << attempt << ": "
                << res.message << "\n";
}
};

inline bool generate_surface_mesh_api(
    TiGER::Geometry&                                geometry,
    const TiGER::SizingFunction&                    size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh&                             output_mesh,
    const std::string&                              output_dir = "../output",
    std::ostream*                                   out_log = nullptr)
{
    SurfaceMeshApiRunner runner(output_dir, out_log);
    return runner.generate(geometry, size_fn_in, params, output_mesh);
}

inline bool generate_surface_mesh_api(
    const std::string&                              model_path,
    const TiGER::SizingFunction&                    size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh&                             output_mesh,
    const std::string&                              output_dir = "../output",
    std::ostream*                                   out_log = nullptr)
{
    SurfaceMeshApiRunner runner(output_dir, out_log);
    return runner.generate(model_path, size_fn_in, params, output_mesh);
}

} // namespace surface_mesh_api_test_utils