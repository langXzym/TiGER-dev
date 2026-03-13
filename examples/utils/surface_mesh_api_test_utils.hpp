#pragma once

/**
 * @file surface_mesh_api_test_utils.hpp
 * @brief Surface mesh API 测试驱动的公共辅助函数。
 */

#include "endpoint_loop_detect.hpp"
#include "surface_mesh_utils.hpp"
#include "tiger.h"

#include <direct.h>

#include <algorithm>
#include <array>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace surface_mesh_api_test_utils {

inline auto find_first_existing_path(const std::vector<std::string>& candidates) -> std::string
{
    for (const auto& path : candidates) {
        std::ifstream ifs(path.c_str(), std::ios::in);
        if (ifs.good())
            return path;
    }
    return "";
}

inline double estimate_model_diag(TiGER::Geometry& geometry)
{
    TiGER::SizingFunction huge_fn =
        [](const double&, const double&, const double&) { return 1e18; };

    std::array<double, 3> lo = {1e300, 1e300, 1e300};
    std::array<double, 3> hi = {-1e300, -1e300, -1e300};

    TiGER::CurveParameters curve_args;
    for (int i = 0; i < static_cast<int>(geometry.curves_.size()); ++i) {
        TiGER::LineMesh tmp;
        surface_mesh_utils::discretize_curve(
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

struct AutoSizingEstimate {
    double bbox_diag = 0.0;
    double curve_complexity = 1.0;
    double surface_complexity = 1.0;
    double complexity_scale = 1.0;
    double target_size = 1e-3;
};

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

inline void save_face_meshes(
    const std::vector<TiGER::SurfaceMesh>& face_meshes,
    int                                    attempt,
    const std::string&                     output_dir = "../output")
{
    _mkdir(output_dir.c_str());
    for (int i = 0; i < static_cast<int>(face_meshes.size()); ++i) {
        if (face_meshes[i].tris.empty())
            continue;

        const std::string file_name = output_dir + "/" + 
            "output_surface_face_" + std::to_string(i) +
            "_attempt_" + std::to_string(attempt) + ".vtk";
        TiGER::writeMesh(file_name, face_meshes[i]);
    }
}

inline std::string basename_without_extension(const std::string& path)
{
    const std::size_t slash_pos = path.find_last_of("/\\");
    const std::string file_name =
        (slash_pos == std::string::npos) ? path : path.substr(slash_pos + 1);
    const std::size_t dot_pos = file_name.find_last_of('.');
    return (dot_pos == std::string::npos) ? file_name : file_name.substr(0, dot_pos);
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

inline bool save_face_geometry(
    const TiGER::Geometry& geometry,
    int                    face_idx,
    int                    attempt,
    const std::string&     output_dir = "../output")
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
    std::cerr << "[API] Exported face geometry to " << output_path
              << " with code " << export_code << "\n";
    return true;
}

inline void dump_loop_fail_diag(
    int                                        attempt,
    int                                        face_idx,
    const std::vector<TiGER::LineMesh>&        boundary,
    const endpoint_dedup::LoopDetectionResult& res)
{
    const auto& coords = res.dedup.canonical_coords;
    const double eps   = res.dedup.merge_tol_used;

    auto dump_id_sequence = [&](const std::vector<int>& ids, const char* indent) {
        std::cerr << indent << "canonical_ids=[";
        for (int i = 0; i < static_cast<int>(ids.size()); ++i) {
            if (i > 0)
                std::cerr << " -> ";
            std::cerr << ids[i];
        }
        std::cerr << "]\n";
    };

    std::cerr << "\n============================================================\n";
    std::cerr << "Surface Mesh Preprocess Diagnostic Log\n";
    std::cerr << "============================================================\n";
    std::cerr << "Attempt: " << attempt << "\n";
    std::cerr << "Face Index: " << face_idx << "\n";
    std::cerr << "Failure Reason: " << res.message << "\n";
    std::cerr << "Endpoint Merge Tolerance: " << eps << "\n";
    std::cerr << "Endpoint Merge Count: " << res.dedup.num_merges << "\n";
    std::cerr << "Canonical Node Count: " << coords.size() << "\n";

    std::cerr << "\n1. Canonical Node Map (count=" << coords.size() << ")\n";
    for (int node_id = 0; node_id < static_cast<int>(coords.size()); ++node_id) {
        const auto& p = coords[node_id];
        std::cerr << "  node[" << node_id << "] = ("
            << p[0] << "," << p[1] << "," << p[2] << ")\n";
    }

    std::cerr << "\n2. Raw Boundaries (count=" << boundary.size() << ")\n";
    for (int k = 0; k < static_cast<int>(boundary.size()); ++k) {
        const auto& ids = res.dedup.canonical_id_map[k];
        std::cerr << "  boundary[" << k << "] points=" << ids.size() << "\n";
        dump_id_sequence(ids, "    ");
    }

    std::cerr << "\n3. Detected Loops (count=" << res.loops.size() << ")\n";
    for (int li = 0; li < static_cast<int>(res.loops.size()); ++li) {
        const auto& loop = res.loops[li];
        std::cerr << "  loop[" << li << "] points=" << loop.size() << "\n";
        dump_id_sequence(loop, "    ");
    }

    std::cerr << "\n4. Dangling Chains (count=" << res.dangling_chains.size() << ")\n";
    for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
        const auto& chain = res.dangling_chains[ci];
        std::cerr << "  chain[" << ci << "] points=" << chain.size() << "\n";
        dump_id_sequence(chain, "    ");
    }

    std::cerr << "\n5. Duplicate Topology Edges Dropped During Graph Build (count="
        << res.duplicate_topo_edges.size() << ")\n";
    for (int di = 0; di < static_cast<int>(res.duplicate_topo_edges.size()); ++di) {
        const auto& dup = res.duplicate_topo_edges[di];
        std::cerr << "  duplicate[" << di << "] boundary=" << dup.boundary_idx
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

        std::cerr << "\n6. Free-End Gap Analysis\n";
        for (const auto& fe : free_ends) {
            const auto& pa = coords[fe.node];
            double      min_dist = std::numeric_limits<double>::max();
            int         nearest  = -1;

            const auto& same_chain = res.dangling_chains[fe.chain];
            for (int j = 0; j < static_cast<int>(coords.size()); ++j) {
                if (j == fe.node)
                    continue;
                if (std::find(same_chain.begin(), same_chain.end(), j) != same_chain.end())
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
                if (other.node == nearest && other.chain != fe.chain) {
                    pair_chain = other.chain;
                    break;
                }
            }

            std::cerr << "  chain[" << fe.chain << "] free_end_node=" << fe.node
                << ", nearest_node=" << nearest
                << ", gap=" << min_dist
                << ", gap/eps=" << (eps > 0.0 ? min_dist / eps : 0.0)
                << ", suggested_min_eps=" << min_dist * 1.01;
            if (pair_chain >= 0)
                std::cerr << ", likely paired with chain[" << pair_chain << "] free end";
            std::cerr << "\n";
        }
    } else {
        std::cerr << "\n6. Free-End Gap Analysis\n";
        std::cerr << "  No dangling chains or canonical nodes. Analysis skipped.\n";
    }

    std::cerr << "[API] Face " << face_idx
              << " loop detection failed at attempt " << attempt << ": "
              << res.message << "\n";
}

inline bool generate_surface_mesh_api(
    TiGER::Geometry&                                geometry,
    const TiGER::SizingFunction&                    size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh&                             output_mesh,
    const std::string&                              output_dir = "../output"
)
{
    _mkdir(output_dir.c_str());
    if (geometry.surfaces_.empty()) {
        std::cerr << "[API] Error: no surfaces found in initialized geometry.\n";
        return false;
    }

    std::cout << "[API] Model loaded: "
              << geometry.curves_.size() << " curves, "
              << geometry.surfaces_.size() << " surfaces.\n";

    TiGER::SizingFunction size_fn = size_fn_in;
    if (!size_fn) {
        const AutoSizingEstimate auto_sizing = estimate_auto_sizing(geometry);
        std::cout << "[API] Auto sizing: bbox_diag=" << auto_sizing.bbox_diag
                  << "  complexity_scale=" << auto_sizing.complexity_scale
                  << "  target_size=" << auto_sizing.target_size << "\n";
        size_fn = [target = auto_sizing.target_size](const double&, const double&, const double&) {
            return target;
        };
    }

    double current_scale = 1.0;
    const int max_retries = params.max_scale_retries;

    for (int attempt = 0; attempt <= max_retries; ++attempt) {
        if (attempt > 0) {
            current_scale *= params.scale_factor;
        }

        std::cout << "\n============================================================\n";
        std::cout << "[API] Starting attempt " << attempt
                  << " / " << max_retries
                  << " | scale=" << current_scale << "\n";
        std::cout << "============================================================\n";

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

        std::vector<std::vector<TiGER::LineMesh>> surface_boundaries(
            geometry.surfaces_.size());
        for (int i = 0; i < static_cast<int>(geometry.topo_surf_to_curves_.size()); ++i) {
            for (int curve_idx : geometry.topo_surf_to_curves_[i])
                surface_boundaries[i].push_back(segments[curve_idx]);
        }

        bool preprocess_ok = true;
        for (int i = 0; i < static_cast<int>(geometry.surfaces_.size()); ++i) {
            endpoint_dedup::LoopDetectionResult res =
                endpoint_dedup::detect_loops(surface_boundaries[i]);
            if (!res.ok) {
                std::cerr << "[API] Face " << i
                          << " loop detection FAILED: " << res.message
                          << " -- preprocessing failed.\n";
                dump_loop_fail_diag(attempt, i, surface_boundaries[i], res);
                save_face_geometry(geometry, i, attempt, output_dir);
                preprocess_ok = false;
                break;
            }

            if (!surface_mesh_utils::check_boundary_self_intersection(
                    geometry.surfaces_[i], surface_boundaries[i])) {
                std::cerr << "[API] Face " << i
                          << " boundary self-intersection check FAILED -- preprocessing failed.\n";
                preprocess_ok = false;
                break;
            }
        }

        if (!preprocess_ok) {
            if (attempt < max_retries) {
                std::cout << "[API] Preprocess failed in attempt " << attempt
                          << ", moving to next attempt.\n";
                continue;
            }
            std::cerr << "[API] All attempts exhausted; preprocessing failed.\n";
            return false;
        }

        std::cout << "[API] Preprocess passed for all "
                  << geometry.surfaces_.size() << " surfaces (attempt " << attempt << ").\n";

        std::vector<TiGER::SurfaceMesh> face_meshes(geometry.surfaces_.size());
        bool all_ok = true;
        for (int i = 0; i < static_cast<int>(geometry.surfaces_.size()); ++i) {
            std::cout << "[API]  Face " << i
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
                        std::cout << "[API]   Face " << i
                                  << " OK via AFT (tris=" << mesh.tris.size() << ").\n";
                    } else {
                        std::cout << "[API]   Face " << i
                                  << " AFT: intersection check failed.\n";
                    }
                } else {
                    std::cout << "[API]   Face " << i << " AFT: meshing failed.\n";
                }
            }

            if (!face_ok) {
                TiGER::SurfaceMesh dt_out;
                if (surface_mesh_utils::try_dt_remesh(surface, boundary, scaled_fn, dt_out)) {
                    if (surface_mesh_utils::check_face_self_intersection(dt_out)) {
                        mesh = dt_out;
                        face_ok = true;
                        std::cout << "[API]   Face " << i
                                  << " OK via DT+Remesh (tris=" << mesh.tris.size() << ").\n";
                    } else {
                        std::cout << "[API]   Face " << i
                                  << " DT+Remesh: intersection check failed.\n";
                    }
                } else {
                    std::cout << "[API]   Face " << i << " DT+Remesh: meshing failed.\n";
                }
            }

            if (!face_ok) {
                std::cout << "[API]   Face " << i << " ALL algorithms failed.\n";
                save_face_meshes(face_meshes, attempt, output_dir);
                std::cout << "[API] Saved face meshes for diagnostics to " << output_dir << ".\n";
                all_ok = false;
                break;
            }
        }

        if (!all_ok) {
            if (attempt < max_retries) {
                std::cout << "[API] Some faces failed in attempt " << attempt
                          << ", moving to next attempt.\n";
                continue;
            }
            std::cerr << "[API] All attempts exhausted; some faces could not be meshed.\n";
            return false;
        }
        // std::cout << "[API] Face meshes saved for attempt " << attempt << ".\n";

        TiGER::SurfaceMesh merged;
        TiGER::mergeMesh(face_meshes, merged);
        std::cout << "[API] Merged mesh: " << merged.tris.size() << " triangles.\n";

        if (surface_mesh_utils::check_total_intersection(merged)) {
            std::cout << "[API] Total intersection check passed.\n";
            TiGER::writeMesh(output_dir + "/output_surface_mesh.vtk", merged);
            std::cout << "[API] Saved merged surface mesh to " << output_dir << "/output_surface_mesh.vtk\n";
            output_mesh = merged;
            return true;
        }

        std::cout << "[API] Total intersection check failed.\n";
        if (attempt < max_retries) {
            std::cout << "[API] Total intersection check failed in attempt " << attempt
                      << ", moving to next attempt.\n";
        } else {
            std::cerr << "[API] All attempts exhausted; total intersection check failed.\n";
            return false;
        }
    }

    return false;
}

inline bool generate_surface_mesh_api(
    const std::string&                              model_path,
    const TiGER::SizingFunction&                    size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh&                             output_mesh,
    const std::string &                             output_dir = "../output")
{
    TiGER::Geometry geometry;
    TiGER::readModelParameters args;
    TiGER::readGeometry(model_path, geometry, args);
    return generate_surface_mesh_api(geometry, size_fn_in, params, output_mesh, output_dir);
}

} // namespace surface_mesh_api_test_utils