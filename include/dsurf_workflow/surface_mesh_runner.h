#pragma once

/**
 * @file surface_mesh_runner.h
 * @brief 表面网格生成工作流执行器
 */

#include "dsurf_workflow/surface_mesh_parameters.h"
#include "dsurf_workflow/endpoint_dedup.h"
#include "dsurf_workflow/endpoint_loop_detect.h"
#include "dsurf_workflow/utils.h"

#include "dsurf_tgrid_bet/tmeshsurf_repair.h"
#include "tiger.h"

#include <omp.h>
#include <vector>
#include <string>
#include <stdexcept>
#include <iostream>
#include <limits>
#include <algorithm>
#include <utility>

namespace TiGER {
namespace dsurf_workflow {

class SurfaceMeshRunner {
public:
    explicit SurfaceMeshRunner(SurfaceMeshArgs &args)
        : sm_args(args), log_buf(args.getlog())
    {}

    bool generate(TiGER::Geometry& geometry, TiGER::SurfaceMesh& output_mesh)
    {
        if (geometry.surfaces_.empty()) {
            (*log_buf) << "[API] Error: no surfaces found in initialized geometry.\n";
            fail("no surfaces found in initialized geometry");
        }

        (*log_buf)  << "[API] Model loaded: "
                 << geometry.curves_.size() << " curves, "
                 << geometry.surfaces_.size() << " surfaces.\n";

        TiGER::SizingManager sizing_manager;
        TiGER::SizingFunction size_fn = sm_args.getsize_fn();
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
        const int max_retries = sm_args.getmax_scale_retries();

        for (int attempt = 0; attempt <= max_retries; ++attempt) {
            if (attempt > 0) {
                current_scale *= sm_args.getscale_factor();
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
                TiGER::discretize_curve::PCurve_LGrid_Legacy(
                    geometry.curves_[i], scaled_fn, curve_args, segments[i]);
            }
            
            if(sm_args.getuse_dedup()){
                auto dedup_res = sm_args.getdedup_plan() == 1 ? 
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
                    if (!utils::try_aft(surface, boundary, scaled_fn, sm_args.getiso_args(), aft_out)) {
                        (*log_buf) << "[API]   Face " << i << " AFT: meshing failed.\n";   
                    }else{
                        face_ok = true;
                        mesh = aft_out;
                    }
                }

                if (!face_ok && sm_args.getuse_dt()) {
                    TiGER::SurfaceMesh dt_out;
                    if (!utils::try_dt_remesh(surface, boundary, scaled_fn, sm_args.getdts_args(), dt_out)) {
                        (*log_buf) << "[API]   Face " << i << " DT+Remesh: meshing failed.\n";
                    }else{
                        face_ok = true;
                        mesh = dt_out;
                    }
                 }

                if (!face_ok) {
                    (*log_buf) << "[API]   Face " << i << " failed.\n";
                    all_ok = false;
                    break;
                }
            }
            if (all_ok) {
                TiGER::SurfaceMesh merged;
                TiGER::mergeMesh(face_meshes, merged);
                (*log_buf) << "[API] Merged mesh: " << merged.tris.size() << " triangles.\n";

                if (utils::check_total_intersection(merged)) {
                    (*log_buf) << "[API] Total intersection check passed.\n";
                    output_mesh = merged;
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
                current_scale *= sm_args.getscale_factor();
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
            TiGER::generateStlParameters tess_args = sm_args.gettess_args();
            TiGER::tessellateGeometry(geometry, stl_mesh, tess_args);
            
            (*log_buf) << "[API] Calling TGrid_Repair to fix STL mesh...\n";
            auto repair_args = sm_args.getrepair_args();
            TiGER::SurfaceMesh repaired_stl;
            try {
                TiGER::discrete_geometry_repair::TGrid_Repair(stl_mesh, repair_args, repaired_stl);
                if (!repaired_stl.tris.empty()) {
                    stl_mesh = repaired_stl;
                    (*log_buf) << "[API] TGrid_Repair succeeded.\n";
                }
            } catch (...) {
                (*log_buf) << "[API] Exception in TGrid_Repair caught. Proceeding with original STL mesh.\n";
            }

            auto remesh_args = sm_args.getremesh_args();
            remesh_args.settremesh_b_extern_sizefield(true);
            remesh_args.size_function = scaled_fn; 
            TiGER::SurfaceMesh remeshed_stl;
            try {
                TiGER::discretize_surface_remesh::TGrid_Opt(stl_mesh, remesh_args, remeshed_stl);
            } catch (...) {
                (*log_buf) << "[API] Exception in fallback TGrid_Opt caught.\n";
            }
            
            if (remeshed_stl.tris.empty()) {
                (*log_buf) << "[API] Remesh failed completely.\n";
                if (attempt < max_retries) {
                    (*log_buf) << "[API] Moving to next attempt.\n";
                    continue;
                } else {
                    fail("all attempts exhausted; could not generate valid mesh");
                }
            }
            (*log_buf) << "[API] Remesh succeeded for attempt " << attempt << ".\n";


            if (utils::check_total_intersection(remeshed_stl)) {
                (*log_buf) << "[API] Intersection check passed.\n";
                output_mesh = remeshed_stl;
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

private:
    SurfaceMeshArgs& sm_args;
    std::ostream* log_buf;

    [[noreturn]] void fail(const std::string& reason)
    {
        throw std::runtime_error(reason);
    }
};

inline bool generate_surface_mesh(
    TiGER::Geometry& geometry,
    SurfaceMeshArgs& sm_args,
    TiGER::SurfaceMesh& output_mesh)
{
    SurfaceMeshRunner runner(sm_args);
    return runner.generate(geometry, output_mesh);
}


} // namespace dsurf_workflow
} // namespace TiGER
