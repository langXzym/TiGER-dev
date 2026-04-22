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
            (*log_buf) << "[API] Error: no surfaces found in initialized geometry." << std::endl;
            fail("no surfaces found in initialized geometry");
        }

        (*log_buf)  << "[API] Model loaded: "
                 << geometry.curves_.size() << " curves, "
                 << geometry.surfaces_.size() << " surfaces." << std::endl;

        TiGER::SizingManager sizing_manager;
        TiGER::SizingFunction size_fn = sm_args.getsize_fn();
        if (!size_fn) {
            (*log_buf) << "[API] Generating sizing function from STL bbox..." << std::endl;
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

        const int max_retries = sm_args.getmax_scale_retries();

        if (!sm_args.getuse_stl_only()) {
            const int num_faces  = static_cast<int>(geometry.surfaces_.size());
            const int num_curves = static_cast<int>(geometry.curves_.size());

            // 每条曲线独立的尺寸缩放因子
            std::vector<double> curve_scales(num_curves, sm_args.getinitial_scale());

            // 每个面的有效 scale（= 其边界线 scale 的最小值），增量维护
            std::vector<double> face_scales(num_faces, sm_args.getinitial_scale());

            // 标记哪些面需要（重新）生成网格，初始全部需要
            std::vector<bool> needs_mesh(num_faces, true);

            // 持久存储：曲线离散结果 & 面网格
            std::vector<TiGER::LineMesh> segments(num_curves);
            std::vector<TiGER::SurfaceMesh> face_meshes(num_faces);
            TiGER::CurveParameters curve_args;

            // 每条曲线上一轮的缩放值（初始 0 强制首轮全部离散）
            std::vector<double> prev_curve_scales(num_curves, 0.0);

            for (int attempt = 0; attempt <= max_retries; ++attempt) {
                (*log_buf) << "\n============================================================" << std::endl;
                (*log_buf) << "[API] Attempt " << attempt << " / " << max_retries << std::endl;
                (*log_buf) << "============================================================" << std::endl;

                // ---- 1. 仅重新离散 scale 发生变化的曲线 ----
                std::vector<bool> curve_changed(num_curves, false);
                for (int c = 0; c < num_curves; ++c) {
                    if (curve_scales[c] != prev_curve_scales[c]) {
                        curve_changed[c] = true;
                        prev_curve_scales[c] = curve_scales[c];
                        const double cs = curve_scales[c];
                        TiGER::SizingFunction curve_fn =
                            [&size_fn, cs](const double& x, const double& y, const double& z) {
                                return size_fn(x, y, z) * cs;
                            };
                        TiGER::discretize_curve::PCurve_LGrid_Legacy(
                            geometry.curves_[c], curve_fn, curve_args, segments[c]);
                    }
                }

                // 曲线离散结果变了 → 使用该曲线的面必须重新生成网格，并更新面的 scale
                for (int c = 0; c < num_curves; ++c) {
                    if (!curve_changed[c]) continue;
                    if (c < static_cast<int>(geometry.topo_curve_to_surfs_.size())) {
                        for (int f : geometry.topo_curve_to_surfs_[c]) {
                            needs_mesh[f] = true;
                            face_scales[f] = std::min(face_scales[f], curve_scales[c]);
                        }
                    }
                }

                // ---- 2. 去重（仅在有曲线变化时执行） ----
                bool any_curve_changed = false;
                for (int c = 0; c < num_curves; ++c) {
                    if (curve_changed[c]) { any_curve_changed = true; break; }
                }
                if (sm_args.getuse_dedup() && any_curve_changed) {
                    auto dedup_res = sm_args.getdedup_plan() == 1 ?
                        endpoint_dedup::dedupe_endpoints_plan_A(segments, geometry, attempt, &(*log_buf)) :
                        endpoint_dedup::dedupe_endpoints_plan_B(segments, geometry, attempt, &(*log_buf));
                    if (!dedup_res.check_ok) {
                        (*log_buf) << "[API] ------ Endpoint deduplication failed in attempt ------ " << attempt << "." << std::endl;
                        // fail("Endpoint-deduplication or Loop-check failed");
                    }
                }

                // ---- 3. 构建面边界 ----
                std::vector<std::vector<TiGER::LineMesh>> surface_boundaries(num_faces);
                for (int i = 0; i < static_cast<int>(geometry.topo_surf_to_curves_.size()); ++i) {
                    for (int curve_idx : geometry.topo_surf_to_curves_[i])
                        surface_boundaries[i].push_back(segments[curve_idx]);
                }

                // ---- 4. 仅对 needs_mesh 的面生成网格 ----
                std::vector<int> failed_faces;
                for (int i = 0; i < num_faces; ++i) {
                    if (!needs_mesh[i]) continue;

                    (*log_buf) << "[API]  Face " << i
                            << " (scale=" << face_scales[i]
                            << ", curves=" << surface_boundaries[i].size() << ") ..." << std::endl;

                    auto&       surface  = geometry.surfaces_[i];
                    const auto& boundary = surface_boundaries[i];
                    TiGER::SurfaceMesh& mesh = face_meshes[i];

                    const double fs = face_scales[i];
                    TiGER::SizingFunction face_fn =
                        [&size_fn, fs](const double& x, const double& y, const double& z) {
                            return size_fn(x, y, z) * fs;
                        };

                    bool face_ok = false;

                    if (!face_ok) {
                        TiGER::SurfaceMesh aft_out;
                        if (!utils::try_aft(surface, boundary, face_fn, sm_args.getiso_args(), aft_out)) {
                            (*log_buf) << "[API]   Face " << i << " AFT: meshing failed." << std::endl;
                        } else {
                            (*log_buf) << "[API]   Face " << i << " AFT: meshing succeeded with "
                                    << aft_out.tris.size() << " triangles." << std::endl;
                            face_ok = true;
                            mesh = aft_out;
                        }
                    }

                    if (!face_ok && sm_args.getuse_dt()) {
                        TiGER::SurfaceMesh dt_out;
                        if (!utils::try_dt_remesh(surface, boundary, face_fn, sm_args.getdts_args(), dt_out)) {
                            (*log_buf) << "[API]   Face " << i << " DT+Remesh: meshing failed." << std::endl;
                        } else {
                            (*log_buf) << "[API]   Face " << i << " DT+Remesh: meshing succeeded with "
                                    << dt_out.tris.size() << " triangles." << std::endl;
                            face_ok = true;
                            mesh = dt_out;
                        }
                    }

                    if (face_ok) {
                        needs_mesh[i] = false;
                    } else {
                        (*log_buf) << "[API]   Face " << i << " failed." << std::endl;
                        failed_faces.push_back(i);
                    }
                }

                // ---- 5. 结果判定 ----
                if (failed_faces.empty()) {
                    TiGER::SurfaceMesh merged;
                    TiGER::mergeMesh(face_meshes, merged);
                    (*log_buf) << "[API] Merged mesh: " << merged.tris.size() << " triangles." << std::endl;
                    if (utils::check_total_intersection(merged)) {
                        (*log_buf) << "[API] Total intersection check passed." << std::endl;
                        output_mesh = merged;
                        return true;
                    }
                    output_mesh = merged; // 无论如何都要返回一个mesh，即使它有相交
                    (*log_buf) << "[API] Total intersection check failed." << std::endl;
                } else {
                    (*log_buf) << "[API] " << failed_faces.size() << " face(s) failed." << std::endl;
                }

                // ---- 6. 为下一轮准备：加密失败面的边界线（每条线仅加密一次） ----
                if (attempt < max_retries) {
                    // 标记本轮已加密的曲线，防止同一条线被多个失败面重复加密
                    std::vector<bool> curve_refined(num_curves, false);

                    if (!failed_faces.empty()) {
                        for (int f : failed_faces) {
                            if (f < static_cast<int>(geometry.topo_surf_to_curves_.size())) {
                                for (int c : geometry.topo_surf_to_curves_[f]) {
                                    if (!curve_refined[c]) {
                                        curve_scales[c] *= sm_args.getscale_factor();
                                        curve_refined[c] = true;
                                    }
                                }
                            }
                        }
                    } else {
                        // 所有面都成功但相交检测失败 → 全局加密
                        for (int c = 0; c < num_curves; ++c)
                            curve_scales[c] *= sm_args.getscale_factor();
                    }
                }
            }

            (*log_buf) << "[API] Failed to generate mesh after " << max_retries << " attempts." << std::endl;
            if (!sm_args.getuse_stl()) {
                (*log_buf) << "[API] STL fallback disabled by use_stl=false." << std::endl;
                fail("all attempts exhausted; STL fallback disabled by use_stl=false");
            }
        } else {
            (*log_buf) << "[API] use_stl_only=true: skipping AFT/DT, using STL directly." << std::endl;
        }
        (*log_buf) << "[API] Starting fallback: STL (tessellateGeometry) + Remesh with rescaling." << std::endl;
        double current_scale = sm_args.getinitial_scale();
        for(int attempt = 0; attempt <= max_retries; ++attempt){
            if (attempt > 0) {
                current_scale *= sm_args.getscale_factor();
            }

            (*log_buf) << "\n============================================================" << std::endl;
            (*log_buf) << "[API] Starting |STL + Remesh| attempt " << attempt
                     << " / " << max_retries
                     << " | scale=" << current_scale << std::endl;
            (*log_buf) << "============================================================" << std::endl;

            const double scale = current_scale;
            TiGER::SizingFunction scaled_fn =
                [&size_fn, scale](const double& x, const double& y, const double& z) {
                    return size_fn(x, y, z) * scale;
                };
            TiGER::SurfaceMesh stl_mesh;
            TiGER::generateStlParameters tess_args = sm_args.gettess_args();
            TiGER::tessellateGeometry(geometry, stl_mesh, tess_args);
            
            (*log_buf) << "[API] Calling TGrid_Repair to fix STL mesh..." << std::endl;
            auto repair_args = sm_args.getrepair_args();
            TiGER::SurfaceMesh repaired_stl;
            try {
                TiGER::discrete_geometry_repair::TGrid_Repair(stl_mesh, repair_args, repaired_stl);
                if (!repaired_stl.tris.empty()) {
                    stl_mesh = repaired_stl;
                    (*log_buf) << "[API] TGrid_Repair succeeded." << std::endl;
                }
            } catch (...) {
                (*log_buf) << "[API] Exception in TGrid_Repair caught. Proceeding with original STL mesh." << std::endl;
            }

            auto remesh_args = sm_args.getremesh_args();
            remesh_args.settremesh_b_extern_sizefield(true);
            remesh_args.size_function = scaled_fn; 
            TiGER::SurfaceMesh remeshed_stl;
            try {
                TiGER::discretize_surface_remesh::TGrid_Opt(stl_mesh, remesh_args, remeshed_stl);
            } catch (...) {
                (*log_buf) << "[API] Exception in fallback TGrid_Opt caught." << std::endl;
            }
            
            if (remeshed_stl.tris.empty()) {
                (*log_buf) << "[API] Remesh failed completely." << std::endl;
                if (attempt < max_retries) {
                    (*log_buf) << "[API] Moving to next attempt." << std::endl;
                    continue;
                } else {
                    fail("all attempts exhausted; could not generate valid mesh");
                }
            }
            (*log_buf) << "[API] Remesh succeeded for attempt " << attempt << "." << std::endl;


            if (utils::check_total_intersection(remeshed_stl)) {
                (*log_buf) << "[API] Intersection check passed." << std::endl;
                output_mesh = remeshed_stl;
                return true;
            } else {
                (*log_buf) << "[API] Intersection check failed." << std::endl;
                if (attempt < max_retries) {
                    (*log_buf) << "[API] Moving to next attempt." << std::endl;
                    continue;
                } else {
                    (*log_buf) << "[API] All attempts exhausted; fallback intersection check failed." << std::endl;
                    fail("all attempts exhausted; fallback intersection check failed");
                }
            }
        }

        (*log_buf) << "[API] Unexpected termination: retry loop exited without success." << std::endl;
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
