#pragma once

/**
 * @file surface_mesh_parameters.h
 * @brief 表面网格生成工作流参数定义
 */

#include "common/discrete_geometry_struct.h"
#include "sizingfunc.h"
#include "dsurf_tgrid_bet/discretize_surface_STL.h"
#include "dsurf_tgrid_bet/discretize_surface_delaunay_parameters.h"
#include "dsurf_tgrid_bet/tmeshsurf_repair_parameters.h"
#include "tetgrid_dt/discretize_surface_delaunay_parameters.h"
#include "tgrid_lobr/tmeshsurf_opt_parameters.h"
#include <iostream>

namespace TiGER {
namespace dsurf_workflow {

/**
 * @brief 面网格生成 API 的控制参数结构
 */
struct SurfaceMeshArgs {
    int    max_scale_retries = 3;    ///< 调小尺寸场重试次数，默认 3
    double scale_factor      = 0.7;  ///< 每次缩小尺寸场的比例
    double merge_tol         = 1e-6; ///< mergeMesh 时的容差

    TiGER::Geometry geometry;
    TiGER::SizingFunction size_fn;

    // 算法开关
    bool use_dt = false;
    bool use_dedup = false;
    int  dedup_plan = 1;

    // 日志输出流
    std::ostream* log = &std::cerr;

    // 子模块参数
    TiGER::generateStlParameters tess_args;
    TiGER::SurfaceMesh repaired_stl;
    TiGER::TMeshSurfParameter repair_args;
    TiGER::TMeshSurfRemeshParameter remesh_args;
    TiGER::IsotropicSurfaceParametersTri iso_args;
    TiGER::DtSingleSurfaceParameters dts_args;

    SurfaceMeshArgs& setrepair_args(const TiGER::TMeshSurfParameter& value) {
        repair_args = value;
        return *this;
    }

    SurfaceMeshArgs& setremesh_args(const TiGER::TMeshSurfRemeshParameter& value) {
        remesh_args = value;
        return *this;
    }
};

} // namespace dsurf_workflow
} // namespace TiGER
