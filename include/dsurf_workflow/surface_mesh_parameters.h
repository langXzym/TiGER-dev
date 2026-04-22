#pragma once

/**
 * @file surface_mesh_parameters.h
 * @brief 表面网格生成工作流参数定义
 */

#include "common/discrete_geometry_struct.h"
#include "common/parameters.h"
#include "sizingfunc.h"
#include "dsurf_tgrid_bet/discretize_surface_STL.h"
#include "dsurf_tgrid_bet/discretize_surface_delaunay_parameters.h"
#include "dsurf_tgrid_bet/tmeshsurf_repair_parameters.h"
#include "tgrid_lobr/tmeshsurf_opt_parameters.h"
#include "psurf_tgrid_aft/discretize_surface_parameters.h"
#include "liwgeom/geometry_interface_parameters.h"
#include <iostream>

namespace TiGER {
/**
 * @brief 面网格生成 API 的控制参数结构
 */
struct SurfaceMeshArgs : public APIPara {
public:

    DEFINE_SETTER(int, max_scale_retries, SurfaceMeshArgs, 3);    ///< 调小尺寸场重试次数，默认 3
    DEFINE_SETTER(double, scale_factor, SurfaceMeshArgs, 0.7);    ///< 每次缩小尺寸场的比例
    DEFINE_SETTER(double, initial_scale, SurfaceMeshArgs, 1.0);   ///< 初始尺寸缩放因子，须 > 0，默认 1.0

    DEFINE_SETTER(TiGER::Geometry, geometry, SurfaceMeshArgs, TiGER::Geometry());
    DEFINE_SETTER(TiGER::SizingFunction, size_fn, SurfaceMeshArgs, TiGER::SizingFunction());

    // 算法开关
    DEFINE_SETTER(bool, use_dt, SurfaceMeshArgs, true);
    DEFINE_SETTER(bool, use_stl, SurfaceMeshArgs, true);
    DEFINE_SETTER(bool, use_stl_only, SurfaceMeshArgs, false); ///< 仅使用 STL 生成面网格，跳过 AFT 和 DT 的循环体
    DEFINE_SETTER(bool, use_dedup, SurfaceMeshArgs, false);
    DEFINE_SETTER(int, dedup_plan, SurfaceMeshArgs, 1);

    // 日志输出流
public:
    SurfaceMeshArgs& setlog(std::ostream* value)
    {
        this->log = value;
        return *this;
    }
    std::ostream* getlog() const { return log; }

    // 子模块参数
    DEFINE_SETTER(TiGER::generateStlParameters,
                  tess_args,
                  SurfaceMeshArgs,
                  TiGER::generateStlParameters());
    DEFINE_SETTER(TiGER::TMeshSurfParameter,
                  repair_args,
                  SurfaceMeshArgs,
                  TiGER::TMeshSurfParameter());
    DEFINE_SETTER(TiGER::TMeshSurfRemeshParameter,
                  remesh_args,
                  SurfaceMeshArgs,
                  TiGER::TMeshSurfRemeshParameter());
    DEFINE_SETTER(TiGER::IsotropicSurfaceParametersTri,
                  iso_args,
                  SurfaceMeshArgs,
                  TiGER::IsotropicSurfaceParametersTri());
    DEFINE_SETTER(TiGER::DtSingleSurfaceParameters,
                  dts_args,
                  SurfaceMeshArgs,
                  TiGER::DtSingleSurfaceParameters());

protected:
    std::ostream* log = &std::cerr;
};

}// namespace TiGER
