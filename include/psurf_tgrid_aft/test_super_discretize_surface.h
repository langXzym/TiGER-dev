#pragma once

#include "common/alias.h"
#include "common/mesh_data_struct.h"
#include "discretize_surface_parameters.h"
#include "liwgeom/geometry_data_struct.h"
#include "sizing_func/sizing_field_interface.h"
#include <memory>
#include <vector>
namespace TiGER {
    namespace discretize_surface {

        /**
         * @brief 使用 AFT 方法将单一曲面离散化以生成三角形网格
         * @param[in] surface 几何曲面对象，表示需要离散化的目标曲面。`GeometrySurface`为非公开曲面结构
         * @param[in] boundary_segments
         * 曲面边界的线网格，用于定义曲面的边界条件，但在这里线网格的边界条件可以为空
         * @param[in] iso_args 控制离散化的各向同性参数
         * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
         * @param[out] output_mesh 存放离散后的面网格数据
         * @note 该函数使用高级离散化算法（如 AFT
         * 方法），根据输入的表面、边界条件和尺寸控制字段生成高质量的三角形网格
         */
        Tiger_API void PSurf_TGrid(std::shared_ptr<GeometrySurface>& surface,
            const std::vector<LineMesh>& boundary_segments,
            const IsotropicSurfaceParametersTri& aft_args,
            const DtSingleSurfaceParameters& dts_args,
            const SizingFunction& sizefield,
            SurfaceMesh& output_mesh);
    }
}