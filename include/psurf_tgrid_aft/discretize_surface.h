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
Tiger_API void PSurf_TGrid_AFT(std::shared_ptr<GeometrySurface> &surface,
                               const std::vector<LineMesh> &boundary_segments,
                               const IsotropicSurfaceParametersTri &iso_args,
                               const SizingFunction &sizefield,
                               SurfaceMesh &output_mesh);


/**
 * @brief 使用 AFLR 方法将单一曲面离散化以生成三角形网格
 * @param[in] surface 几何曲面对象，表示需要离散化的目标曲面。`GeometrySurface`为非公开曲面结构
 * @param[in] curves 曲线集合，用于定义曲面边界的曲线信息
 * @param[in] aniso_args 控制离散化的各向异性参数
 * @param[in, out] boundary_segments
 * 曲面边界的线网格，用于定义边界条件，这里的边界条件是各向异性网格生成的必要条件，如果没有边界条件，各向异性网格是无法生成的，其中边界条件的设置规则为：如果各向异性表面的一个线网格边界需要设置成WALL边界，那么需要同步设置这里的初始层高，其余类型的边界条件只需要类型，不需要初始层高。并且这个数据结构不仅是函数的输入，同时也是输出，该函数会更新边界条件类型为`TiGER::BoundaryCondition::Match`类型的线网格，对一个面做完各向异性之后需要同步更新这里的线网格
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数使用高级离散化算法（如 AFLR
 * 方法），根据输入的曲面、曲线信息、边界条件和尺寸控制字段生成高质量的三角形网格
 */
Tiger_API void PSurf_TGrid_AFLR(std::shared_ptr<GeometrySurface> &surface,
                                const std::vector<std::shared_ptr<TiGER::GeometryCurve>> &curves,
                                const AnisotropicSurfaceParametersTri &aniso_args,
                                std::vector<LineMesh> &boundary_segments,
                                const SizingFunction &sizefield,
                                SurfaceMesh &output_mesh);

/**
 * @brief 使用 AFLR 方法将单一曲面离散化以生成四边形网格
 * @param[in] surface 几何曲面对象，表示需要离散化的目标曲面。`GeometrySurface`为非公开曲面结构
 * @param[in] boundary_segments 曲面边界的线网格，用于定义边界条件
 * @param[in] bcs 曲面边界条件的集合，用于控制离散化过程
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数使用高级离散化算法（如 AFLR
 * 方法），根据输入的表面、边界条件和尺寸控制字段生成高质量的四边形网格
 */
Tiger_API void PSurf_QGrid_AFLR(const GeometrySurface &surface,
                                const std::vector<LineMesh> &boundary_segments,
                                const std::vector<SurfaceBoundaryCondition> bcs,
                                const SizingFunction &sizefield,
                                SurfaceMesh &output_mesh);

/**
 * @brief 使用 AFT 方法将所有曲面离散化以生成三角形网格
 * @param[in] surfaces 几何曲面的集合，表示需要离散化的目标曲面列表
 * @param[in] boundary_segments 每个曲面对应的轮廓曲线集合，用于定义边界条件
 * @param[in] iso_args 控制离散化的各向同性参数
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数使用高级离散化算法（如 AFT
 * 方法），对多个曲面进行离散化，生成高质量的三角形网格，适用于复杂几何场景中的表面离散化任务
 */
Tiger_API void VSurf_TGrid_AFT(const std::vector<std::shared_ptr<GeometrySurface>> &surfaces,
                               const std::vector<std::vector<LineMesh>> &boundary_segments,
                               const IsotropicSurfaceParametersTri &iso_args,
                               const SizingFunction &sizefield,
                               SurfaceMesh &output_mesh);

/**
 * @brief 离散化单一虚曲面以生成三角形网格
 * @param[in] surfaces 几何曲面的集合，表示需要离散化的目标曲面列表
 * @param[in] curves 几何曲线的集合
 * @param[in] topo_surface_to_curves 每个几何曲面的边界曲线集合
 * @param[in] virtual_trimmed_curve 虚曲面的轮廓曲线
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数对单一虚曲面进行离散化，生成高质量的三角形网格
 */
Tiger_API void VSurf_TGrid_Triangulate(const std::vector<GeometrySurface> &surfaces,
                                       const std::vector<GeometryCurve> &curves,
                                       const std::vector<std::vector<int>> &topo_surface_to_curves,
                                       const std::vector<LineMesh> virtual_trimmed_curve,
                                       const SizingFunction &sizefield,
                                       SurfaceMesh &output_mesh);

/**
 * @brief 离散化单一曲面以生成四边形为主的混合网格​
 * @param[in] surface 几何曲面对象，表示需要离散化的目标曲面
 * @param[in] trimmed_curve 轮廓曲线
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数使用 Paving
 * 算法对单个曲面进行离散化，生成以四边形为主的高质量混合网格，适用于需要规则网格的几何面处理场景
 */
Tiger_API void PSurf_QGrid_Paving(const std::shared_ptr<GeometrySurface> &surface,
                                  const std::vector<LineMesh> &trimmed_curve,
                                  const SizingFunction &sizefield,
                                  SurfaceMesh &output_mesh);

/**
 * @brief 离散化所有曲面以生成四边形为主的混合网格
 * @param[in] surfaces 需要离散化的目标曲面集合
 * @param[in] trimmed_curve 轮廓曲线
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数对所有曲面进行离散化，生成以四边形为主的高质量混合网格
 */
Tiger_API void PSurf_QGrid_Paving(const std::vector<GeometrySurface> &surfaces,
                                  const std::vector<LineMesh> &trimmed_curve,
                                  const SizingFunction &sizefield,
                                  SurfaceMesh &output_mesh);

/**
 * @brief 离散化单一虚曲面以生成四边形为主的混合网格
 * @param[in] surfaces 几何曲面的集合
 * @param[in] curves 几何曲线的集合
 * @param[in] topo_surface_to_curves 每个几何曲面的边界曲线集合
 * @param[in] virtual_trimmed_curve 虚曲面的轮廓曲线
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数对单一虚曲面进行离散化，生成以四边形为主的高质量混合网格
 */
Tiger_API void VSurf_QGrid_Paving(const std::vector<GeometrySurface> &surfaces,
                                  const std::vector<GeometryCurve> &curves,
                                  const std::vector<std::vector<int>> &topo_surface_to_curves,
                                  const std::vector<LineMesh> virtual_trimmed_curve,
                                  const SizingFunction &sizefield,
                                  SurfaceMesh &output_mesh);

/**
 * @brief 离散化单一曲面以生成四边形网格​
 * @param[in] surface 支持的几何曲面，用于生成结构化的四边形网格
 * @param[in] discrete_boundary 离散的边界曲线，非相邻边必须在拓扑上匹配
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note
 * 该函数对单一曲面离散化以生成结构化的四边形网格，确保网格符合边界条件和拓扑一致性，适用于规则的四边形网格生成
 */
Tiger_API void PSurf_QGrid_Submap(const GeometrySurface &surface,
                                  const std::array<LineMesh, 4> &discrete_boundary,
                                  SurfaceMesh &output_mesh);

/**
 * @brief 离散化单一虚曲面以生成结构化四边形网格
 * @param[in] surfaces 几何曲面的集合
 * @param[in] curves 几何曲线的集合
 * @param[in] topo_surface_to_curves 每个几何曲面的边界曲线集合
 * @param[in] discrete_boundary 离散的边界曲线，非相邻边必须在拓扑上匹配
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note 该函数对单一虚曲面离散化，生成结构化的四边形网格
 */
Tiger_API void VSurf_QGrid_Submap(const std::vector<GeometrySurface> &surfaces,
                                  const std::vector<GeometryCurve> &curves,
                                  const std::vector<std::vector<int>> &topo_surface_to_curves,
                                  const std::array<LineMesh, 4> &discrete_boundary,
                                  SurfaceMesh &output_mesh);

/**
 * @brief 根据指定尺寸离散化几何以生成三角形网格
 * @param[in] Geo 几何集合，包含曲线和表面，用于离散化生成三角形网格
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output_mesh 存放离散后的面网格数据
 * @note
 * 该函数对所有输入的几何对象生成基于指定尺寸字段的三角形网格，并将结果存储在输出网格中，适用于整体几何离散化
 */
Tiger_API void PSurf_TGrid_AFT(TiGER::Geometry& Geo,
    const SizingFunction& sizefield,
    IsotropicSurfaceParametersTri &surface_args,
    SurfaceMesh& output_mesh);


/**
 * @brief：使用环二分法对环的集合生成四边形网格
 * @param[in] input 输入的环，包含需要网格化的几何信息
 * @param[in] args 拓扑分解和几何分解的权重参数
 * @param[in] sizefield 尺寸控制字段，用于确定网格的大小和分布
 * @param[out] output 输出的面网格数据
 * @note：该函数使用环二分法对输入的环生成四边形网格，并将结果储存在输出网格中，适用于二维四边形网格创建。
 */
Tiger_API void PSurf_QGrid_RB(const TiGER::SurfaceMesh &input,
                              const TiGER::QGridRingBisectionParameters &args,
                              const SizingFunction &sizefield,
                              TiGER::SurfaceMesh &output);

} // namespace discretize_surface
} // namespace TiGER
