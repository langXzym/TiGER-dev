#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"
#include "psurf_tgrid_aft/discretize_curve_parameters.h"
#include "sizing_func/sizing_field_interface.h"

#include "sizing_func/sizing_field_parameters.h"

#include <memory>
#include <string>

namespace TiGER {
namespace discretize_curve {

/**
 * @brief 根据尺寸场离散曲线
 * @param[in] curve 几何曲线对象，一条首尾相连的几何曲线。`GeometryCurve`为非公开曲线结构
 * @param[in] sizefield 尺寸场，用于控制离散化网格的大小
 * @param[in] args 样条曲线的参数设置
 * @param[out] segments 存储离散化后的网格数据
 * @note 根据尺寸场离散单条几何曲线，主要作用是将曲线 `curve`
 * 离散化为网格，通过尺寸函数控制网格的大小，并将结果返回到 `segments` 结构中
 */
Tiger_API void PCurve_LGrid_Legacy(const std::shared_ptr<TiGER::GeometryCurve> curve,
                                   const SizingFunction &sizefield,
                                   const TiGER::CurveParameters &args,
                                   TiGER::LineMesh &segments);

/**
 * @brief 根据尺寸场离散曲线的部分曲线段
 * @param[in] curve 几何曲线对象，一条首尾相连的几何曲线。`GeometryCurve`为非公开曲线结构
 * @param[in] StartPt 曲线段首端点
 * @param[in] EndPt 曲线段末端点
 * @param[in] sizefield 尺寸场，用于控制离散化网格的大小
 * @param[in] args 样条曲线的参数设置
 * @param[out] segments 存储离散化后的网格数据
 * @note 根据尺寸场离散单条几何曲线的部分曲线段，主要作用是将一段曲线 `curve`
 * 离散化为网格，通过尺寸函数控制网格的大小，并将结果返回到 `segments` 结构中
 */
Tiger_API void PCurve_LGrid_Partial(const std::shared_ptr<TiGER::GeometryCurve> curve,
                                    const std::array<double, 3> StartPt,
                                    const std::array<double, 3> EndPt,
                                    const SizingFunction &sizefield,
                                    const TiGER::CurveParameters &args,
                                    TiGER::LineMesh &segments);

/**
 * @brief 以Dimension方式离散一组曲线
 * @param[in] curves 一组几何曲线对象。`GeometryCurve`为非公开曲线结构
 * @param[in] surfaces 与曲线相关的曲面数据。`GeometrySurface`为非公开曲面结构
 * @param[in] args
 * 样条曲线的参数设置。比较重要的是参数中的`dimension`参数，可以设置在这条曲线上面离散出来多少个点，这些点是均匀分布的
 * @param[out] segements 存储离散化曲线数据的网格结构
 * @note
 * 主要作用是对输入的曲线使用`Dimension`的方式进行离散化处理，生成一组包含`dimensions`个点的线网格结构
 */
Tiger_API void PCurve_LGrid_Dimension(
    const std::vector<std::shared_ptr<TiGER::GeometryCurve>> &curves,
    const std::vector<std::vector<std::shared_ptr<TiGER::GeometrySurface>>> &surfaces,
    const TiGER::CurveParametersDimension &args,
    std::vector<TiGER::LineMesh> &segements);

/**
 * @brief 以Tanh方式离散一组曲线
 * @param[in] curves 一组几何曲线对象。`GeometryCurve`为非公开曲线结构
 * @param[in] args
 * 包含离散化的参数，样条曲线的参数设置。较为重要的曲线参数设置为:`begin_s`、`end_s`以及`dimension`，设置初始的长度以及结束的长度，剩余的长度会根据`dimension`设置的点数计算每个点的间距
 * @param[out] segements 离散化后的曲线网格，包括点坐标、边界条件和参数坐标等信息
 * @note 以 Tanh 方式离散一组曲线，将每条曲线离散化为一系列点，并将离散化的结果存储到 `segements` 中
 */
Tiger_API void PCurve_LGrid_Tanh(const std::vector<std::shared_ptr<GeometryCurve>> &curves,
                                 const TiGER::CurveParametersTanh &args,
                                 std::vector<TiGER::LineMesh> &segements);

/**
 * @brief 以Geometric方式离散一组曲线
 * @param[in] curves 一组待离散化的几何曲线，几何曲线对象。`GeometryCurve`为非公开曲线结构
 * @param[in] args 包含离散化所需的参数（维度、起始/结束值、最大维度等）
 * @param[out] segements 离散化后的曲线网格，包含点坐标、法线、区域信息和参数坐标等
 * @note 对每条曲线进行离散化，以 Geometric 方式离散一组曲线，并将结果存储在 `segements`
 * 中。每条曲线被离散化为一系列点，每个点都存储了坐标、法线、区域和参数坐标等信息
 */
Tiger_API void PCurve_LGrid_Geometric(const std::vector<std::shared_ptr<GeometryCurve>> &curves,
                                      const TiGER::CurveParametersGeometric &args,
                                      std::vector<TiGER::LineMesh> &segements);

/**
 * @brief 以Shape方式离散一组曲线
 * @param[in] curves 一组待离散化的几何曲线，几何曲线对象。`GeometryCurve`为非公开曲线结构
 * @param[in] args 包含离散化所需的参数（维度、起始/结束值、最大维度等）
 * @param[out] segements 离散化后的曲线网格，包含点坐标、法线、区域信息和参数坐标等
 * @note 对每条曲线进行离散化，以 Shape 方式离散一组曲线, 并将结果存储在 `segements`
 * 中。每条曲线被离散化为一系列点，每个点都存储了坐标、法线、区域和参数坐标等信息
 */
Tiger_API void PCurve_LGrid_Shape(const std::vector<TiGER::GeometryCurve> &curves,
                                  const TiGER::CurveParametersGrowth &args,
                                  std::vector<TiGER::LineMesh> &segements);

/**
 * @brief 以Growth方式离散一组曲线
 * @param[in] curves 一组待离散化的几何曲线，几何曲线对象。`GeometryCurve`为非公开曲线结构
 * @param[in] args 包含离散化所需的参数（维度、起始/结束值等）
 * @param[out] segements 离散化后的曲线网格，包含点坐标、法线、区域信息和参数坐标等
 * @note 对每条曲线进行离散化，以 Shape 方式离散一组曲线, 并将结果存储在 `segements`
 * 中。每条曲线被离散化为一系列点，每个点都存储了坐标、法线、区域和参数坐标等信息
 */
Tiger_API void PCurve_LGrid_Growth(const std::shared_ptr<GeometryCurve>& curve,
    const TiGER::CurveParametersGrowth& args,
    TiGER::LineMesh& segements);

/**
 * @brief 以Automatic方式离散一组曲线
 * @param[in] curves 一组待离散化的几何曲线，几何曲线对象。`GeometryCurve`为非公开曲线结构
 * @param[in] args 包含离散化所需的参数（维度、起始/结束值、最大维度等）
 * @param[out] segements 离散化后的曲线网格，包含点坐标、法线、区域信息和参数坐标等
 * @note 对每条曲线进行离散化，以 Automatic 方式离散一组曲线，并将结果存储在 `segements`
 * 中。每条曲线被离散化为一系列点，每个点都存储了坐标、法线、区域和参数坐标等信息
 */
Tiger_API void PCurve_LGrid_Automatic(const std::vector<TiGER::GeometryCurve> &curves,
                                      const TiGER::CurveParametersAutomatic &args,
                                      std::vector<TiGER::LineMesh> &segements);

} // namespace discretize_curve
} // namespace TiGER
