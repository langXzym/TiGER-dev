#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "dsurf_tgrid_bet/discretize_surface_delaunay_parameters.h"
#include <functional>
#include <string>
namespace TiGER {
namespace discretize_surface_delaunay {
/**
 * @brief 三角化一个环
 *
 * @param[in] inLoop 输入的环
 * @param[in] args 输入参数字符串
 * @param[in] func 输入尺寸场
 * @param[out] surfmesh_out 重网格化的面网格
 */
Tiger_API void TMeshSurf_TriangulateLoop(const LineMesh &Loop_in,
                                         const TriangleDealunay &args,
                                         std::function<double(const std::array<double, 3>)> &func,
                                         SurfaceMesh &surfmesh_out);
struct dtPoint2D {
    double x;
    double y;
};
Tiger_API void TriangulateSweep(
    std::vector<std::vector<std::vector<std::vector<dtPoint2D>>>>& input,
    const TriangleDealunay& args,
    std::vector<std::vector<std::vector<std::vector<dtPoint2D>>>>& intersection,
    std::vector<std::vector<std::vector<std::vector<dtPoint2D>>>>& tauRemaining,
    std::vector<std::vector<std::vector<std::vector<dtPoint2D>>>>& sourceRemaining);

} // namespace discretize_surface_delaunay
} // namespace TiGER
