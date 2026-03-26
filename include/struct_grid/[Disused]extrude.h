#ifndef EXTRUDE_H
#define EXTRUDE_H

#include "../tools/include/mesh_io.h"
#include "./common/definitions.h"
#include "./common/mesh_data_struct.h"
#include "./extrude_parameters.h"
#include <geom_func.h>
#include <igl/remove_unreferenced.h>
#include <map>
#include <vector>

using namespace std;

namespace TiGER {
namespace extrude {

/**
 * @brief 使用前沿层进法生成多边形网格
 *
 * @param line_mesh 线网格
 * @param args 参数
 * @param surface_mesh 四边形网格
 */
Tiger_API void HexGrid_Extrude2D(const TiGER::LineMesh &line_mesh,
                                 const ExtrudeParameters &args,
                                 SurfaceMesh &surface_mesh);

/**
 * @brief 使用前沿层进法生成棱柱网格
 *
 * @param surface_mesh 三角形、四边形网格
 * @param args
 * @param vol_mesh 棱柱网格
 */
Tiger_API void HexGrid_Extrude3D(const SurfaceMesh &surface_mesh,
                                 const ExtrudeParameters &args,
                                 VolumeMesh &vol_mesh);

} // namespace extrude

} // namespace TiGER

#endif
