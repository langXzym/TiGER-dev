#pragma once

#include <array>
#include <vector>

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "dsurf_tools/imprint_parameters.h"

namespace TiGER {
namespace discrete_geometry_tool {

Tiger_API void DSurf_Face_Face_Imprint(const SurfaceMesh &surf_source,
                             const SurfaceMesh &surf_target,
                             const ImprintParameter &args,
                             SurfaceMesh &surf_source_res,
                             SurfaceMesh &surf_target_res);

Tiger_API void DSurf_Line_Face_Imprint(const SurfaceMesh &surf_source,
                                       const std::vector<std::array<int, 2>> &surf_line_source,
                                       const SurfaceMesh &surf_target,
                                       const ImprintParameter &args,
                                       SurfaceMesh &surf_source_res,
                                       SurfaceMesh &surf_target_res);

} // namespace discrete_geometry_repair
} // namespace TiGER
