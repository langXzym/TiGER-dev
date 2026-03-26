#pragma once

#include <array>
#include <vector>

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {
namespace discrete_geometry_tool {

Tiger_API void DSurf_Hole_Filling(const SurfaceMesh &surf_in,
                                   SurfaceMesh &surf_out);
                                   
} // namespace discrete_geometry_repair
} // namespace TiGER

