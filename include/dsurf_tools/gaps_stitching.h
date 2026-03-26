#pragma once

#include <array>
#include <vector>

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "dsurf_tools/gaps_stitching_parameters.h"

namespace TiGER {
namespace discrete_geometry_tool {

Tiger_API void DSurf_Gap_Stitching(const SurfaceMesh &surf_in,
                                   GapStitchingParameter &args,
                                   SurfaceMesh &surf_out);
                                   
} // namespace discrete_geometry_repair
} // namespace TiGER
