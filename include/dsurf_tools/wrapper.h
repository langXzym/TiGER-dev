#pragma once

#include <array>
#include <vector>

#include "../common/definitions.h"
#include "../common/mesh_data_struct.h"
#include "wrapper_parameters.h"

namespace TiGER {
namespace discrete_geometry_tool {

Tiger_API void Wrapper_tools(const TiGER::SurfaceMesh &surf_in,
								TiGER::WrapperParameters &args,
								TiGER::SurfaceMesh &surf_out,
								std::vector<std::vector<arrayd3>> &points_list);



} // namespace discrete_geometry_tool
} // namespace TiGER
