#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

Tiger_API void edgeReplacement(const TiGER::SurfaceMesh &surfMesh,
                               const std::vector<TiGER::LineMesh> &lines,
                               TiGER::SurfaceMesh &output);

} // namespace TiGER
