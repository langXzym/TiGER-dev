#include "common/mesh_data_struct.h"
#include "common/definitions.h"
#include "../ptgrid_alm/boundary_layer_mesh_parameters.h"

namespace TiGER {
namespace Hexagen {

Tiger_API void API_Hexagen_Mesh(const SurfaceMesh &surface_mesh,
                      const HybridParameters &args,
                      SurfaceMesh &outsurface,
                      VolumeMesh &volume_mesh);
Tiger_API void API_HexaTetragen_Mesh(const SurfaceMesh &surface_mesh,
                                     const HybridParameters &args,
                                     SurfaceMesh &outsurface,
                                     VolumeMesh &vmesh);
} // namespace Hexagen
} // namespace TiGER
