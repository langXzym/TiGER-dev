#ifndef MOLDFLOW_H
#define MOLDFLOW_H

#include <vector>
#include <filesystem>
#include <string>
#include <tiger.h>

namespace TiGER {

    void moldflow(
        const SurfaceMesh& inputSurf,
        const std::vector<int>& source_faces,
        const std::vector<int>& target_faces,
        VolumeMesh& outputVolume
    );

    void moldflow_planeAndCurve(
        const SurfaceMesh& inputSurf,
        const TiGER::Geometry Geo,
        const std::vector<int>& plane_sources,
        const std::vector<int>& plane_targets,
        const std::vector<int>& curve_sources,
        const std::vector<int>& curve_targets,
        VolumeMesh& outputVolume
    );

}
#endif // MOLDFLOW_H