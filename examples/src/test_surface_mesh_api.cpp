#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "surface_mesh_api.hpp"

#include <fstream>
#include <string>
#include <vector>

namespace {

std::string find_first_existing_path(const std::vector<std::string>& candidates)
{
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        std::ifstream ifs(candidates[i].c_str(), std::ios::in);
        if (ifs.good()) {
            return candidates[i];
        }
    }
    return "";
}

} // namespace

TEST_CASE("surface mesh api end-to-end", "[surface_api][ship]")
{
    const std::string geo_path = find_first_existing_path({
        "../models/ship/kcs.step",
        "../../models/ship/kcs.step",
        "models/ship/kcs.step"});

    if (geo_path.empty()) {
        WARN("No geometry file found, skip this case.");
        return;
    }

    mesh_api::SurfaceMeshAPIParameters params;
    params.read_params.setheal(39);
    params.max_algo_attempts = 3;
    params.max_size_retries = 2;
    params.size_shrink_factor = 0.7;
    params.intersect_eps = 1e-9;
    params.verbose = true;

    TiGER::SizingFunction size_fn = [](const double&, const double&, const double&) {
        return 8.0;
    };

    TiGER::SurfaceMesh mesh = mesh_api::generateSurfaceMesh(geo_path, size_fn, params);

    REQUIRE(mesh.coords.size() > 0);
    REQUIRE(mesh.tris.size() > 0);
}
