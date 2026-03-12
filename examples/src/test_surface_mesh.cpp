#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "surface_mesh_api_test_utils.hpp"

#include <iostream>
#include <string>
#include <vector>

TEST_CASE("surface mesh smoke suite", "[surface_mesh]")
{
    const std::vector<std::string> model_sub_paths = {
        "/CAD_TestSet/D_plane/D_plane.stp",
        "/CAD_TestSet/D_sphere_quarter/D_sphere_quarter.stp",
        "/CAD_TestSet/D_cylinder_half/D_cylinder_half.stp"
    };

    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 1;
    params.scale_factor      = 0.7;
    params.merge_tol         = 1e-6;

    for (const auto& model_sub_path : model_sub_paths) {
        DYNAMIC_SECTION(model_sub_path) {
            const std::string model_path = surface_mesh_api_test_utils::find_first_existing_path({
                "../models" + model_sub_path,
                "../../models" + model_sub_path,
                "models" + model_sub_path
            });

            if (model_path.empty()) {
                WARN("Model not found: " << model_sub_path);
                continue;
            }

            TiGER::SurfaceMesh output_mesh;
            INFO("Model path: " << model_path);
            const bool ok = surface_mesh_api_test_utils::generate_surface_mesh_api(
                model_path, nullptr, params, output_mesh);

            REQUIRE(ok);
            REQUIRE(!output_mesh.tris.empty());
        }
    }
}