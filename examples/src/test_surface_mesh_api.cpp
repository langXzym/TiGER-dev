#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "surface_mesh_api.hpp"

#include <chrono>
#include <iostream>
inline auto find_first_existing_path(const std::vector<std::string>& candidates) -> std::string
{
    for (const auto& path : candidates) {
        std::ifstream ifs(path.c_str(), std::ios::in);
        if (ifs.good())
            return path;
    }
    return "";
}

inline std::string basename_without_extension(const std::string& path)
{
    const std::size_t slash_pos = path.find_last_of("/\\");
    const std::string file_name =
        (slash_pos == std::string::npos) ? path : path.substr(slash_pos + 1);
    const std::size_t dot_pos = file_name.find_last_of('.');
    return (dot_pos == std::string::npos) ? file_name : file_name.substr(0, dot_pos);
}
TEST_CASE("surface mesh api", "[surface_mesh_api]")
{
    const std::string model_path = find_first_existing_path({
        "../models/ship/kcs.step",
        "../../models/ship/kcs.step",
        "models/ship/kcs.step"
    });

    if (model_path.empty()) {
        WARN("No geometry file found, skip this case.");
        return;
    }

    // 构建尺寸场（此处给定固定值；传入空函数时 API 内部自动构建自适应尺寸场）
    TiGER::SizingFunction size_fn = nullptr;
    // TiGER::SizingFunction size_fn =
    //     [](const double&, const double&, const double&) { return 1.0; };

    // API 参数
    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 3;    // 失败后最多缩小尺寸场 3 次
    params.scale_factor      = 0.7;  // 每次缩小至 70%
    params.merge_tol         = 1e-6; // 合并容差

    TiGER::SurfaceMesh output_mesh;
    auto t0 = std::chrono::high_resolution_clock::now();

    bool ok = false;
    REQUIRE_NOTHROW(
        ok = surface_mesh_api::generate_surface_mesh_api(
            model_path, size_fn, params, output_mesh, "../output"));

    auto t1 = std::chrono::high_resolution_clock::now();
    const double elapsed =
        std::chrono::duration<double>(t1 - t0).count();

    std::cout << "[API] Total elapsed: " << elapsed << "s\n";

    if (ok) {
        std::cout << "[API] Success! "
                  << output_mesh.tris.size() << " triangles.\n";
        surface_mesh_api::save_output_mesh(output_mesh, "ship_surface_mesh_api");
    } else {
        std::cout << "[API] Failed.\n";
    }

    REQUIRE(ok);
    REQUIRE(output_mesh.tris.size() > 0);
}
