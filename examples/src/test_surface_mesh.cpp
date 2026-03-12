#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "surface_mesh_api_test_utils.hpp"

#include <direct.h>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

TEST_CASE("surface mesh smoke suite", "[surface_mesh]")
{
    // D 类：简单几何原始测试集
    // A 类：复杂工业几何
    // B / C / S 类：电路板、母线排、桥梁等
    // demo_samples 模型：气动外形、船体、涡轮机
    const std::vector<std::string> model_sub_paths = {
        // --- D 类 ---
        "/CAD_TestSet/D_plane/D_plane.stp",
        "/CAD_TestSet/D_sphere_quarter/D_sphere_quarter.stp",
        "/CAD_TestSet/D_cylinder_half/D_cylinder_half.stp",
        // --- A 类 ---
        "/CAD_TestSet/A_chain/chain_cf.stp",
        "/CAD_TestSet/A_crankcse/crankcse_cf.stp",
        "/CAD_TestSet/A_f16/f16-retate_add_cf_only.stp",
        // --- B 类 ---
        "/CAD_TestSet/B_circuit_board/ge.stp",
        // --- C 类 ---
        "/CAD_TestSet/C_Busbar/C_Busbar.stp",
        // --- S 类 ---
        "/CAD_TestSet/S_LondonBridge/tower_box_cf.stp",
        // --- demo_samples 对应模型 ---
        "/aerodynamic/A320/A320_Coms_cf.stp",
        "/aerodynamic/f6/f6_base_cf.stp",
        "/ship/kcs.step",
        "/turbo/rotor67_L/rotor67_L.stp",
    };

    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 1;
    params.scale_factor      = 0.7;
    params.merge_tol         = 1e-6;

    std::vector<std::string> failed_models;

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

            // 每个模型使用独立的日志目录，避免多个模型的日志互相覆盖
            const std::string model_name =
                surface_mesh_api_test_utils::basename_without_extension(model_path);
            const std::string log_dir = "../log/" + model_name;

            TiGER::SurfaceMesh output_mesh;
            INFO("Model path: " << model_path);

            bool ok = false;
            try {
                ok = surface_mesh_api_test_utils::generate_surface_mesh_api(
                    model_path, nullptr, params, output_mesh, log_dir);
            } catch (const std::exception& e) {
                // 异常写入该模型的专属日志后继续下一个模型
                WARN("Exception for " << model_sub_path << ": " << e.what());
                _mkdir(log_dir.c_str());
                std::ofstream ofs(log_dir + "/exception.log",
                                  std::ios::out | std::ios::trunc);
                if (ofs)
                    ofs << "Exception: " << e.what() << "\n";
            } catch (...) {
                WARN("Unknown exception for " << model_sub_path);
                _mkdir(log_dir.c_str());
                std::ofstream ofs(log_dir + "/exception.log",
                                  std::ios::out | std::ios::trunc);
                if (ofs)
                    ofs << "Unknown exception thrown.\n";
            }

            // 使用 CHECK（非 REQUIRE）：失败后继续执行剩余模型
            CHECK(ok);
            if (ok) {
                CHECK(!output_mesh.tris.empty());
                surface_mesh_api_test_utils::save_output_mesh(output_mesh, model_name);
            }else{
                failed_models.push_back(model_name);
            }
        }
    }

    if (!failed_models.empty()) {
        for(auto name : failed_models){
            std::cerr << "Failed: " << name << "\n";
        }
    }
}