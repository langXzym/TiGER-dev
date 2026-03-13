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
        // // --- S 类 ---
        "/CAD_TestSet/S_LondonBridge/tower_box_cf.stp",
        // --- demo_samples 对应模型 ---
        "/aerodynamic/A320/A320_Coms_cf.stp",
        "/aerodynamic/f6/f6_base_cf.stp",
        "/ship/kcs.step",
        "/turbo/rotor67_L/rotor67_L.stp",
    };

    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 2;
    params.scale_factor      = 0.7;
    params.merge_tol         = 1e-6;

    std::vector<std::string> failed_models;

    for (const auto& model_sub_path : model_sub_paths) {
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
        _mkdir("../log");
        _mkdir(log_dir.c_str());
        const std::string output_dir = "../output/" + model_name;
        _mkdir("../output");
        _mkdir(output_dir.c_str());

        const std::string log_path = log_dir + "/output.log";

        TiGER::SurfaceMesh output_mesh;

        // 将 cout / cerr 重定向到模型专属日志文件；若文件打开失败则保留控制台输出
        std::ofstream log_ofs(log_path, std::ios::out | std::ios::trunc);
        std::streambuf* saved_cout = nullptr;
        std::streambuf* saved_cerr = nullptr;
        if (log_ofs.is_open()) {
            saved_cout = std::cout.rdbuf(log_ofs.rdbuf());
            saved_cerr = std::cerr.rdbuf(log_ofs.rdbuf());
        } else {
            WARN("Cannot open log file: " << log_path << ", output will remain on console.");
        }

        auto restore_streams = [&]() {
            if (saved_cout) { std::cout.rdbuf(saved_cout); saved_cout = nullptr; }
            if (saved_cerr) { std::cerr.rdbuf(saved_cerr); saved_cerr = nullptr; }
        };

        bool ok = false;
        try {
            ok = surface_mesh_api_test_utils::generate_surface_mesh_api(
                model_path, nullptr, params, output_mesh, output_dir);
        } catch (const std::exception& e) {
            std::cerr << "Exception: " << e.what() << "\n";
            restore_streams();
            WARN("Exception for " << model_sub_path << ": " << e.what());
        } catch (...) {
            std::cerr << "Unknown exception thrown.\n";
            restore_streams();
            WARN("Unknown exception for " << model_sub_path);
        }
        restore_streams();

        // 使用 CHECK（非 REQUIRE）：失败后继续执行剩余模型
        CHECK(ok);
        if (ok) {
            CHECK(!output_mesh.tris.empty());
            surface_mesh_api_test_utils::save_output_mesh(output_mesh, model_name);
        } else {
            failed_models.push_back(model_name);
        }
    }
    // 将输出重定向到log/output.log
    _mkdir("../log");
    std::ofstream log_ofs("../log/output.log", std::ios::out | std::ios::trunc);
    std::streambuf* saved_cerr = std::cerr.rdbuf(log_ofs.rdbuf());
    if (!failed_models.empty()) {
        std::cerr << "\nFailed models:\n";
        for (const auto& name : failed_models)
            std::cerr << "  - " << name << "\n";
    }
    // 恢复输出流
    std::cerr.rdbuf(saved_cerr); saved_cerr = nullptr;
}