#define CATCH_CONFIG_MAIN


#include "catch.hpp"
#include "surface_mesh_api.hpp"
#include <direct.h>
#include <fstream>
#include <string>
#include <vector>
#define _SILENCE_EXPERIMENTAL_FILESYSTEM_DEPRECATION_WARNING
// 引入 filesystem 需要注意 MSVC 及 C++ 版本的兼容性
#if defined(_MSVC_LANG) && _MSVC_LANG < 201703LL
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#include <filesystem>
namespace fs = std::filesystem;
#endif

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

TEST_CASE("surface mesh smoke suite", "[surface_mesh]")
{
    // D 类：简单几何原始测试集
    // A 类：复杂工业几何
    // B / C / S 类：电路板、母线排、桥梁等
    // demo_samples 模型：气动外形、船体、涡轮机
    std::vector<std::string> model_sub_paths = {
        // --- D 类 ---
        // "/CAD_TestSet/D_plane/D_plane.stp",
        // "/CAD_TestSet/D_sphere_quarter/D_sphere_quarter.stp",
        // "/CAD_TestSet/D_cylinder_half/D_cylinder_half.stp",
        // // --- A 类 ---
        // "/CAD_TestSet/A_chain/chain_cf.stp",
        // "/CAD_TestSet/A_crankcse/crankcse_cf.stp",
        // "/CAD_TestSet/A_f16/f16-retate_add_cf_only.stp",
        // // --- B 类 ---
        // "/CAD_TestSet/B_circuit_board/ge.stp",
        // // --- C 类 ---
        // "/CAD_TestSet/C_Busbar/C_Busbar.stp",
        // // // --- S 类 ---
        // "/CAD_TestSet/S_LondonBridge/tower_box_cf.stp",
        // // --- demo_samples 对应模型 ---
        // "/aerodynamic/A320/A320_Coms_cf.stp",
        // "/aerodynamic/f6/f6_base_cf.stp",
        // "/ship/kcs.step",
        // "/turbo/rotor67_L/rotor67_L.stp",
        // --- 其他测试模型 ---
    };

    // 动态添加 models/forTests 目录下的所有 step 模型
    for (const auto& base_dir : {"../models", "../../models", "models"}) {
        fs::path test_dir(base_dir);
        test_dir /= "forTests";
        if (fs::exists(test_dir) && fs::is_directory(test_dir)) {
            for (const auto& entry : fs::directory_iterator(test_dir)) {
                // 处理 C++14 (experimental::filesystem) 兼容性，它没有 is_regular_file 成员方法
                if (fs::is_regular_file(entry.status())) {
                    std::string ext_str = entry.path().extension().string();
                    std::transform(ext_str.begin(), ext_str.end(), ext_str.begin(), [](unsigned char c){ return std::tolower(c); });
                    if (ext_str == ".step" || ext_str == ".stp") {
                        model_sub_paths.push_back("/forTests/" + entry.path().filename().string());
                    }
                }
            }
            break; // 找到真实存在的目录就跳出
        }
    }

    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 3;
    params.scale_factor      = 0.7;
    params.merge_tol         = 1e-6;

    _mkdir("../log");
    std::ofstream log_ofs("../log/output.log", std::ios::out | std::ios::trunc);

    std::vector<std::string> models_result;
    // while(model_sub_paths.size() > 1){
    //     model_sub_paths.pop_back(); // 限制测试模型数量，避免过长的测试时间
    // }
    std::vector<int> index_list = {2};
    for (int i : index_list) {
        std::string model_sub_path = model_sub_paths[i];
        const std::string model_path = find_first_existing_path({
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
            basename_without_extension(model_path);
        const std::string log_dir = "../log/" + model_name;
        _mkdir("../log");
        _mkdir(log_dir.c_str());
        const std::string output_dir = "../output/" + model_name;
        _mkdir("../output");
        _mkdir(output_dir.c_str());

        const std::string log_path = log_dir + "/output.log";

        TiGER::SurfaceMesh output_mesh;
        std::shared_ptr<std::ostream> log_buf = std::make_shared<std::ofstream>(log_path, std::ios::out | std::ios::trunc);
        if (!static_cast<std::ofstream*>(log_buf.get())->is_open()) {
            WARN("Cannot open log file: " << log_path);
            log_buf = nullptr;
        }

        bool ok = false;

        try {
            ok = surface_mesh_api::generate_surface_mesh_api(
                model_path, nullptr, params, output_mesh, output_dir, log_buf.get());
        } catch (const surface_mesh_api::SurfaceMeshApiException& e) {
            WARN("Exception for " << model_sub_path << ": " << e.what());
        }

        // 使用 CHECK（非 REQUIRE）：失败后继续执行剩余模型
        CHECK(ok);
        if (ok) {
            // CHECK(!output_mesh.tris.empty());
            surface_mesh_api::save_output_mesh(output_mesh, model_name);
            models_result.push_back(model_name + "---success");
        } else {
            models_result.push_back(model_name + "---failed");
        }
            // 记录最终失败模型列表
        if (log_ofs.is_open() && !models_result.empty()) {
            if(models_result.size() == 1){
                log_ofs << "Results:\n";
            }
            log_ofs << "  - " << models_result.back() << std::endl;
        }
    }

}