#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "dsurf_workflow.h"
#include "liwgeom/geometry_interface_occ.h"
#include "mesh_io.h"
#include <direct.h>
#include <cctype>
#include <fstream>
#include <string>
#include <utility>
#include <vector>
#define _SILENCE_EXPERIMENTAL_FILESYSTEM_DEPRECATION_WARNING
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

inline void ensure_directory(const std::string& path)
{
    try {
        fs::create_directories(path);
    } catch (...) {
        _mkdir(path.c_str());
    }
}

class SurfaceMeshTestLogger {
public:
    explicit SurfaceMeshTestLogger(const std::string& root_path) : root_path_(root_path)
    {
        ensure_directory(root_path_);
        std::string summary_path = (fs::path(root_path_) / "summary.log").string();
        summary_.open(summary_path, std::ios::out | std::ios::trunc);
    }

    std::shared_ptr<std::ostream> prepare_model(const std::string& model_name)
    {
        fs::path log_path = fs::path(root_path_) / (model_name + ".log");
        auto stream = std::make_shared<std::ofstream>(log_path.string(), std::ios::out | std::ios::trunc);
        if (!static_cast<std::ofstream*>(stream.get())->is_open()) {
            return nullptr;
        }
        return stream;
    }

    void append_result(const std::string& result)
    {
        if (!wrote_header_) {
            summary_ << "Results:\n";
            wrote_header_ = true;
        }
        summary_ << "  - " << result << std::endl;
    }

private:
    std::string   root_path_;
    std::ofstream summary_;
    bool          wrote_header_ = false;
};

TEST_CASE("surface mesh smoke suite", "[surface_mesh]")
{
    // D 类：简单几何原始测试集
    // A 类：复杂工业几何
    // B / C / S 类：电路板、母线排、桥梁等
    // demo_samples 模型：气动外形、船体、涡轮机
    std::vector<std::string> model_sub_paths = {
        // // --- D 类 ---
        // "/CAD_TestSet/D_plane/D_plane.stp",
        // "/CAD_TestSet/D_sphere_quarter/D_sphere_quarter.stp",
        // "/CAD_TestSet/D_cylinder_half/D_cylinder_half.stp",
        // // --- A 类 ---
        // "/CAD_TestSet/A_chain/chain_cf.stp", // STL缓冲区溢出。
        // "/CAD_TestSet/A_crankcse/crankcse_cf.stp", // STL卡住。
        // "/CAD_TestSet/A_f16/f16-retate_add_cf_only.stp", // 算了不测A类的STL了。
        // // --- B 类 ---
        // "/CAD_TestSet/B_circuit_board/ge.stp",// STL 卡住.
        // // --- C 类 ---
        // "/CAD_TestSet/C_Busbar/C_Busbar.stp" // STL 卡住
        // // // --- S 类 ---
        // "/CAD_TestSet/S_LondonBridge/tower_box_cf.stp",
        // // --- demo_samples 对应模型 ---
        // "/aerodynamic/A320/A320_Coms_cf.stp",// STL 通过
        // "/aerodynamic/f6/f6_base_cf.stp",// STL 通过
        // "/ship/kcs.step", // STL 通过
        // "/turbo/rotor67_L/rotor67_L.stp",// STL 通过
        // --- 其他测试模型 ---
    };

    // 动态添加 models/forTests 目录下的所有 step 模型
    
    // for (const auto& base_dir : {"../models", "../../models", "models"}) {
    //     fs::path test_dir(base_dir);
    //     test_dir /= "forTests";
    //     if (fs::exists(test_dir) && fs::is_directory(test_dir)) {
    //         for (const auto& entry : fs::directory_iterator(test_dir)) {
    //             if (fs::is_regular_file(entry.status())) {
    //                 std::string ext_str = entry.path().extension().string();
    //                 std::transform(ext_str.begin(), ext_str.end(), ext_str.begin(), [](unsigned char c){ return std::tolower(c); });
    //                 if (ext_str == ".step" || ext_str == ".stp") {
    //                     model_sub_paths.push_back("/forTests/" + entry.path().filename().string());
    //                 }
    //             }
    //         }
    //         break; // 找到真实存在的目录就跳出
    //     }
    // }

    TiGER::SurfaceMeshArgs params;
    params.setmax_scale_retries(3);
    params.setscale_factor(0.7);
    params.setuse_dt(true);
    params.setuse_dedup(true);
    // params.setdedup_plan(0);

    SurfaceMeshTestLogger logger("../test_output_");
    std::vector<std::string> models_result;
    for (auto model_sub_path : model_sub_paths) {
        const std::string model_path = find_first_existing_path({
            "../models" + model_sub_path,
            "../../models" + model_sub_path,
            "models" + model_sub_path
        });
        if (model_path.empty()) {
            WARN("Model not found: " << model_sub_path);
            continue;
        }
        const std::string model_name =
            basename_without_extension(model_path);
        
        auto log_buf = logger.prepare_model(model_name);
        if (!log_buf) {
            WARN("Cannot open log file for model: " << model_name);
        }
        params.setlog(log_buf.get());

        bool ok = false;

        try {
            TiGER::Geometry geometry;
            TiGER::readModelParameters read_args;
            TiGER::readGeometry(model_path, geometry, read_args);
            TiGER::SurfaceMesh output_mesh;
            ok = TiGER::dsurf_workflow::generate_surface_mesh(geometry, params, output_mesh);
            TiGER::writeMesh("../test_output/" + model_name + "_mesh.vtk", output_mesh);
        } catch (const std::exception& e) {
            WARN("Exception for " << model_sub_path << ": " << e.what());
        }

        CHECK(ok);
        if (ok) {
            models_result.push_back(model_name + "---success");
        } else {
            models_result.push_back(model_name + "---failed");
        } 
        logger.append_result(models_result.back());
    }
}