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
        // --- demo_samples 对应模型 ---
        // "/aerodynamic/A320/A320_Coms_cf.stp",// pass, STL pass
        // "/aerodynamic/f6/f6_base_cf.stp",// pass,STL pass
        // "/ship/kcs.step", // pass, STL pass
        // "/turbo/rotor67_L/rotor67_L.stp",// pass, STL pass
        // --- D 类 ---
        // "/CAD_TestSet/D_plane/D_plane.stp",// pass
        // "/CAD_TestSet/D_sphere_quarter/D_sphere_quarter.stp", // pass
        // "/CAD_TestSet/D_cylinder_half/D_cylinder_half.stp", // pass
        // "/CAD_TestSet/D_freesurface/D_freesurface.stp", // pass
        // --- C 类 ---
        // "/CAD_TestSet/C_circuit_board/Shell_Fusion.stp", // can't pass(total intersection fail), STL pass
        // "/CAD_TestSet/C_Busbar/C_Busbar.stp", // can't pass(total intersection fail), STL hangs
        // --- B 类 ---
        // "/CAD_TestSet/B_circuit_board/ge.stp",// can't pass(total intersection fail), STL hangs.
        // --- A 类 ---
        // "/CAD_TestSet/A_sg/sg_cf.stp",// can't pass(total intersection fail), STL hangs
        // "/CAD_TestSet/A_chain/chain_cf.stp", //  can't pass(total intersection fail), STL 缓冲区溢出.
        // "/CAD_TestSet/A_crankcse/crankcse_cf.stp", // can't pass(surface generate fail with 4 tries), STL hangs.
        // "/CAD_TestSet/A_f16/f16-retate_add_cf_only.stp", // can't pass(total intersection fail), STL hangs.
        // "/CAD_TestSet/A_circuit_board/amplify_comsol.stp",// can't pass(total intersection fail), STL hangs.
        // "/CAD_TestSet/A_engine/blades_cf.stp",// can't pass(total intersection fail), STL pass.
        // // --- S 类 ---
        // "/CAD_TestSet/S_circuit_board/heat13freecad0310.stp",
        // can't pass(many surfaces generate fail), STL hang.
        // "/CAD_TestSet/S_LondonBridge/tower_box_cf.stp",
        // can't pass(total intersection fail), STL hang.
        // ---forTests---
        // "/forTests/00562409_9689053c77353cb417c60825_step_000(1).step",
        // DT Remesh hangs，AFT only can't pass(total intersection fail when 4th try,face generating fails when other tries), STL pass.
        // "/forTests/00565573_2e90836174c746ebaa10ab0c_step_000(1).step",
        // can't pass(face generating fails), STL pass.
        // "/forTests/00565585_91727d421eecdaede101a34c_step_011.step",
        // pass in one try with DT fallback.
        // "/forTests/00566866_58b3799b76efa10fe62cd92e_step_091.step",
        // pass in one try with DT fallback.
        // "/forTests/00568043_1de250c6f04bce71cc633475_step_002(1).step",
        // pass in second try.
        // "/forTests/00569816_58b4bbec8115250f775a5752_step_063(1).step"
        // pass in one try with DT fallback.

        /*
        一些发现或结论。
        forTests目录下的模型均为常规工程中无法通过的模型，在本API下得以通过的原因，1.STL保底（通过2个）。2.DT fallback的策略（通过3个）。3.尺寸加密的策略（通过1个）
        "/forTests/00568043_1de250c6f04bce71cc633475_step_002(1).step"是一个有代表性的模型。
        第一次尝试total intersection fail, 通过尺寸加密1次后通过, 证明了尺寸加密对几何面相交问题的的有效性。
        同时，加密并非绝对有利，测试发现有时加密反而导致AFT生成面失败。
        // "/forTests/00562409_9689053c77353cb417c60825_step_000(1).step",出现了DT Remesh hang的情况，结合STL ReMesh hang频发的情况，说明Remesh大概存在问题。
        CAD_TestSet目录下的模型则证明了该接口面对复杂模型的有限性。
        C类以上模型基本不能通过几个，问题集中为total intersection fail，尚不知如何改进。
        同时，STL保底只能通过少数模型（"/CAD_TestSet/A_engine/blades_cf.stp"，"/CAD_TestSet/C_circuit_board/Shell_Fusion.stp"），大量hang。
        "/CAD_TestSet/A_chain/chain_cf.stp"出现了STL缓冲区溢出的情况，说明STL生成可能存在内存泄漏或过度内存占用的问题。
        */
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
    params.setmax_scale_retries(2);
    params.setscale_factor(0.7);
    params.setuse_dt(true);
    params.setuse_dedup(true);
    // params.setuse_stl(false);
    // params.setinitial_scale(std::pow(0.7, 3));
    // params.setuse_stl_only(true);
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