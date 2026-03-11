#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "endpoint_dedup.hpp"
#include "surface_mesh_utils.hpp"
#include "tiger.h"

#include <array>
#include <chrono>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

auto find_first_existing_path(const std::vector<std::string>& candidates) -> std::string
{
    for (const auto& p : candidates) {
        std::ifstream ifs(p.c_str(), std::ios::in);
        if (ifs.good()) return p;
    }
    return "";
}

static double estimate_model_diag(TiGER::Geometry& Geo)
{
    TiGER::CurveParameters cv_args;
    TiGER::SizingFunction huge_fn =
        [](const double&, const double&, const double&) { return 1e18; };

    std::array<double, 3> lo = { 1e300,  1e300,  1e300};
    std::array<double, 3> hi = {-1e300, -1e300, -1e300};

    for (int i = 0; i < static_cast<int>(Geo.curves_.size()); ++i) {
        TiGER::LineMesh lm_tmp;
        TiGER::discretize_curve::PCurve_LGrid_Legacy(
            Geo.curves_[i], huge_fn, cv_args, lm_tmp);
        for (const auto& pt : lm_tmp.coord) {
            for (int d = 0; d < 3; ++d) {
                lo[d] = std::min(lo[d], pt[d]);
                hi[d] = std::max(hi[d], pt[d]);
            }
        }
    }
    const double dx = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

TEST_CASE("Test surface mesh", "[test0]") 
{
    // 定义模型路径
    std::string model_sub_path = "/CAD_TestSet/D_plane/D_plane.stp";
        const std::string model_path = find_first_existing_path({
        "../models" + model_sub_path,
        "../../models" + model_sub_path,
        "models" + model_sub_path
    });

    // 加载模型
    TiGER::Geometry Geo;
    {
        TiGER::readModelParameters rp;
        TiGER::readGeometry(model_path, Geo, rp);
    }
    TiGER::SizingFunction size_fn = [](const double&, const double&, const double&) {
        return 1.0; // 固定尺寸场，实际使用中可根据需要调整
    };
    const double diag   = estimate_model_diag(Geo);
    const double target = std::max(diag / 100.0, 1e-3);
    std::cout << "[API] Auto sizing: bbox_diag=" << diag
                << "  target_size=" << target << "\n";
    size_fn = [target](const double&, const double&, const double&) {
        return target;
    };
    std::vector<TiGER::LineMesh> segments(Geo.curves_.size());
    TiGER::CurveParameters cv_args;
    for (int i = 0; i < static_cast<int>(Geo.curves_.size()); ++i) {
        surface_mesh_utils::discretize_curve(Geo.curves_[i], size_fn, cv_args, segments[i]);
        std::cout << "-----------------[API] Curve----------------- " << i << " discretized: ";
        std::cout << segments[i].coord.size() << " pts, "
                  << segments[i].segments.size() << " segs.\n";
        for(auto coord : segments[i].coord) {
            std::cout << "    (" << coord[0] << "," << coord[1] << "," << coord[2] << ")\n";
        }
        for(auto seg : segments[i].segments) {
            std::cout << "    segments[" << "(" << segments[i].coord[seg[0]][0] << "," << segments[i].coord[seg[0]][1] << "," << segments[i].coord[seg[0]][2] << ")"
                << " -> " << "(" << segments[i].coord[seg[1]][0] << "," << segments[i].coord[seg[1]][1] << "," << segments[i].coord[seg[1]][2] << ")"
                << "]\n";
        }
    }
}