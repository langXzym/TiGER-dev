#define CATCH_CONFIG_MAIN

#include "catch.hpp"

#include "surface_boundary_loop_builder.hpp"

#include "tiger.h"

#include "tools.h"

#include <chrono>
#include <iostream>
#include <string>
#include <vector>

TEST_CASE("surface loop builder basic", "[loop]")
{
    TiGER::LineMesh outer;
    outer.coord = {{{0.0, 0.0, 0.0},
                    {10.0, 0.0, 0.0},
                    {10.0, 10.0, 0.0},
                    {0.0, 10.0, 0.0},
                    {0.0, 0.0, 0.0}}};
    outer.segments = {{{0, 1}, {1, 2}, {2, 3}, {3, 4}}};

    TiGER::LineMesh inner;
    inner.coord = {{{3.0, 3.0, 0.0},
                    {7.0, 3.0, 0.0},
                    {7.0, 7.0, 0.0},
                    {3.0, 7.0, 0.0},
                    {3.0, 3.0, 0.0}}};
    inner.segments = {{{0, 1}, {1, 2}, {2, 3}, {3, 4}}};

    std::vector<TiGER::LineMesh> boundaries = {outer, inner};

    TiGER::loop_builder::SurfaceProjectFunction project = [](const std::array<double, 3> &xyz,
                                                             const double &,
                                                             const std::array<double, 2> &,
                                                             std::array<double, 2> &uv) {
        uv = {xyz[0], xyz[1]};
    };

    auto loops = TiGER::loop_builder::BuildLoopsForSurface(boundaries, project, 1e-10);
    REQUIRE(loops.valid);
    REQUIRE(loops.loops.size() == 2);
    REQUIRE(loops.outer_loop_index >= 0);
    REQUIRE(loops.inner_loop_indices.size() == 1);
    REQUIRE(loops.loops[loops.outer_loop_index].area_uv >
            loops.loops[loops.inner_loop_indices[0]].area_uv);
}

TEST_CASE("tiger 1.5 base", "test_remesh")
{
    TiGER::readModelParameters readmodel_args;
    std::string geo_path = "";
    TiGER::Geometry Geo;

    TiGER::readGeometry(geo_path, Geo, readmodel_args);

    TiGER::CurveParameters cv_args;
    std::vector<TiGER::LineMesh> segements(Geo.curves_.size());
    TiGER::SizingFunction size_field2 = [&](const double &, const double &, const double &) {
        return 1.0;
    };

    for (int i = 0; i < static_cast<int>(Geo.curves_.size()); i++) {
        TiGER::discretize_curve::PCurve_LGrid_Legacy(Geo.curves_[i], size_field2, cv_args, segements[i]);
    }

    std::vector<std::vector<std::shared_ptr<TiGER::GeometrySurface>>> surfaces_(Geo.curves_.size());
    for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); i++) {
        for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); j++) {
            surfaces_[Geo.topo_surf_to_curves_[i][j]].push_back(Geo.surfaces_[i]);
        }
    }

    std::vector<std::vector<TiGER::LineMesh>> sf_boundary;
    TiGER::SurfaceMesh sf_mesh2;
    sf_boundary.resize(Geo.surfaces_.size());
    for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); i++) {
        for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); j++) {
            sf_boundary[i].push_back(segements[Geo.topo_surf_to_curves_[i][j]]);
        }
    }

    TiGER::IsotropicSurfaceParametersTri surface_args;
    std::vector<TiGER::SurfaceMesh> mesh_(Geo.surfaces_.size());

    auto start2 = std::chrono::high_resolution_clock::now();

    std::vector<int> failed_face_id;

    for (int i = 0; i < static_cast<int>(Geo.surfaces_.size()); i++) {
        std::cout << i << "th face \n";
        TiGER::discretize_surface::PSurf_TGrid_AFT(
            Geo.surfaces_[i], sf_boundary[i], surface_args, size_field2, mesh_[i]);
        if (!mesh_[i].tris.size()) {
            std::cout << i << "th face failed\n";
            failed_face_id.push_back(i);
        } else {
            std::cout << "element num:" << mesh_[i].tris.size() << std::endl;
        }
    }
    for (auto &fc_id : failed_face_id) {
        std::cout << fc_id << " ";
    }

    auto end2 = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed2 = end2 - start2;
    std::cout << "Elapsed time: " << elapsed2.count() << "s\n";

    TiGER::mergeMesh(mesh_, sf_mesh2, 1e-6);
    TiGER::writeMesh("test_AFT_Tri_output.vtk", sf_mesh2);
}
