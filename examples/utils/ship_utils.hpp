#pragma once

#include "CLI11.hpp"
#include "catch.hpp"
#include "load_yaml.hpp"

#include "tiger.h"

#include "tools.h"

#include <chrono>
#include <cmath>
#include <fstream>
#include <igl/readSTL.h>
#include <iostream>
#include <memory>
#include <queue>
#include <string>
#include <unordered_set>

#ifdef _WIN32
#include <windows.h>
#define PATH_SEP '\\'
#else
#include <limits.h>
#include <unistd.h>
#define PATH_SEP '/'
#endif

#define ENABLE_VTK_OUTPUT 1

static double waterface; 

void find_hanging_face(TiGER::SurfaceMesh &SurfaceMesh)
{
    std::unordered_map<std::pair<int, int>, std::unordered_set<int>, pair_hash> edge_elements;
    for (int i = 0; i < SurfaceMesh.tris.size(); i++) {
        std::array<int, 3> id = SurfaceMesh.tris[i];
        for (int j = 0; j < 3; j++) {
            edge_elements[makePairInOrder(id[j], id[(j + 1) % 3])].insert(i);
        }
    }
    std::vector<bool> isdeleted(SurfaceMesh.tris.size(), false);
    SurfaceMesh.regions.assign(SurfaceMesh.tris.size(), 0);
    for (int i = 0; i < SurfaceMesh.tris.size(); i++) {
        std::vector<std::pair<int, int>> edges;
        for (int j = 0; j < 3; j++) {
            edges.emplace_back(
                makePairInOrder(SurfaceMesh.tris[i][j], SurfaceMesh.tris[i][(j + 1) % 3]));
        }
        for (int j = 0; j < 3; j++) {
            if (edge_elements[edges[j]].size() == 1) {
                SurfaceMesh.regions[i] = 1;
                break;
            }
        }
    }
}

void find_wrong_edge(TiGER::SurfaceMesh &SurfaceMesh)
{
    std::unordered_map<std::pair<int, int>, std::unordered_set<int>, pair_hash> edge_elements;
    for (int i = 0; i < SurfaceMesh.tris.size(); i++) {
        std::array<int, 3> id = SurfaceMesh.tris[i];
        for (int j = 0; j < 3; j++) {
            edge_elements[makePairInOrder(id[j], id[(j + 1) % 3])].insert(i);
        }
    }
    std::vector<std::pair<int, int>> wrong_edge;
    std::vector<bool> isdeleted(SurfaceMesh.tris.size(), false);
    for (int i = 0; i < SurfaceMesh.tris.size(); i++) {
        if (!isdeleted[i]) {
            std::queue<int> Q;
            Q.push(i);
            while (!Q.empty()) {
                int id = Q.front();
                Q.pop();
                if (isdeleted[id]) {
                    continue;
                }
                bool is_hanging_face = false;
                std::vector<std::pair<int, int>> edges;
                for (int j = 0; j < 3; j++) {
                    edges.emplace_back(makePairInOrder(SurfaceMesh.tris[id][j],
                                                       SurfaceMesh.tris[id][(j + 1) % 3]));
                }
                for (int j = 0; j < 3; j++) {
                    if (edge_elements[edges[j]].size() == 1) {
                        if (SurfaceMesh.coords[edges[j].first][2] != 0 ||
                            SurfaceMesh.coords[edges[j].second][2] != 0) {
                            wrong_edge.emplace_back(edges[j]);
                        }
                        is_hanging_face = true;
                        break;
                    }
                }
                if (is_hanging_face) {
                    isdeleted[id] = true;
                    for (int j = 0; j < 3; j++) {
                        edge_elements[edges[j]].erase(id);
                        for (auto ele : edge_elements[edges[j]]) {
                            if (!isdeleted[ele]) {
                                Q.push(ele);
                            }
                        }
                    }
                }
            }
        }
    }
    std::cout << "wrong edge:" << std::endl;
    for (int i = 0; i < wrong_edge.size(); i++) {
        std::cout << wrong_edge[i].first << " " << wrong_edge[i].second << std::endl;
    }
}

/*
            31---2----21
           /|        /|
          3 |       1 |
 z^      /  |      /  |
  |     01---0----11  |
  |     |   |     |   |
  |     |   30----|---20
  | y/  |  /      |  /
  | /   | /       | /
  |/    00--------10
  0------------>
               x

*/
void classify_corner_point(const TiGER::SurfaceMesh &mesh,
                           std::vector<std::vector<int>> &corner_point,
                           double &xmin,
                           double &xmax,
                           double &ymin,
                           double &ymax,
                           double &zmin,
                           double &zmax)
{
    xmin = ymin = zmin = std::numeric_limits<double>::max();
    xmax = ymax = zmax = std::numeric_limits<double>::lowest();
    for (int i = 0; i < mesh.coords.size(); i++) {
        double x = mesh.coords[i][0];
        double y = mesh.coords[i][1];
        double z = mesh.coords[i][2];
        if (x < xmin) {
            xmin = x;
        }
        if (x > xmax) {
            xmax = x;
        }
        if (y < ymin) {
            ymin = y;
        }
        if (y > ymax) {
            ymax = y;
        }
        if (z < zmin) {
            zmin = z;
        }
        if (z > zmax) {
            zmax = z;
        }
    }
    corner_point.resize(4);
    for (int i = 0; i < mesh.coords.size(); i++) {
        double x = mesh.coords[i][0];
        double y = mesh.coords[i][1];

        const double tolerance = 1;

        if (std::fabs(x - xmin) < tolerance && std::fabs(y - ymin) < tolerance) {
            corner_point[0].emplace_back(i);
        } else if (std::fabs(x - xmax) < tolerance && std::fabs(y - ymin) < tolerance) {
            corner_point[1].emplace_back(i);
        } else if (std::fabs(x - xmax) < tolerance && std::fabs(y - ymax) < tolerance) {
            corner_point[2].emplace_back(i);
        } else if (std::fabs(x - xmin) < tolerance && std::fabs(y - ymax) < tolerance) {
            corner_point[3].emplace_back(i);
        }
    }
    for (int i = 0; i < 4; i++) {
        int id0 = corner_point[i][0];
        int id1 = corner_point[i][1];
        if (mesh.coords[id0][2] > mesh.coords[id1][2]) {
            std::swap(corner_point[i][0], corner_point[i][1]);
        }
    }
}

void classify_boundary_point(const TiGER::SurfaceMesh &mesh,
                             const double &xmin,
                             const double &xmax,
                             const double &ymin,
                             const double &ymax,
                             const double &zmin,
                             const double &zmax,
                             std::vector<std::vector<std::vector<bool>>> &is_boundary_point)
{
    std::vector<bool> is_on_boundary(mesh.coords.size(), false);
    std::unordered_map<std::pair<int, int>, std::unordered_set<int>, pair_hash> edge_elements;
    for (int i = 0; i < mesh.tris.size(); i++) {
        std::array<int, 3> id = mesh.tris[i];
        for (int j = 0; j < 3; j++) {
            edge_elements[makePairInOrder(id[j], id[(j + 1) % 3])].insert(i);
        }
    }
    for (auto ele : edge_elements) {
        if (ele.second.size() == 1) {
            is_on_boundary[ele.first.first] = true;
            is_on_boundary[ele.first.second] = true;
        }
    }

    is_boundary_point.resize(4);
    for (int i = 0; i < 4; i++) {
        is_boundary_point[i].resize(2);
    }
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 2; j++) {
            is_boundary_point[i][j].assign(mesh.coords.size(), false);
        }
    }
    for (int i = 0; i < mesh.coords.size(); i++) {
        if (is_on_boundary[i]) {
            double x = mesh.coords[i][0];
            double y = mesh.coords[i][1];
            double z = mesh.coords[i][2];
            int up_or_down;
            if (z < (zmin + zmax) / 2) {
                up_or_down = 0;
            } else {
                up_or_down = 1;
            }
            double tolerance = 1;
            if (std::fabs(y - ymin) < tolerance) {//允许在ymin上拓展
                is_boundary_point[0][up_or_down][i] = true;
            }
            if (std::fabs(x - xmax) < tolerance) {//允许在xmax上拓展
                is_boundary_point[1][up_or_down][i] = true;
            }
            if (std::fabs(y - ymax) < tolerance) {//允许在ymax上拓展
                is_boundary_point[2][up_or_down][i] = true;
            }
            if (std::fabs(x - xmin) < tolerance) {//允许在xmin上拓展
                is_boundary_point[3][up_or_down][i] = true;
            }
        }
    }
}

int get_n_in_growth(double a1, double an, double sn)
{
    double n = (std::log(an / a1)) / (std::log((sn - a1) / (sn - an))) + 1;
    return n;
}

void generate_z_linemesh(const TiGER::SurfaceMesh &mesh,
                         const std::vector<std::vector<int>> &corner_point,
                         const double &hmin,
                         const double &hmax,
                         std::vector<TiGER::LineMesh> &z_linemesh)
{

    std::vector<std::shared_ptr<TiGER::GeometryCurve>> lines;
    TiGER::CurveParametersGeometric args;
    args.setgrid1d_begin_s(hmin);
    std::array<double, 3> a0 = mesh.coords[corner_point[0][0]];
    std::array<double, 3> an = mesh.coords[corner_point[0][1]];
    double length =
        std::sqrt((a0[0] - an[0]) * (a0[0] - an[0]) + (a0[1] - an[1]) * (a0[1] - an[1]) +
                  (a0[2] - an[2]) * (a0[2] - an[2]));
    int dimension = get_n_in_growth(hmin, hmax, length);
    args.setgrid1d_dimension(dimension);
    for (int i = 0; i < 4; i++) {
        int temp_index = corner_point[i][0];
        std::array<double, 3> p0;
        std::array<double, 3> p1;
        if (mesh.coords[temp_index][2] > 0) {
            p0 = mesh.coords[corner_point[i][0]];
            p1 = mesh.coords[corner_point[i][1]];
        } else {
            p0 = mesh.coords[corner_point[i][1]];
            p1 = mesh.coords[corner_point[i][0]];
        }
        TiGER::GeometryCurve line;
        TiGER::createGeometryCurve(p0, p1, line);
        lines.emplace_back(std::make_shared<TiGER::GeometryCurve>(line));
    }
    TiGER::discretize_curve::PCurve_LGrid_Geometric(lines, args, z_linemesh);
#if ENABLE_VTK_OUTPUT
    for (int i = 0; i < 4; i++) {
        std::string linemesh_filename = "linemesh_" + std::to_string(i) + ".vtk";
        TiGER::writeMesh(linemesh_filename, z_linemesh[i]);
    }
#endif
}

void generate_xy_linemesh(const TiGER::SurfaceMesh &mesh,
                          const std::vector<std::vector<int>> &corner_point,
                          const std::vector<std::vector<std::vector<bool>>> &is_boundary_point,
                          std::vector<std::vector<TiGER::LineMesh>> &xy_linemesh)
{
    std::vector<std::unordered_set<int>> connect_point;
    connect_point.resize(mesh.coords.size());
    for (int i = 0; i < mesh.tris.size(); i++) {
        int id[3] = {mesh.tris[i][0], mesh.tris[i][1], mesh.tris[i][2]};
        for (int j = 0; j < 3; j++) {
            connect_point[id[j]].insert(id[(j + 1) % 3]);
            connect_point[id[j]].insert(id[(j + 2) % 3]);
        }
    }
    xy_linemesh.resize(4);
    for (int i = 0; i < 4; i++) {
        xy_linemesh[i].resize(2);
    }
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 2; j++) {
            int nowid = corner_point[i][j];
            int endid = corner_point[(i + 1) % 4][j];
            std::vector<int> list;
            std::vector<bool> visited(mesh.coords.size(), false);
            list.emplace_back(nowid);
            visited[nowid] = true;
            std::array<double, 3> firstpoint = mesh.coords[nowid];
            xy_linemesh[i][j].coord.emplace_back(firstpoint);
            while (nowid != endid) {
                for (const auto &connect_id : connect_point[nowid]) {
                    if (is_boundary_point[i][j][connect_id] && !visited[connect_id]) {
                        nowid = connect_id;
                        list.emplace_back(nowid);
                        visited[nowid] = true;
                        std::array<double, 3> newpoint = mesh.coords[nowid];
                        xy_linemesh[i][j].coord.emplace_back(newpoint);
                        break;
                    }
                }
            }
        }
    }
#if ENABLE_VTK_OUTPUT
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 2; j++) {
            std::string linemesh_filename =
                "linemesh_" + std::to_string(i) + std::to_string(j) + ".vtk";
            TiGER::writeMesh(linemesh_filename, xy_linemesh[i][j]);
        }
    }
#endif
}

void generate_boundry_surfacemesh(const std::string filepath,
                                  const std::string filename,
                                  const TiGER::SurfaceMesh &mesh,
                                  const std::vector<TiGER::LineMesh> z_linemesh,
                                  const std::vector<std::vector<TiGER::LineMesh>> &xy_linemesh,
                                  TiGER::SizingFunction &size_field,
                                  TiGER::SurfaceMesh &output_mesh)
{

    std::vector<TiGER::SurfaceMesh> surface_mesh(4);
    TiGER::IsotropicSurfaceParametersTri args_surfacemesh;
    args_surfacemesh.setgrid2d_mUserSpecifiedMaxEdgeLen(5000);
    TiGER::SizingFunction empty_size_field = nullptr;
    for (int i = 0; i < 4; i++) {
        std::vector<TiGER::LineMesh> surface_boundary;
        surface_boundary.emplace_back(z_linemesh[i]);
        surface_boundary.emplace_back(z_linemesh[(i + 1) % 4]);
        surface_boundary.emplace_back(xy_linemesh[i][0]);
        surface_boundary.emplace_back(xy_linemesh[i][1]);
        double xmin, xmax, ymin, ymax, zmin, zmax;
        xmin = ymin = zmin = std::numeric_limits<double>::max();
        xmax = ymax = zmax = std::numeric_limits<double>::lowest();
        for (int j = 0; j < 4; j++) {
            for (int k = 0; k < surface_boundary[j].coord.size(); k++) {
                double x = surface_boundary[j].coord[k][0];
                double y = surface_boundary[j].coord[k][1];
                double z = surface_boundary[j].coord[k][2];
                if (x < xmin) {
                    xmin = x;
                }
                if (x > xmax) {
                    xmax = x;
                }
                if (y < ymin) {
                    ymin = y;
                }
                if (y > ymax) {
                    ymax = y;
                }
                if (z < zmin) {
                    zmin = z;
                }
                if (z > zmax) {
                    zmax = z;
                }
            }
        }
        TiGER::GeometrySurface geometry_surface;
        std::array<double, 3> p0;
        std::array<double, 3> basis0;
        std::array<double, 3> basis1;
        if (xmax - xmin <= ymax - ymin && xmax - xmin <= zmax - zmin) {
            p0 = {xmin, ymin, zmin};
            basis0 = {xmin, ymax, zmin};
            basis1 = {xmin, ymin, zmax};
        } else if (ymax - ymin <= xmax - xmin && ymax - ymin <= zmax - zmin) {
            p0 = {xmin, ymin, zmin};
            basis0 = {xmax, ymin, zmin};
            basis1 = {xmin, ymin, zmax};
        } else if (zmax - zmin <= xmax - zmin && zmax - zmin <= ymax - ymin) {
            p0 = {xmin, ymin, zmin};
            basis0 = {xmin, ymax, zmin};
            basis1 = {xmax, ymin, zmin};
        }
        for (int i = 0; i < 3; i++) {
            basis0[i] -= p0[i];
            basis1[i] -= p0[i];
        }
        TiGER::createGeometrySurface(p0, basis0, basis1, geometry_surface);
        std::string ss = "face" + std::to_string(i);
        args_surfacemesh.setgrid2d_Savepath(ss);
        std::shared_ptr<TiGER::GeometrySurface> ptoGeometrySurface =
            std::make_shared<TiGER::GeometrySurface>(geometry_surface);
        TiGER::discretize_surface::PSurf_TGrid_AFT(ptoGeometrySurface,
                                                        surface_boundary,
                                                        args_surfacemesh,
                                                        size_field,
                                                        surface_mesh[i]);
    }
    surface_mesh.emplace_back(mesh);

    TiGER::mergeMesh(surface_mesh, output_mesh);

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh(filepath + "surfacemesh_boundary_" + filename + ".vtk", output_mesh);
#endif
}

/*
            31--------21
           /|        /|
          / |       / |
         /  |      /  |
       01--------11   |
       |    |    |    |
       |   30----|---20
       |  /      |   /
       | /       |  /
      00---------10


*/

void add_water_surface(TiGER::SurfaceMesh &mesh, int subdivision_times)
{
    double xmin, xmax, ymin, ymax, zmin, zmax;
    xmin = ymin = zmin = std::numeric_limits<double>::max();
    xmax = ymax = zmax = std::numeric_limits<double>::lowest();
    for (int i = 0; i < mesh.coords.size(); i++) {
        double x = mesh.coords[i][0];
        double y = mesh.coords[i][1];
        double z = mesh.coords[i][2];
        if (x < xmin) {
            xmin = x;
        }
        if (x > xmax) {
            xmax = x;
        }
        if (y < ymin) {
            ymin = y;
        }
        if (y > ymax) {
            ymax = y;
        }
        if (z < zmin) {
            zmin = z;
        }
        if (z > zmax) {
            zmax = z;
        }
    }
    TiGER::SurfaceMesh mesh_z0_origin;
    double delta_x = (xmax - xmin) / 4, delta_y = (ymax - ymin) / 4;
    std::array<double, 3> newpoint0 = {xmax + delta_x, ymin - delta_y, waterface};
    std::array<double, 3> newpoint1 = {xmax + delta_x, ymax + delta_y, waterface};
    std::array<double, 3> newpoint2 = {xmin - delta_x, ymax + delta_y, waterface};
    std::array<double, 3> newpoint3 = {xmin - delta_x, ymin - delta_y, waterface};
    mesh_z0_origin.coords.emplace_back(newpoint0);
    mesh_z0_origin.coords.emplace_back(newpoint1);
    mesh_z0_origin.coords.emplace_back(newpoint2);
    mesh_z0_origin.coords.emplace_back(newpoint3);
    std::array<int, 3> newtris0 = {0, 1, 2};
    std::array<int, 3> newtris1 = {0, 2, 3};
    mesh_z0_origin.tris.emplace_back(newtris0);
    mesh_z0_origin.tris.emplace_back(newtris1);
    TiGER::SurfaceMesh mesh_z0;
    TiGER::subdivideGrid(mesh_z0_origin, mesh_z0, subdivision_times);
    int tempid = mesh.coords.size();
    for (int i = 0; i < mesh_z0.coords.size(); i++) {
        mesh.coords.emplace_back(mesh_z0.coords[i]);
    }
    for (int i = 0; i < mesh_z0.tris.size(); i++) {
        std::array<int, 3> newtris = {tempid + mesh_z0.tris[i][0],
                                      tempid + mesh_z0.tris[i][1],
                                      tempid + mesh_z0.tris[i][2]};
        mesh.tris.emplace_back(newtris);
    }
    int maxfaceid = -1;
    for (int i = 0; i < mesh.regions.size(); i++) {
        if (mesh.regions[i] > maxfaceid) {
            maxfaceid = mesh.regions[i];
        }
    }
    int origin_tris_size = mesh.regions.size();
    for (int i = origin_tris_size; i < mesh.tris.size(); i++) {
        mesh.regions.emplace_back(maxfaceid + 1);
    }
}

void generate_faceid_mesh(TiGER::SurfaceMesh &mesh)
{
    double xmin, xmax, ymin, ymax, zmin, zmax;
    xmin = ymin = zmin = std::numeric_limits<double>::max();
    xmax = ymax = zmax = std::numeric_limits<double>::lowest();
    for (int i = 0; i < mesh.coords.size(); i++) {
        double x = mesh.coords[i][0];
        double y = mesh.coords[i][1];
        double z = mesh.coords[i][2];
        if (x < xmin) {
            xmin = x;
        }
        if (x > xmax) {
            xmax = x;
        }
        if (y < ymin) {
            ymin = y;
        }
        if (y > ymax) {
            ymax = y;
        }
        if (z < zmin) {
            zmin = z;
        }
        if (z > zmax) {
            zmax = z;
        }
    }
    TiGER::SurfaceMesh mesh_y0_origin;
    double delta_x = (xmax - xmin) / 4, delta_z = (zmax - zmin) / 4;
    std::array<double, 3> newpoint0 = {xmax + delta_x, 0, zmin - delta_z};
    std::array<double, 3> newpoint1 = {xmax + delta_x, 0, zmax + delta_z};
    std::array<double, 3> newpoint2 = {xmin - delta_x, 0, zmax + delta_z};
    std::array<double, 3> newpoint3 = {xmin - delta_x, 0, zmin - delta_z};
    mesh_y0_origin.coords.emplace_back(newpoint0);
    mesh_y0_origin.coords.emplace_back(newpoint1);
    mesh_y0_origin.coords.emplace_back(newpoint2);
    mesh_y0_origin.coords.emplace_back(newpoint3);
    std::array<int, 3> newtris0 = {0, 1, 2};
    std::array<int, 3> newtris1 = {0, 2, 3};
    mesh_y0_origin.tris.emplace_back(newtris0);
    mesh_y0_origin.tris.emplace_back(newtris1);
    TiGER::SurfaceMesh mesh_y0;
    int tempid = mesh.coords.size();
    for (int i = 0; i < mesh_y0.coords.size(); i++) {
        mesh.coords.emplace_back(mesh_y0.coords[i]);
    }
    for (int i = 0; i < mesh_y0.tris.size(); i++) {
        std::array<int, 3> newtris = {tempid + mesh_y0.tris[i][0],
                                      tempid + mesh_y0.tris[i][1],
                                      tempid + mesh_y0.tris[i][2]};
        mesh.tris.emplace_back(newtris);
    }
    int maxfaceid = -1;
    for (int i = 0; i < mesh.regions.size(); i++) {
        if (mesh.regions[i] > maxfaceid) {
            maxfaceid = mesh.regions[i];
        }
    }
    int origin_tris_size = mesh.regions.size();
    for (int i = origin_tris_size; i < mesh.tris.size(); i++) {
        mesh.regions.emplace_back(maxfaceid + 1);
    }
}

void add_symmetry_surface(TiGER::SurfaceMesh &mesh,
                          const int subdivision_times,
                          const bool move_to_zero)
{
    double xmin, xmax, ymin, ymax, zmin, zmax;
    
    xmin = ymin = zmin = std::numeric_limits<double>::max();
    xmax = ymax = zmax = std::numeric_limits<double>::lowest();
    for (int i = 0; i < mesh.coords.size(); i++) {
        double x = mesh.coords[i][0];
        double y = mesh.coords[i][1];
        double z = mesh.coords[i][2];
        if (x < xmin) {
            xmin = x;
        }
        if (x > xmax) {
            xmax = x;
        }
        if (y < ymin) {
            ymin = y;
        }
        if (y > ymax) {
            ymax = y;
        }
        if (z < zmin) {
            zmin = z;
        }
        if (z > zmax) {
            zmax = z;
        }
    }
    double eps = (ymax - ymin) / 32000 * 0.5;
    if (move_to_zero) {
        for (int i = 0; i < mesh.coords.size(); i++) {
            if (std::fabs(mesh.coords[i][1]) < eps) {
                mesh.coords[i][1] = 0;
            }
        }
    }
    TiGER::SurfaceMesh mesh_y0_origin;
    double delta_x = (xmax - xmin) / 4, delta_z = (zmax - zmin) / 4;
    std::array<double, 3> newpoint0 = {xmax + delta_x, 0, zmin - delta_z};
    std::array<double, 3> newpoint1 = {xmax + delta_x, 0, zmax + delta_z};
    std::array<double, 3> newpoint2 = {xmin - delta_x, 0, zmax + delta_z};
    std::array<double, 3> newpoint3 = {xmin - delta_x, 0, zmin - delta_z};
    mesh_y0_origin.coords.emplace_back(newpoint0);
    mesh_y0_origin.coords.emplace_back(newpoint1);
    mesh_y0_origin.coords.emplace_back(newpoint2);
    mesh_y0_origin.coords.emplace_back(newpoint3);
    std::array<int, 3> newtris0 = {0, 1, 2};
    std::array<int, 3> newtris1 = {0, 2, 3};
    mesh_y0_origin.tris.emplace_back(newtris0);
    mesh_y0_origin.tris.emplace_back(newtris1);
    TiGER::SurfaceMesh mesh_y0;
    TiGER::subdivideGrid(mesh_y0_origin, mesh_y0, subdivision_times);
    int tempid = mesh.coords.size();
    for (int i = 0; i < mesh_y0.coords.size(); i++) {
        mesh.coords.emplace_back(mesh_y0.coords[i]);
    }
    for (int i = 0; i < mesh_y0.tris.size(); i++) {
        //实现细节：ID对齐
        std::array<int, 3> newtris = {tempid + mesh_y0.tris[i][0],
                                      tempid + mesh_y0.tris[i][1],
                                      tempid + mesh_y0.tris[i][2]};
        mesh.tris.emplace_back(newtris);
    }
    int maxfaceid = -1;
    for (int i = 0; i < mesh.regions.size(); i++) {
        if (mesh.regions[i] > maxfaceid) {
            maxfaceid = mesh.regions[i];
        }
    }
    int origin_tris_size = mesh.regions.size();
    //实现细节：新增的三角片均标记所属片，所属片ID为maxfaceid+1
    for (int i = origin_tris_size; i < mesh.tris.size(); i++) {
        mesh.regions.emplace_back(maxfaceid + 1);
    }
}

// tigership_dividemesh
// 功能：将完整的表面网格按照水面（waterface）分割为上表面（water 上方）和下表面（water 下方）。
// 参数说明：
// - mesh_out_remesh: 输入的完整表面网格（已重网格化/修整后的 mesh）。
// - mesh_up: 输出参数，存放水面以上部分表面网格（包含位于水面上的三角形）。
// - mesh_down: 输出参数，存放水面以下部分表面网格（包含位于水面上的三角形）。
// - count_v_z0: 输出参数，位于水面（z==waterface）的顶点数（用于后续边界处理）。
// - v_out_up: 输出映射，输入网格顶点索引 -> 上部网格顶点索引（位于水面或上方）。
// - v_out_down: 输出映射，输入网格顶点索引 -> 下部网格顶点索引（位于水面或下方）。
// - vout_up_or_down: 输出向量，按原网格顶点索引记录该顶点属于上部(1)、下部(-1)或水面(0)。
// 主要步骤说明：
// 1) 找到表示水面（三角形所有三个点 z==waterface）的 region id（id_m_z0）。
// 2) 标记哪些三角形和顶点位于水面（t_on_z0 / v_on_z0）。
// 3) 构造顶点映射：先把水面顶点映射到上/下两侧索引，然后把上/下非水面顶点继续编号。
// 4) 根据映射构建上/下两侧的顶点坐标数组（mesh_up.coords / mesh_down.coords）。
// 5) 将水面三角形同时添加到上/下网格；其余三角形根据三点 z 值之和判断归属（上 or 下）。
// 6) 重置核函数方向并（可选）写出调试文件。
// 返回：通过引用参数返回拆分结果。
void tigership_dividemesh(const TiGER::SurfaceMesh &mesh_out_remesh,
                          TiGER::SurfaceMesh &mesh_up,
                          TiGER::SurfaceMesh &mesh_down,
                          int &count_v_z0,
                          std::unordered_map<int, int> &v_out_up,
                          std::unordered_map<int, int> &v_out_down,
                          std::vector<int> &vout_up_or_down)
{

    // 1) 在 region 中查找代表水面的 region id（判断三角形三个顶点的 z 均等于 waterface）
    int id_m_z0 = 0;
    for (int i = 0; i < mesh_out_remesh.regions.size(); i++) {
        double z0 = mesh_out_remesh.coords[mesh_out_remesh.tris[i][0]][2];
        double z1 = mesh_out_remesh.coords[mesh_out_remesh.tris[i][1]][2];
        double z2 = mesh_out_remesh.coords[mesh_out_remesh.tris[i][2]][2];
        if (z0 == waterface && z1 == waterface && z2 == waterface) {
            // 找到第一个完全位于水面的三角形，记录其 region id 作为水面 region
            id_m_z0 = mesh_out_remesh.regions[i];
            break;
        }
    }
    // 标记在水面上的顶点与三角形
    // v_on_z0: 顶点是否属于水面（z == waterface）
    // t_on_z0: 三角形是否完全位于水面（所有三个顶点 z==waterface）
    std::vector<bool> v_on_z0(mesh_out_remesh.coords.size(), false);
    std::vector<bool> t_on_z0(mesh_out_remesh.tris.size(), false);
    // vout_up_or_down 用于记录每个原始顶点属于上部(1)、下部(-1)或水面(0)
    vout_up_or_down.resize(mesh_out_remesh.coords.size(), 0); // up=1,down=-1,zero=0;
    for (int i = 0; i < mesh_out_remesh.tris.size(); i++) {
        // 如果该三角形的 region 与水面 region 相同，则认定为水面三角形
        if (mesh_out_remesh.regions[i] == id_m_z0) {
            int id0 = mesh_out_remesh.tris[i][0];
            int id1 = mesh_out_remesh.tris[i][1];
            int id2 = mesh_out_remesh.tris[i][2];
            t_on_z0[i] = true;
            v_on_z0[id0] = true;
            v_on_z0[id1] = true;
            v_on_z0[id2] = true;
        }
    }
    // 构造双向映射：为上/下网格分配连续的顶点索引
    std::unordered_map<int, int> v_up_out, v_down_out;
    int idvmapup = 0, idvmapdown = 0;

    // 先把水面顶点放入映射（同一水面顶点在上/下网格中都需存在）
    for (int i = 0; i < mesh_out_remesh.coords.size(); i++) {
        if (v_on_z0[i]) {
            v_out_up[i] = idvmapup;
            v_out_down[i] = idvmapdown;
            v_up_out[idvmapup] = i;   // 上侧连续索引 -> 原始顶点索引
            v_down_out[idvmapdown] = i; // 下侧连续索引 -> 原始顶点索引
            idvmapup++;
            idvmapdown++;
        }
    }
    // 记录水面顶点数量（上/下均相同）
    count_v_z0 = idvmapup;

    // 把剩余顶点按 z 值分配到上/下两侧（不在水面的顶点只属于一侧）
    for (int i = 0; i < mesh_out_remesh.coords.size(); i++) {
        if ((!v_on_z0[i]) && mesh_out_remesh.coords[i][2] > waterface) {
            // 顶点在水面之上 -> 属于上部
            v_out_up[i] = idvmapup;
            v_up_out[idvmapup] = i;
            vout_up_or_down[i] = 1; // 标记为上部
            idvmapup++;
        } else if ((!v_on_z0[i]) && mesh_out_remesh.coords[i][2] < waterface) {
            // 顶点在水面之下 -> 属于下部
            v_out_down[i] = idvmapdown;
            v_down_out[idvmapdown] = i;
            vout_up_or_down[i] = -1; // 标记为下部
            idvmapdown++;
        }
    }

    // 根据映射构建上/下网格的 coords 数组（保持索引顺序与 v_up_out/v_down_out 对应）
    for (int i = 0; i < idvmapup; i++) {
        double x = mesh_out_remesh.coords[v_up_out[i]][0];
        double y = mesh_out_remesh.coords[v_up_out[i]][1];
        double z = mesh_out_remesh.coords[v_up_out[i]][2];
        std::array<double, 3> tempcoords = {x, y, z};
        mesh_up.coords.emplace_back(tempcoords);
    }
    for (int i = 0; i < idvmapdown; i++) {
        double x = mesh_out_remesh.coords[v_down_out[i]][0];
        double y = mesh_out_remesh.coords[v_down_out[i]][1];
        double z = mesh_out_remesh.coords[v_down_out[i]][2];
        std::array<double, 3> tempcoords = {x, y, z};
        mesh_down.coords.emplace_back(tempcoords);
    }
    // 处理完全在水面上的三角形：这些三角形既属于上侧也属于下侧，需同时添加到两个网格中
    for (int i = 0; i < mesh_out_remesh.tris.size(); i++) {
        if (t_on_z0[i]) {
            int id0 = v_out_up[mesh_out_remesh.tris[i][0]];
            int id1 = v_out_up[mesh_out_remesh.tris[i][1]];
            int id2 = v_out_up[mesh_out_remesh.tris[i][2]];
            std::array<int, 3> temptris = {id0, id1, id2};
            mesh_up.tris.emplace_back(temptris);
            mesh_up.regions.emplace_back(mesh_out_remesh.regions[i]);
            // 同一水面三角形在下侧使用相同的顶点索引（因为水面顶点在上下两侧都有拷贝）
            mesh_down.tris.emplace_back(temptris);
            mesh_down.regions.emplace_back(mesh_out_remesh.regions[i]);
        }
    }
    // 水面三角形数目（已添加到 mesh_up 中）
    int count_t_z0 = mesh_up.tris.size();

    // 对非水面三角形，根据三点 z 值之和判断其归属：
    // 如果三点 z 之和大于 3*waterface，则认为三角形主要在水面以上，加入 mesh_up；
    // 否则（小于 3*waterface）加入 mesh_down。
    for (int i = 0; i < mesh_out_remesh.tris.size(); i++) {
        double z0 = mesh_out_remesh.coords[mesh_out_remesh.tris[i][0]][2];
        double z1 = mesh_out_remesh.coords[mesh_out_remesh.tris[i][1]][2];
        double z2 = mesh_out_remesh.coords[mesh_out_remesh.tris[i][2]][2];
        if ((!t_on_z0[i]) && z0 + z1 + z2 > waterface * 3) {
            int id0 = v_out_up[mesh_out_remesh.tris[i][0]];
            int id1 = v_out_up[mesh_out_remesh.tris[i][1]];
            int id2 = v_out_up[mesh_out_remesh.tris[i][2]];
            std::array<int, 3> temptris = {id0, id1, id2};
            mesh_up.tris.emplace_back(temptris);
            mesh_up.regions.emplace_back(mesh_out_remesh.regions[i]);
        } else if ((!t_on_z0[i]) && z0 + z1 + z2 < waterface * 3) {
            int id0 = v_out_down[mesh_out_remesh.tris[i][0]];
            int id1 = v_out_down[mesh_out_remesh.tris[i][1]];
            int id2 = v_out_down[mesh_out_remesh.tris[i][2]];
            std::array<int, 3> temptris = {id0, id1, id2};
            mesh_down.tris.emplace_back(temptris);
            mesh_down.regions.emplace_back(mesh_out_remesh.regions[i]);
        }
    }
    // 修正单元朝向（保证法向一致：外向或内向，依据 TiGER 实现的参数）
    TiGER::resetOrientations(mesh_up, true, true);
    // 可选：写出上部网格用于调试/可视化（文件名固定为 mesh_up.vtk）
    TiGER::writeMesh("mesh_up.vtk", mesh_up);
    TiGER::resetOrientations(mesh_down, true, true);
}

void tigership_get_half_model(TiGER::SurfaceMesh &mesh)
{

    int id_m_y0 = 0;
    for (int i = 0; i < mesh.regions.size(); i++) {
        double y0 = mesh.coords[mesh.tris[i][0]][1];
        double y1 = mesh.coords[mesh.tris[i][1]][1];
        double y2 = mesh.coords[mesh.tris[i][2]][1];
        if (y0 == 0 && y1 == 0 && y2 == 0) {
            id_m_y0 = mesh.regions[i];
            break;
        }
    }
    std::vector<bool> v_is_half(mesh.coords.size(), false);
    std::vector<bool> t_is_half(mesh.tris.size(), false);
    for (int i = 0; i < mesh.tris.size(); i++) {
        double y0 = mesh.coords[mesh.tris[i][0]][1];
        double y1 = mesh.coords[mesh.tris[i][1]][1];
        double y2 = mesh.coords[mesh.tris[i][2]][1];
        if (mesh.regions[i] == id_m_y0 || y0 + y1 + y2 > 0 ||
            std::fabs(y0) + std::fabs(y1) + std::fabs(y2) < 1) {
            int id0 = mesh.tris[i][0];
            int id1 = mesh.tris[i][1];
            int id2 = mesh.tris[i][2];
            t_is_half[i] = true;
            v_is_half[id0] = true;
            v_is_half[id1] = true;
            v_is_half[id2] = true;
        }
    }

    TiGER::SurfaceMesh tempmesh;
    std::unordered_map<int, int> vmap;
    for (int i = 0, itemp = 0; i < mesh.coords.size(); i++) {
        if (v_is_half[i]) {
            tempmesh.coords.emplace_back(mesh.coords[i]);
            vmap[i] = itemp;
            itemp++;
        }
    }
    for (int i = 0; i < mesh.tris.size(); i++) {
        if (t_is_half[i]) {
            std::array<int, 3> newtris = {vmap[mesh.tris[i][0]],
                                          vmap[mesh.tris[i][1]],
                                          vmap[mesh.tris[i][2]]};
            tempmesh.tris.emplace_back(newtris);
        }
    }
    mesh = tempmesh;
}

void tigership_generate_volumne_mesh(std::string filepath,
                                     std::string filename,
                                     std::vector<int> bdlist,
                                     TiGER::SurfaceMesh &boundary_mesh,
                                     const TiGER::BoundaryLayerParameters &args_bdry,
                                     const TiGER::TetrahedraParameters &args_vmesh,
                                     TiGER::SizingFunction &size_field,
                                     TiGER::VolumeMesh &vmesh)
{

    boundary_mesh.attribute_int = boundary_mesh.regions;

    for (int i = 0; i < 3000; i++) {
        boundary_mesh.bc[i] = TiGER::BoundaryCondition::Wall;
    }

    for (int i = 0; i < 4; i++) {
        boundary_mesh.bc[bdlist[i]] = TiGER::BoundaryCondition::Symmetry;
    }
    boundary_mesh.bc[bdlist[4]] = TiGER::BoundaryCondition::Farfield;

    std::vector<std::shared_ptr<TiGER::GeometrySurface>> surfaces;
    TiGER::VolumeMesh vol_mesh;
    TiGER::SurfaceMesh out_boundary_mesh;
    TiGER::SurfaceMesh tris_boundary_mesh;
    std::vector<int> tris_boundary_point_l2g;

    std::cout << "start generatePrismaticMesh" << std::endl;
    try {
        TiGER::ptgrid_alm::PGrid_ALM(boundary_mesh,
                                                         surfaces,
                                                         args_bdry,
                                                         vol_mesh,
                                                         out_boundary_mesh,
                                                         tris_boundary_mesh,
                                                         tris_boundary_point_l2g);
    } catch (std::exception e) {
        std::cout << e.what();
    }

    std::cout << "finish generatePrismaticMesh" << std::endl;

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh(filepath + "vol_" + filename + ".vtk", vol_mesh);
    TiGER::writeMesh(filepath + "out_boundary_mesh.vtk", out_boundary_mesh);
    TiGER::writeMesh(filepath + "tris_boundary_mesh.vtk", tris_boundary_mesh);
#endif

    std::vector<std::vector<int>> corner_point;
    double xmin, xmax, ymin, ymax, zmin, zmax;
    /*ssssssssssssssssssssssssssssssssssssss*/
    classify_corner_point(tris_boundary_mesh, corner_point, xmin, xmax, ymin, ymax, zmin, zmax);
    std::cout << "finish classify_corner_point" << std::endl;

    std::vector<TiGER::LineMesh> z_linemesh;
    double hmin = args_bdry.getvgrid_step_length() *
                  (std::pow(args_bdry.getvgrid_ratio(), args_bdry.getvgrid_number_of_layer()));
    generate_z_linemesh(tris_boundary_mesh, corner_point, hmin, 1200, z_linemesh);
    std::cout << "finish generate_z_linemesh" << std::endl;

    std::vector<std::vector<std::vector<bool>>> is_boundary_point;
    classify_boundary_point(tris_boundary_mesh,
                            xmin,
                            xmax,
                            ymin,
                            ymax,
                            zmin,
                            zmax,
                            is_boundary_point);
    std::cout << "finish classify_boundary_point" << std::endl;

    std::vector<std::vector<TiGER::LineMesh>> xy_linemesh;
    generate_xy_linemesh(tris_boundary_mesh, corner_point, is_boundary_point, xy_linemesh);
    std::cout << "finish generate_xy_linemesh" << std::endl;

    TiGER::SurfaceMesh output_mesh;
    generate_boundry_surfacemesh(filepath,
                                 filename,
                                 tris_boundary_mesh,
                                 z_linemesh,
                                 xy_linemesh,
                                 size_field,
                                 output_mesh);
    std::cout << "finish generate_boundry_surfacemesh" << std::endl;

    TiGER::VolumeMesh volume_mesh;
    TiGER::tetrahedral_mesh::TetGrid_DT(output_mesh, args_vmesh, volume_mesh, size_field);
    std::cout << "finish constrainDelaunay" << std::endl;

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh(filepath + "volumne_mesh_" + filename + ".vtk", volume_mesh);
#endif

    std::vector<TiGER::VolumeMesh> volume_in;
    volume_in.emplace_back(volume_mesh);
    volume_in.emplace_back(vol_mesh);

    std::cout << "begin merge_volume_mesh " << std::endl;
    TiGER::mergeMesh(volume_in, vmesh);
    std::cout << "end merge_volume_mesh" << std::endl;

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh(filepath + "volumne_mesh_aftermerge" + filename + ".vtk", vmesh);
#endif
}

void getbdlist(const TiGER::SurfaceMesh &mesh, std::vector<int> &bdlist)
{
    bdlist.clear();
    int idxmax, idxmin, idymax, idymin, idzmax, idzmin;
    double xmax, xmin, ymax, ymin, zmax, zmin;
    xmin = ymin = zmin = std::numeric_limits<double>::max();
    xmax = ymax = zmax = std::numeric_limits<double>::lowest();
    for (int i = 0; i < mesh.tris.size(); i++) {
        std::array<int, 3> id = mesh.tris[i];
        double sumx, sumy, sumz;
        sumx = mesh.coords[id[0]][0] + mesh.coords[id[1]][0] + mesh.coords[id[2]][0];
        sumy = mesh.coords[id[0]][1] + mesh.coords[id[1]][1] + mesh.coords[id[2]][1];
        sumz = mesh.coords[id[0]][2] + mesh.coords[id[1]][2] + mesh.coords[id[2]][2];
        if (sumx < xmin) {
            idxmin = i;
            xmin = sumx;
        }
        if (sumx > xmax) {
            idxmax = i;
            xmax = sumx;
        }
        if (sumy < ymin) {
            idymin = i;
            ymin = sumy;
        }
        if (sumy > ymax) {
            idymax = i;
            ymax = sumy;
        }
        if (sumz < zmin) {
            idzmin = i;
            zmin = sumz;
        }
        if (sumz > zmax) {
            idzmax = i;
            zmax = sumz;
        }
    }
    bdlist.emplace_back(mesh.regions[idxmin]);
    bdlist.emplace_back(mesh.regions[idxmax]);
    bdlist.emplace_back(mesh.regions[idymin]);
    bdlist.emplace_back(mesh.regions[idymax]);
    if (zmax + zmin > 0) {
        bdlist.emplace_back(mesh.regions[idzmax]);
    } else {
        bdlist.emplace_back(mesh.regions[idzmin]);
    }
}

void add_bounding_box(TiGER::Geometry &geometry_ship,
                      const std::array<std::array<double, 3>, 2> &corner)
{
    std::array<double, 3> boxcenter = {(corner[0][0] + corner[1][0]) / 2,
                                       (corner[0][1] + corner[1][1]) / 2,
                                       (corner[0][2] + corner[1][2]) / 2};
    std::array<double, 3> boxdimensions = {std::fabs(corner[0][0] - corner[1][0]),
                                           std::fabs(corner[0][1] - corner[1][1]),
                                           std::fabs(corner[0][2] - corner[1][2])};
    TiGER::Geometry box = TiGER::createBox(boxcenter, boxdimensions);
    geometry_ship = TiGER::mergeGeometries(geometry_ship, box);
}

void tigership_get_feature_edge(TiGER::SurfaceMesh &mesh, bool ishalf)
{
    if (ishalf) {
        int id_m_y0 = 0;
        for (int i = 0; i < mesh.regions.size(); i++) {
            double y0 = mesh.coords[mesh.tris[i][0]][1];
            double y1 = mesh.coords[mesh.tris[i][1]][1];
            double y2 = mesh.coords[mesh.tris[i][2]][1];
            if (y0 == 0 && y1 == 0 && y2 == 0) {
                id_m_y0 = mesh.regions[i];
                break;
            }
        }
        TiGER::getFeatureEdges(mesh, id_m_y0);
    }
    TiGER::getFeatureEdges(mesh, 15.0);
}

void delete_inner_face(TiGER::SurfaceMesh &mesh)
{
    double mindis = std::numeric_limits<double>::max();
    double xmin, xmax;
    xmin = std::numeric_limits<double>::max();
    xmax = std::numeric_limits<double>::lowest();
    for (int i = 0; i < mesh.coords.size(); i++) {
        double x = mesh.coords[i][0];
        double y = mesh.coords[i][1];
        double z = mesh.coords[i][2];
        if (x < xmin) {
            xmin = x;
        }
        if (x > xmax) {
            xmax = x;
        }
    }
    double detectlen = (xmax - xmin) / 8;
    int innerid = -1;
    for (int i = 0; i < mesh.tris.size(); i++) {
        std::array<int, 3> t = mesh.tris[i];
        std::array<double, 3> c;
        for (int j = 0; j < 3; j++) {
            c[j] = (mesh.coords[t[0]][j] + mesh.coords[t[1]][j] + mesh.coords[t[2]][j]) / 3;
        }
        double dis = std::sqrt((c[0] - detectlen) * (c[0] - detectlen) + c[1] * c[1] +
                               (c[2] - waterface) * (c[2] - waterface));
        if (dis < mindis) {
            mindis = dis;
            innerid = mesh.regions[i];
        }
    }
    TiGER::deleteFaces(mesh, innerid);
}

void init_bclist(const TiGER::SurfaceMesh &mesh, std::vector<int> &bclist, const bool &halfmodel)
{
    int maxfaceid = -1;
    for (int i = 0; i < mesh.regions.size(); i++) {
        if (mesh.regions[i] > maxfaceid) {
            maxfaceid = mesh.regions[i];
        }
    }
    double minsumx = std::numeric_limits<double>::max();
    double minsumy = std::numeric_limits<double>::max();
    int xid = -1;
    int yid = -1;
    for (int i = 0; i < mesh.tris.size(); i++) {
        std::array<int, 3> id = mesh.tris[i];
        double sumx = mesh.coords[id[0]][0] + mesh.coords[id[1]][0] + mesh.coords[id[2]][0];
        double sumy = mesh.coords[id[0]][1] + mesh.coords[id[1]][1] + mesh.coords[id[2]][1];
        if (sumx < minsumx) {
            minsumx = sumx;
            xid = i;
        }
        if (sumy < minsumy) {
            minsumy = sumy;
            yid = i;
        }
    }
    bclist.emplace_back(mesh.regions[xid]);
    if (halfmodel) {
        bclist.emplace_back(maxfaceid);
    } else {
        bclist.emplace_back(mesh.regions[yid]);
    }
    for (int i = maxfaceid - 1; i >= maxfaceid - 6; i--) {
        if (i != mesh.regions[xid] && i != mesh.regions[yid]) {
            bclist.emplace_back(i);
        }
    }
}

void add_bc(TiGER::SurfaceMesh &mesh, const std::vector<int> &bclist, const bool &halfmodel)
{
    int maxfaceid = -1;
    for (int i = 0; i < mesh.attribute_cell_int.size(); i++) {
        if (mesh.attribute_cell_int[i] > maxfaceid) {
            maxfaceid = mesh.attribute_cell_int[i];
        }
    }
    for (int i = 0; i <= maxfaceid; i++) {
        mesh.bc.add_entity_to_boundary(i, TiGER::Wall, "wall");
    }
    mesh.bc.add_entity_to_boundary(bclist[0], TiGER::Outlet, "Pressure Outlet"); // DegeneratePoint
    if (halfmodel) {
        mesh.bc.add_entity_to_boundary(bclist[1],
                                       TiGER::SymmetryPlane,
                                       "Symmetry Plane");                          // UserDefined
    } else {
        mesh.bc.add_entity_to_boundary(bclist[1], TiGER::Inlet, "Velocity Inlet"); // DegenerateLine
    }
    for (int i = 2; i < 6; i++) {
        mesh.bc.add_entity_to_boundary(bclist[i], TiGER::Inlet, "Velocity Inlet");
    }
}

struct Args_ship {
    std::string geo_filepath;
    bool half_model;
    std::array<std::array<double, 3>, 2> bbox_corner;
    double maxsize;
    int number_of_layer;
    double step_length_layer;
    double ratio_layer;
    TiGER::SizingManager sizingmanager;
    TiGER::SizingFunction size_field;
};

void loadParametersFromYAML(const std::string &filename, Args_ship &args)
{
    // 加载船舶配置
    auto loadedShip = LoadFromYAML(filename);
    if (auto shipLoaded = dynamic_cast<ShipArgs *>(loadedShip.get())) {
        args.geo_filepath = shipLoaded->path;
        args.half_model = shipLoaded->halfModel;
        args.bbox_corner = {
            {{shipLoaded->bbox.p0[0], shipLoaded->bbox.p0[1], shipLoaded->bbox.p0[2]},
             {shipLoaded->bbox.p1[0], shipLoaded->bbox.p1[1], shipLoaded->bbox.p1[2]}}
        };

        args.maxsize = shipLoaded->global.hmax;
        args.number_of_layer = shipLoaded->blConfig.layerNumber;
        args.step_length_layer = shipLoaded->blConfig.firstLayerLength;
        args.ratio_layer = shipLoaded->blConfig.growthRatio;
          
        for (const auto &triSource : shipLoaded->sourceConfig.triangleSources) {
            std::array<std::array<double, 3>, 3> tri = {};
            for (int i = 0; i < 3; i++) {
                tri[i][0] = triSource.p0[0];
                tri[i][1] = triSource.p1[1];
                tri[i][2] = triSource.p2[1];
            }
            TiGER::TriangleSourceParameters args_tri;
            args_tri.setsizef_xyz(tri);
            args_tri.setsizef_sizing_value(triSource.size);
            args_tri.setsizef_beta(triSource.growthRatio);
            auto triPointer = TiGER::SizingFunc::initSource(args_tri);
            //尺寸场载入
            TiGER::SizingFunc::addSizingHandler(triPointer, args.sizingmanager);

            // TiGER::size_field::addTriangleSource(tri, args_tri, args.sizingmanager);
        }

        for (const auto &cubicSource : shipLoaded->sourceConfig.cubicSources) {
            std::array<std::array<double, 3>, 8> cub = {
                {{cubicSource.p0[0], cubicSource.p0[1], cubicSource.p0[2]},
                 {cubicSource.p1[0], cubicSource.p1[1], cubicSource.p1[2]},
                 {cubicSource.p2[0], cubicSource.p2[1], cubicSource.p2[2]},
                 {cubicSource.p3[0], cubicSource.p3[1], cubicSource.p3[2]},
                 {cubicSource.p4[0], cubicSource.p4[1], cubicSource.p4[2]},
                 {cubicSource.p5[0], cubicSource.p5[1], cubicSource.p5[2]},
                 {cubicSource.p6[0], cubicSource.p6[1], cubicSource.p6[2]},
                 {cubicSource.p7[0], cubicSource.p7[1], cubicSource.p7[2]}}
            };
            TiGER::CubicSourceParameters args_cub;
            args_cub.setsizef_xyz(cub);
            args_cub.setsizef_sizing_value(cubicSource.size);
            args_cub.setsizef_beta(cubicSource.growthRatio);
            auto cubicPointer = TiGER::SizingFunc::initSource(args_cub);
            //尺寸场载入
            TiGER::SizingFunc::addSizingHandler(cubicPointer, args.sizingmanager);
            // TiGER::size_field::addCubicSource(cub, args_cub, args.sizingmanager);
        }

        // for (const auto &pointSource : shipLoaded->sourceConfig.pointSources) {
        //     std::array<double, 3> pt = {pointSource.point[0], pointSource.point[1], pointSource.point[2]};
        //     TiGER::PointSourceParameters args_pt;
        //     args_pt.setsizef_xyz(pt);
        //     args_pt.setsizef_sizing_value(pointSource.size);
        //     args_pt.setsizef_beta(pointSource.growthRatio);
        //     auto pointPointer = TiGER::SizingFunc::initSource(args_pt);
        //     TiGER::SizingFunc::addSizingHandler(pointPointer, args.sizingmanager);
        // }

        // for (const auto &lineSource : shipLoaded->sourceConfig.lineSources) {
        //     std::array<std::array<double, 3>, 2> ln = {};
        //     ln[0] = {lineSource.start[0], lineSource.start[1], lineSource.start[2]};
        //     ln[1] = {lineSource.end[0], lineSource.end[1], lineSource.end[2]};
        //     TiGER::LineSourceParameters args_ln;
        //     args_ln.setsizef_xyz(ln);
        //     args_ln.setsizef_sizing_value(lineSource.size);
        //     args_ln.setsizef_beta(lineSource.growthRatio);
        //     auto linePointer = TiGER::SizingFunc::initSource(args_ln);
        //     TiGER::SizingFunc::addSizingHandler(linePointer, args.sizingmanager);
        // }

        args.size_field = [&args](const double &x, const double &y, const double &z) {
            //获取尺寸场值-通过注册在 sizingmanager 中的尺寸场源计算
            double size = TiGER::SizingFunc::getSizingValue(x, y, z, args.sizingmanager);
            return std::fmin(size, args.maxsize);
        };
        waterface = 89.84985;//shipLoaded->waterface;
    }
}
std::string load_file(const std::string& path)
{
    return path;
}
std::string args_filepath = load_file("../models/ship/ship_config.yaml");

void readGeometryFromFile(const std::string &filename,
                          Args_ship &shipArgs,
                          TiGER::Geometry &shipGeometry,
                          std::string &geoDirPath)
{
    loadParametersFromYAML(filename, shipArgs);
    std::string dirName, baseName, extension, fileName;
    TiGER::pathInfo(filename, dirName, baseName, extension, fileName);
    std::cout << "222" << std::endl;
    size_t pos = shipArgs.geo_filepath.find_last_of("/\\");
    geoDirPath = (pos == std::string::npos) ? "" : shipArgs.geo_filepath.substr(0, pos + 1);

    // 读几何
    TiGER::readModelParameters args_geometry;
    TiGER::readGeometry(dirName + "/" + shipArgs.geo_filepath, shipGeometry, args_geometry);
}

/**
 * @brief 生成船体非结构化表面网格
 * 
 * 该函数是船舶网格生成流程的核心步骤之一，负责从 CAD 几何模型生成高质量的三角形表面网格。
 * 主要流程包括：
 * 1. 添加计算域包围盒
 * 2. 生成 STL 粗网格作为背景网格
 * 3. 根据配置参数使用 AFT (Advancing Front Technique) 或直接使用 STL 网格
 * 4. 处理对称面（半模情况）
 * 5. 添加自由液面（水平面）
 * 6. 提取特征边并进行网格修复
 * 
 * @param[in,out] shipGeometry    船体几何模型（会被添加包围盒）
 * @param[in]     shipArgs        船舶网格配置参数（包含尺寸场、边界层参数等）
 * @param[in]     useAFT          是否使用 AFT 算法生成表面网格（true=高质量但慢，false=快速但质量一般）
 * @param[out]    shipSurfaceMesh 输出的最终表面网格
 * @param[in]     geoDirPath      几何文件所在目录路径（用于保存中间结果）
 * @param[out]    shipSTLMesh     输出的 STL 背景网格（用于后续标记边界条件）
 * @param[out]    bcList          边界条件列表（记录各边界面的 ID）
 */
void generateUnstructSurfaceMesh(TiGER::Geometry &shipGeometry,
                                 const Args_ship &shipArgs,
                                 const bool &useAFT,
                                 TiGER::SurfaceMesh &shipSurfaceMesh,
                                 const std::string &geoDirPath,
                                 TiGER::SurfaceMesh &shipSTLMesh,
                                 std::vector<int> &bcList)
{
    // ============================================================
    // 步骤 1: 添加计算域包围盒
    // ============================================================
    // 将配置文件中定义的六面体包围盒（远场边界）添加到船体几何模型中
    // 这样可以确保网格生成覆盖整个计算域
    
    add_bounding_box(shipGeometry, shipArgs.bbox_corner);

    // ============================================================
    // 步骤 2: 生成 STL 离散背景网格
    // ============================================================
    // 使用镶嵌（Tessellation）算法将 CAD 曲面离散化为三角形网格
    // 这个粗网格作为后续 AFT 算法的参考背景
    TiGER::generateStlParameters args_stl;
    args_stl.setAngle(1);           // 法向量角度偏差容差（度）
    args_stl.setDeflection(0.0002); // 弦高偏差（控制网格密度）
    // 生成STL网格并不需要用背景网格尺寸场？
    TiGER::tessellateGeometry(shipGeometry, shipSTLMesh, args_stl);

    // ============================================================
    // 步骤 3: 处理半模对称面（如果启用）
    // ============================================================
    // 对于对称船型（左右对称），只需要计算一半可以节省计算量
    // 这里在 Y=0 平面上添加一个对称面网格
    if (shipArgs.half_model) {
        add_symmetry_surface(shipSTLMesh, 0, false);
    }
    // ============================================================
    // 步骤 4: 初始化边界条件列表
    // ============================================================
    // 识别并记录各个边界面的 ID（入口、出口、对称面等）
    // bcList 用于后续在 CGNS 文件中标记边界条件类型
    init_bclist(shipSTLMesh, bcList, shipArgs.half_model);

#if ENABLE_VTK_OUTPUT
    TiGER::LineMesh lines1;
    TiGER::writeMesh("../models/ship/ship_stl.vtk", shipSTLMesh);
#endif

    // ============================================================
    // 步骤 5: 生成船体高质量表面网格
    // ============================================================
    if (useAFT) {
        // ---- 方法 A: 使用 AFT (Advancing Front Technique) 算法 ----
        // 这是推荐的高质量网格生成方法，会根据尺寸场自适应加密
        std::vector<TiGER::LineMesh> linemesh_ship;
        TiGER::CurveParameters args_linemesh;
        linemesh_ship.resize(shipGeometry.curves_.size());
        // ------------------ 曲线离散 (Grid1D_Legacy) ------------------
        // 对每条 CAD 曲线调用 Grid1D_Legacy（这里为 PCurve_LGrid_Legacy）
        // 输入：
        //   - curve: shipGeometry.curves_[i]（待离散的曲线几何对象）
        //   - args_linemesh: 控制离散参数（如采样策略等）
        //   - shipArgs.size_field: 尺寸场函数，返回每个位置的目标网格尺寸
        // 输出：
        //   - linemesh_ship[i].segments / coord 等字段，表示离散后的线网格
        // 这些离散后的线网格将作为下一步曲面离散的 boundary_segments 输入。
        for (int i = 0; i < shipGeometry.curves_.size(); i++) {
            TiGER::discretize_curve::PCurve_LGrid_Legacy(shipGeometry.curves_[i],
                                                   shipArgs.size_field,
                                                   args_linemesh,
                                                   linemesh_ship[i]);
        }

        std::vector<std::vector<TiGER::LineMesh>> surface_boundary;
        surface_boundary.resize(shipGeometry.surfaces_.size());
        for (int i = 0; i < shipGeometry.topo_surf_to_curves_.size(); i++) {
            for (int j = 0; j < shipGeometry.topo_surf_to_curves_[i].size(); j++) {
                surface_boundary[i].emplace_back(
                    linemesh_ship[shipGeometry.topo_surf_to_curves_[i][j]]);
            }
        }
        std::vector<TiGER::SurfaceMesh> surface_mesh(shipGeometry.surfaces_.size());
        TiGER::IsotropicSurfaceParametersTri args_surfacemesh;
        args_surfacemesh.setgrid2d_mUserSpecifiedMaxEdgeLen(5000);
        args_surfacemesh.setgrid2d_Savepath(load_file(geoDirPath));
        // ------------------ 曲面离散 (PSurf_TGrid_AFT) ------------------
        // 对每个曲面使用 AFT 算法进行离散化
        // 输入：
        //   - shipGeometry.surfaces_[i]: 曲面几何对象
        //   - surface_boundary[i]: 来自上一步的 boundary_segments（线网格）
        //   - args_surfacemesh / iso_args: 控制参数（如 grid2d_mUserSpecifiedMaxEdgeLen）
        //   - shipArgs.size_field: 尺寸场函数，控制不同位置的网格密度
        // 输出：
        //   - surface_mesh[i]: 生成的三角形表面网格（独立网格）
        for (int i = 0; i < surface_boundary.size(); i++) {
            std::cout << "face id = " << i << std::endl;
            TiGER::discretize_surface::PSurf_TGrid_AFT(shipGeometry.surfaces_[i],
                                                            surface_boundary[i],
                                                            args_surfacemesh,
                                                            shipArgs.size_field,
                                                            surface_mesh[i]);
            std::cout << "face id = " << i << " end" << std::endl;
        }

        // ------------------ 合并表面网格 (mergeMesh) ------------------
        // 将上面生成的多个独立三角形网格合并为一个整体表面网格：
        //   输入： std::vector<TiGER::SurfaceMesh> surface_mesh（多个独立网格）
        //   输出： shipSurfaceMesh（合并后的统一表面网格）
        // 合并后可用于后续的重构、分割和体网格生成。
        TiGER::mergeMesh(surface_mesh, shipSurfaceMesh);

#if ENABLE_VTK_OUTPUT
        TiGER::writeMesh(+"../models/ship/ship_surfacemesh.vtk", shipSurfaceMesh);
#endif
    } else {
        shipSurfaceMesh = shipSTLMesh;
    }

    // ============================================================
    // 步骤 6: 处理对称面（半模精细化处理）
    // ============================================================
    if (shipArgs.half_model) {
        // 6.1: 添加对称面并细分（subdivision_times=7）
        // 在 Y=0 平面上生成一个细密的对称面网格，并将靠近对称面的点移动到 Y=0
        add_symmetry_surface(shipSurfaceMesh, 7, true);

#if ENABLE_VTK_OUTPUT
        TiGER::writeMesh("../models/ship/test_symmetry.vtk", shipSurfaceMesh);
#endif

        // 6.2: 修复和优化网格拓扑
        // 使用自动网格修复工具处理对称面和船体的交界处
        TiGER::SurfaceMesh surfacemesh_with_symmetryface;
        TiGER::TMeshSurfParameter args_autogrid;
        args_autogrid.settmesh_round(true);  // 启用四舍五入以提高鲁棒性
        args_autogrid.settmesh_eps(1e-7);    // 设置几何容差
        TiGER::discrete_geometry_repair::TGrid_Repair(shipSurfaceMesh,
                                                             args_autogrid,
                                                             surfacemesh_with_symmetryface);

        // 6.3: 清理冗余网格
        // 对网格面进行分类（根据法向量角度）
        TiGER::classifyFacets(surfacemesh_with_symmetryface, 15);
        // 删除对称面内侧多余的面（由于布尔运算可能产生）
        delete_inner_face(surfacemesh_with_symmetryface);
        // 删除悬挂的面（只有一条边与其他面相连的孤立面）
        TiGER::deleteHangingFaces(surfacemesh_with_symmetryface);

#if ENABLE_VTK_OUTPUT
        TiGER::writeMesh("../models/ship/test_symmetry_autogrid.vtk", surfacemesh_with_symmetryface);
#endif
        
        // 6.4: 提取半模
        // 沿 Y=0 对称面切割，只保留 Y≥0 的部分
        tigership_get_half_model(surfacemesh_with_symmetryface);
        TiGER::deleteHangingFaces(surfacemesh_with_symmetryface);
        TiGER::classifyFacets(surfacemesh_with_symmetryface, 3);

#if ENABLE_VTK_OUTPUT
        lines1.coord = surfacemesh_with_symmetryface.coords;
        TiGER::writeMesh("../models/ship/half_surface_mesh.vtk", surfacemesh_with_symmetryface);
#endif

        shipSurfaceMesh = surfacemesh_with_symmetryface;
    }

    // ============================================================
    // 步骤 7: 提取特征边信息
    // ============================================================
    // 识别几何特征边（如尖锐边缘、材料交界线）
    // 这些特征边在后续网格重构时需要被保留
    tigership_get_feature_edge(shipSurfaceMesh, shipArgs.half_model);

    std::vector<std::array<int, 2>> tmpLines;
    for (int i = 0; i < shipSurfaceMesh.edges.size(); i++) {
        std::array<int, 2> newlines = {shipSurfaceMesh.edges[i][0], shipSurfaceMesh.edges[i][1]};
        tmpLines.emplace_back(newlines);
    }

#if ENABLE_VTK_OUTPUT
    lines1.coord = shipSurfaceMesh.coords;  // 修复：确保 coord 总是被赋值
    lines1.segments = tmpLines;
    TiGER::writeMesh("../models/ship/lines1.vtk", lines1);
#endif
    // #if ENABLE_VTK_OUTPUT
    //     TiGER::writeLineVTK("./ship/lines1.vtk", m.Vertex, tmpLines); // 废弃接口
    // #endif

    // ============================================================
    // 步骤 8: 添加自由液面（水平面）
    // ============================================================
    // 在 Z = waterface 高度上添加一个矩形水平面网格
    // 该平面将计算域分为水上和水下两部分，用于后续生成边界层网格
    add_water_surface(shipSurfaceMesh, 7);  // subdivision_times=7，生成较密的水平面网格

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh(shipArgs.geo_filepath + "test.vtk", shipSurfaceMesh);
#endif

    // ============================================================
    // 步骤 9: 修复水平面与船体的连接
    // ============================================================
    TiGER::SurfaceMesh surfacemesh_with_watersurface;
    TiGER::TMeshSurfParameter args_autogrid;
    args_autogrid.settmesh_max_pass(0);  // 关闭多次迭代优化（只修复拓扑）
    args_autogrid.settmesh_eps(1e-7);    // 几何容差
    TiGER::discrete_geometry_repair::TGrid_Repair(shipSurfaceMesh,
                                                         args_autogrid,
                                                         surfacemesh_with_watersurface);

    // 9.1: 标记悬挂面
    // 找出所有只有部分边与其他面相连的"悬挂面"（这些通常是网格缺陷）
    find_hanging_face(surfacemesh_with_watersurface);
#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/test_with_hangingface.vtk",
                     surfacemesh_with_watersurface,
                     "hangingface");
#endif

    // 9.2: 删除悬挂面
    TiGER::deleteHangingFaces(surfacemesh_with_watersurface);

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/test_without_hangingface.vtk", surfacemesh_with_watersurface);
#endif

    // ============================================================
    // 步骤 10: 最终特征边提取
    // ============================================================
    // 重新提取所有特征边（包括水平面与船体的交线）
    TiGER::getFeatureEdges(surfacemesh_with_watersurface);

    // 保存特征边信息（用于调试和可视化）
    tmpLines.clear();
    for (int i = 0; i < surfacemesh_with_watersurface.edges.size(); i++) {
        std::array<int, 2> newlines = {surfacemesh_with_watersurface.edges[i][0],
                                       surfacemesh_with_watersurface.edges[i][1]};
        tmpLines.emplace_back(newlines);
    }
    
    // 将最终处理好的网格赋值给输出参数
    shipSurfaceMesh = surfacemesh_with_watersurface;

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/lines2.vtk", lines1);
#endif
}

void reMesh(TiGER::SurfaceMesh &shipSurfaceMesh, const Args_ship &shipArgs)
{
    // 重新三角网格化
    std::vector<std::vector<int>> constrained_edge_remesh;
    std::vector<std::vector<int>> conformaing_edge_remesh;
    for (int i = 0; i < shipSurfaceMesh.edges.size(); i++) {
        std::vector<int> temp_edge = {shipSurfaceMesh.edges[i][0], shipSurfaceMesh.edges[i][1]};
        conformaing_edge_remesh.emplace_back(temp_edge);
    }

    TiGER::TMeshSurfRemeshParameter args_remesh;
    args_remesh.settremesh_b_extern_sizefield(true);
    args_remesh.settremesh_eps(1e-5);
    args_remesh.settremesh_feature_angle_(180);
    args_remesh.settremesh_split_num(2);
    args_remesh.settremesh_max_pass(10);
    args_remesh.size_function = shipArgs.size_field;
    args_remesh.conformal_edge = conformaing_edge_remesh;
    args_remesh.constrained_edge = constrained_edge_remesh;

    TiGER::SurfaceMesh surfmesh_out_remesh;
    std::vector<std::vector<int>> constrained_edge_out_remesh;
    TiGER::discretize_surface_remesh::TGrid_Opt(shipSurfaceMesh,
                                                     args_remesh,
                                                     surfmesh_out_remesh);

    TiGER::classifyFacets(surfmesh_out_remesh, 15);
    if (!shipArgs.half_model) {
        delete_inner_face(surfmesh_out_remesh);
    }
    shipSurfaceMesh = surfmesh_out_remesh;

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/test_remesh.vtk", surfmesh_out_remesh, "faceid");
#endif
}

void generateBoundaryMesh(TiGER::SurfaceMesh &shipSurfacemesh,
                          const std::string &geoDirPath,
                          TiGER::SurfaceMesh &shipSurfaceMeshUp,
                          TiGER::SurfaceMesh &shipSurfaceMeshDown)
{
    // 分割表面网格为水平面上下两部分
    int count_v_z0;
    std::unordered_map<int, int> v_out_up, v_out_down;
    std::vector<int> vout_up_or_down;
    tigership_dividemesh(shipSurfacemesh,
                         shipSurfaceMeshUp,
                         shipSurfaceMeshDown,
                         count_v_z0,
                         v_out_up,
                         v_out_down,
                         vout_up_or_down);
    TiGER::mergeElements(shipSurfaceMeshUp);
    TiGER::classifyFacets(shipSurfaceMeshUp, 3);

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/mesh_up.vtk", shipSurfaceMeshUp, "faceid");
#endif

    TiGER::classifyFacets(shipSurfaceMeshDown, 3);
    TiGER::mergeElements(shipSurfaceMeshDown);

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/mesh_down.vtk", shipSurfaceMeshDown, "faceid");
#endif
}

void generateTetMesh(Args_ship &shipArgs,
                     const std::string &geoDirPath,
                     TiGER::SurfaceMesh &shipSurfaceMeshUp,
                     TiGER::SurfaceMesh &shipSurfaceMeshDown,
                     TiGER::VolumeMesh &shipVolumeMesh)
{
    TiGER::VolumeMesh vmesh_up, vmesh_down;
    TiGER::BoundaryLayerParameters args_bdry;
    args_bdry.setvgrid_step_length(shipArgs.step_length_layer);
    args_bdry.setvgrid_number_of_layer(shipArgs.number_of_layer);
    args_bdry.setvgrid_ratio(shipArgs.ratio_layer);
    args_bdry.setvgrid_multiple_normal(false);
    args_bdry.setvgrid_aniso_iso_blend(1);
    args_bdry.setvgrid_output_io(true);

    TiGER::TetrahedraParameters args_vmesh;

    std::vector<int> bdlist;

    // 生成水平面上体网格
    getbdlist(shipSurfaceMeshUp, bdlist);
    tigership_generate_volumne_mesh(load_file(geoDirPath),
                                    "up",
                                    bdlist,
                                    shipSurfaceMeshUp,
                                    args_bdry,
                                    args_vmesh,
                                    shipArgs.size_field,
                                    vmesh_up);

    // 生成水平面下体网格
    getbdlist(shipSurfaceMeshDown, bdlist);
    tigership_generate_volumne_mesh(load_file(geoDirPath),
                                    "down",
                                    bdlist,
                                    shipSurfaceMeshDown,
                                    args_bdry,
                                    args_vmesh,
                                    shipArgs.size_field,
                                    vmesh_down);

    // 合并水平面上下体网格
    std::vector<TiGER::VolumeMesh> volume_in;
    volume_in.emplace_back(vmesh_up);
    volume_in.emplace_back(vmesh_down);
    TiGER::mergeMesh(volume_in, shipVolumeMesh);

#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/vmesh_final.vtk", shipVolumeMesh);
#endif
}

// writeVolumeMeshToCGNS
// 功能：将最终体网格与其边界面写出为 CGNS 格式文件，并在写出前恢复面 ID 与添加边界条件。
// 参数说明：
// - shipVolumeMesh: (输入) 最终生成的体网格（四面体/棱柱等），函数从中提取边界三角形并与面 ID 一并写出到 CGNS。
// - shipSTLMesh: (输入) 参考表面网格（例如处理前的 STL/表面网格），包含原始的 region/face id，用于将体边界三角形恢复到原始面 id。
// - geoDirPath: (输入) 几何/工程目录路径，用于构造输出 CGNS 文件的路径（通过 load_file(geoDirPath) 组合）。
// - bcList: (输入) 边界条件索引列表，传入后会被 add_bc 用来在边界面上标注不同的边界类型（Wall、Symmetry、Farfield 等）。
// - shipArgs: (输入) 运行配置（包含 half_model 等标志），用于在添加边界条件时决定是否处理半模的对称面。
// 主要步骤：
// 1) 从体网格中提取外边界面（surface_boundary）。
// 2) 将参考表面网格的面 id（region）信息复制到 attribute 字段，并通过 markSurfaceMesh 将这些 id 投影/映射到从体网格提取的边界面上，恢复原始分区信息。
// 3) 可选地把边界面写成 VTK（便于可视化调试）。
// 4) 通过 add_bc 在边界面上打上边界条件标签（依据 bcList 与 half_model）。
// 5) 将带有面 id 与边界条件的边界面以及体网格一起写入 CGNS 文件，文件名为 load_file(geoDirPath) + "vmesh_final.cgns"。
// 6) 在测试场景下用 REQUIRE 断言体网格非空。
void writeVolumeMeshToCGNS(TiGER::VolumeMesh &shipVolumeMesh,
                           TiGER::SurfaceMesh &shipSTLMesh,
                           const std::string &geoDirPath,
                           std::vector<int> &bcList,
                           const Args_ship &shipArgs)
{
    // 步骤 1：从体网格中提取外表面（Boundary triangles）
    TiGER::SurfaceMesh surface_boundary;
    TiGER::extractSurfaceMesh(shipVolumeMesh, surface_boundary);
    std::cout << "finish get boundry" << std::endl;

    // 步骤 2：准备参考表面的面 id 信息，并把面 id 标注映射到提取出的边界面上
    // 先把参考表面的 region（面 id）保存到 attribute_cell_int 字段（以便 markSurfaceMesh 使用）
    shipSTLMesh.attribute_cell_int = shipSTLMesh.regions;
    // markSurfaceMesh 会尝试基于几何/拓扑把参考表面的面 id 赋给 surface_boundary 中对应的三角形
    //（匹配依赖于参考表面与体边界在位置/拓扑上的一致性）
    TiGER::markSurfaceMesh(shipSTLMesh, surface_boundary);
    std::cout << "finish recover surface id" << std::endl;

    // 步骤 3：可选 VTK 输出用于调试（打开 ENABLE_VTK_OUTPUT 可查看）
#if ENABLE_VTK_OUTPUT
    TiGER::writeMesh("../models/ship/boundary.vtk", surface_boundary);
#endif

    // 步骤 4：根据 bcList 和 half_model 给边界面添加边界条件标签（Wall/Symmetry/Farfield）
    // add_bc 会在 surface_boundary 上设置相应的 bc 字段/数组，供写 CGNS 时输出
    add_bc(surface_boundary, bcList, shipArgs.half_model);

    // 步骤 5：构造输出路径并写出 CGNS 文件
    std::string cgnsfilename = load_file(geoDirPath) + "vmesh_final.cgns";
    // writeCGNS 将 surface_boundary（面）、shipVolumeMesh（体）和关联属性写入单个 CGNS 文件
    writeCGNS(cgnsfilename, surface_boundary, shipVolumeMesh);

    // 步骤 6：测试断言与结束信息
    REQUIRE(shipVolumeMesh.tetras.size() > 0);
    std::cout << "tigership finish!" << std::endl;
}
