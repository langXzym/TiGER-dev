#ifndef _POLYMESH_DATA_STRUCT_H_
#define _POLYMESH_DATA_STRUCT_H_

#include "../../include/tiger.h"
#include <fstream>
#include <string>
#include <vector>
#include <array>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <tuple>
#include <algorithm>
#include <set>
#include <cmath>
#include <limits>
#include <functional>
#include "Polyhedron.h"
#include "Center_point.h"

const double eps = 1e-12;

// 对偶点类型
enum DualVertexType {
    INTERIOR_VOLUME,  // 体单元中心
    BOUNDARY_FACE,    // 边界面中心
    BOUNDARY_EDGE,    // 边界边中点
    CORNER_VERTEX     // 边界角点
};


// 原始四面体网格
struct PrimalVolumeMesh {
    TiGER::VolumeMesh volMesh;    

    std::unordered_set<int> all_surf_point; // it -> coords
    std::vector<int> vertex_class;  // coords -> int 内部点：0；边界面上的点：1；边界边上的点：2；角点：3
    std::vector<std::vector<int>> vertex_to_edges;
    std::vector<std::vector<int>> vertex_to_surface_edges;
    std::vector<std::vector<int>> edge_to_tris;    
    std::vector<std::vector<int>> edge_to_surface_tris;    // 边→面连接
    std::vector<int> regions;       //tris -> region
    std::vector<std::array<int, 2>> tris_to_tetras; // 面→相邻四面体(-1表示边界)

};

void build_regions(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);
void build_regions1(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);
void build_all_surf_point(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);
void volMesh_build_tris(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);     //build tris_to_tetras
void volMesh_build_tetras(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);   //build tris_to_tetras
void volMesh_build_tris_to_tetras(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);   //build regions
void volMesh_build_edges(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);    
//build vertex_to_edges, edge_to_tris, vertex_to_surface_edges, edge_to_surface_tris
void mapSurfaceRegionsToVolumeMesh(TiGER::VolumeMesh& volMesh, const TiGER::VolumeMesh& surfMesh, PrimalVolumeMesh& priMesh);
//build regions
void fix_non_manifold_edge(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh);

// struct Polyhedron {
//     std::set<int> points;
//     std::vector<std::vector<int>> polygons;

//     void addPolygon(const std::vector<int>& polygon) {
//         polygons.push_back(polygon);
//         for(int point : polygon) {
//             points.insert(point);
//         }
//     }
// };

// struct SurfacePoly {
//     std::pair<int, int> dual_face;
//     int surface_id;
// };

// // 对偶网格（多面体网格）
// struct polyMesh {
//     // 顶点数据：原始实体中心点
//     std::vector<std::array<double, 3>> coords;
//     std::vector<int> vertex_class;     // ok

//     std::vector<Polyhedron> polyhedrons;

//     std::vector<SurfacePoly> surface_faces;
//     // 对偶网格拓扑
//     std::vector<std::vector<int>> polygons;
// };

// void CheckAndFixFaceWinding(polyMesh& outMesh);

struct PrimalDualMapping {
    // 指针引用
    const PrimalVolumeMesh* primal_mesh = nullptr;
    const polyMesh* dual_mesh = nullptr;
    
    // 原始实体 → 对偶实体映射
    std::vector<int> primal_vertex_to_dual_vertex;
    std::vector<int> primal_edge_to_dual_vertex;
    std::vector<int> primal_edge_to_dual_face;   
    std::vector<int> primal_tri_to_dual_vertex;
    std::vector<int> primal_tetra_to_dual_vertex;
    
};

void getInteriorVolumePoint(TiGER::VolumeMesh& volMesh, polyMesh& outMesh, PrimalDualMapping& pdmap);   // build primal_tetra_to_dual_vertex
void getBoundaryFacePoint(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh, 
    polyMesh& outMesh, PrimalDualMapping& pdmap);       // build primal_tri_to_dual_vertex
void getBoundaryEdgePoint(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh, 
    polyMesh& outMesh, PrimalDualMapping& pdmap);       // build primal_edge_to_dual_vertex
void getCorners(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh, 
    polyMesh& outMesh, PrimalDualMapping& pdmap);       // build vertex_class, primal_vertex_to_dual_vertex

void getInteriorVolumePoint1(TiGER::VolumeMesh& volMesh, polyMesh& outMesh, PrimalDualMapping& pdmap);
void getBoundaryFacePoint1(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh,
    polyMesh& outMesh, PrimalDualMapping& pdmap);

void build_polyMesh(TiGER::VolumeMesh& volMesh, PrimalVolumeMesh& priMesh, polyMesh& outMesh, PrimalDualMapping& pdmap);
void starShapedTest(const std::vector<std::array<double, 3>>& Center_points, polyMesh& outMesh, std::set<int>& badpoly);

std::vector<int> restorePolygon(const std::vector<std::array<int, 2>>& edges, int init_vertex);
std::vector<std::vector<int>> restorePolygons(const std::vector<std::array<int, 2>>& edges);

#endif