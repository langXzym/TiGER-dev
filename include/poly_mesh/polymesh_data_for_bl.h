#ifndef _POLYMESH_DATA_BL_H_
#define _POLYMESH_DATA_BL_H_

#include "polymesh_data_struct.h"

struct PrimalBoundaryLayerMesh {
    std::vector<std::vector<std::array<int, 3>>> prisms_array;
    std::vector<std::vector<int>> point_list;
    std::map<int, int> point_to_index;

    std::vector<int> vertex_class;  // coords -> 其他点：0；边界面上的点：1；边界边上的点：2；角点：3
    std::vector<std::vector<int>> vertex_to_edges;
    std::vector<std::vector<int>> edge_to_tris;

    void initPointList();
};

struct DualPrimalMapping {
    std::map<int, int> dual_vertex_to_primal_vertex;
    std::map<int, std::array<int, 2>> dual_vertex_to_primal_edge;
    std::map<int, std::array<int, 3>> dual_vertex_to_primal_tri;
};


void surfMesh_build_edges(TiGER::SurfaceMesh& surfMesh, PrimalBoundaryLayerMesh& priMesh);    
//build vertex_to_edges, edge_to_tris

void getSurFacePoint(TiGER::SurfaceMesh& surfMesh, PrimalBoundaryLayerMesh& priMesh, 
    polyMesh& outMesh, PrimalDualMapping& pdmap);   // build primal_tri_to_dual_vertex

void getBoundaryEdgePoint(TiGER::SurfaceMesh& surfMesh, PrimalBoundaryLayerMesh& priMesh, 
    polyMesh& outMesh, PrimalDualMapping& pdmap);   // build primal_edge_to_dual_vertex

void getCorners(TiGER::SurfaceMesh& surfMesh, PrimalBoundaryLayerMesh& priMesh, 
    polyMesh& outMesh, PrimalDualMapping& pdmap);   // build vertex_class, primal_vertex_to_dual_vertex

void build_faces(TiGER::SurfaceMesh& surfMesh, PrimalBoundaryLayerMesh& priMesh, 
    PrimalDualMapping& pdmap, std::vector<VoroFace>& tempFaces);

void init_dual_primal_mapping(TiGER::SurfaceMesh& surfMesh, PrimalDualMapping& pdmap, DualPrimalMapping& dpmap);

void build_polyMesh(TiGER::SurfaceMesh& surfMesh, PrimalBoundaryLayerMesh& priMesh, 
    polyMesh& outMesh, DualPrimalMapping& dpmap, std::vector<VoroFace>& tempFaces);

#endif