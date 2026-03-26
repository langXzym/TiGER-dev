#ifndef _TIGER_POLYHEDRON_H_
#define _TIGER_POLYHEDRON_H_

#include <Eigen/Dense>
#include <vector>
#include <set>
#include <map>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <array>

struct VoroFace {
    int id;                         // 全局 face id（1-based 写 CGNS）
    std::vector<int> points;        // 点序（右手法则，指向 owner cell 外）
    // std::map<int, Eigen::Vector3d> pointCoords;

    int owner;                      // 拥有该面的 cell id
    int neighbor;                   // 相邻 cell id（-1 表示 boundary）
    int surface_id;                 // boundary id（internal face = -1）

    Eigen::Vector3d normal;        // 法向量（指向 owner cell 外）
    double area;

    bool is_visited = false;

    // 默认构造函数
    VoroFace() : id(0), owner(-1), neighbor(-1), surface_id(-1), area(0.0) {}

    VoroFace(int face_id, std::vector<int> points, int owner, int surface_id) : 
        id(face_id), points(points), owner(owner), neighbor(-1), surface_id(surface_id) {}

    VoroFace(std::vector<int> points, int surface_id) : 
        points(points), surface_id(surface_id) {}

    void setneighbor(int neighbor_cell_id) {
        neighbor = neighbor_cell_id;
    }

    int get_face_id() const {
        return id;
    }

    std::vector<int> get_points() const {
        return points;
    }
};

struct VoroCell {
    std::set<int> points;
    // std::map<int, Eigen::Vector3d> pointCoords;

    std::vector<int> faces; // 存 face id，方向由正负号表示
    // std::vector<VoroFace*> cell_faces;
    void addPolygon(const std::vector<int>& polygon, int face_id) {
        for(int point : polygon) {
            points.insert(point);
        }

        faces.push_back(face_id);
    }

    // void checkAndFixFaceWinding(const std::map<int, Eigen::Vector3d>& pointCoords);
};

struct polyMesh {
    std::vector<std::array<double, 3>> coords;
    std::vector<int> vertex_class;

    std::vector<VoroCell> cells;   // 体单元
    std::vector<VoroFace> faces;   // 全局面（NGON）

    int nBoundaryFaces() const {
        int c = 0;
        for (auto& f : faces)
            if (f.neighbor < 0) ++c;
        return c;
    }

    void addNULLFace(){
        this->faces.resize(0);
        VoroFace f(0, std::vector<int>(), -1, -1);
        faces.push_back(f);
    }

    void CheckAndFixFaceWinding();

    void CellCheckAndFixFaceWinding(int cell_index);

    Eigen::Vector3d calculatePolyhedronCentroid(int cell_index);

    void decomposeToTetrahedrons(int cell_index, 
        std::vector<std::tuple<Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d>>& tetrahedrons);

    Eigen::Vector3d calculateFaceCentroid(int face_index);

    Eigen::Vector3d calculateFaceNormal(int face_index);

    void check_fate_face();
};



#endif