#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

#include <Eigen/Dense>
#include <Eigen/Sparse>

#define MA_DECLARE_PROPERTY(TYPE, NAME, ...)                            \
public:                                                                 \
    [[nodiscard]] auto NAME() const -> const TYPE & { return NAME##_; } \
    auto NAME(const TYPE &value) -> decltype(*this) &                   \
    {                                                                   \
        NAME##_ = value;                                                \
        return *this;                                                   \
    }                                                                   \
    auto NAME(TYPE &&value) -> decltype(*this) &                        \
    {                                                                   \
        NAME##_ = std::move(value);                                     \
        return *this;                                                   \
    }                                                                   \
                                                                        \
private:                                                                \
    TYPE NAME##_

namespace TiGER {

// 仅面网格
class Tiger_API MeshComputer {
public:
    MeshComputer();
    MeshComputer(const TiGER::SurfaceMesh &surfMesh);

    void extractEdges(std::vector<std::array<int, 2>> &edges);
    void extractEdges(Eigen::MatrixX2i &E);
    void extractUniqueEdges(std::vector<std::array<int, 2>> &uedges);
    void extractUniqueEdges(Eigen::MatrixX2i &uE);

    double distance(int a, int b);
    bool areColinear(int a, int b, int c, double eps = 1E-8);
    bool isPointOnSegment(int p, int a, int b, double eps = 3E-3);
    double pointToSegmentDistance(int p, int a, int b);

    void centroids(Eigen::MatrixX3d &C);

    Eigen::Vector3d normal(int id);
    void normals(Eigen::MatrixX3d &N);

    double avgEdgeLength();

    void VVAdjacency(Eigen::SparseMatrix<int> &adj);
    void VVAdjacency01(Eigen::SparseMatrix<int> &adj);
    
    void VFAdjacency(std::vector<std::vector<int>> &vf);
    void VFAdjacency(std::vector<std::vector<int>> &vf, std::vector<std::vector<int>> &vfi);

    void FFAdjacency(std::vector<std::vector<std::vector<int>>> &ff);
    void FFAdjacency(std::vector<std::vector<std::vector<int>>> &ff,
                     std::vector<std::vector<std::vector<int>>> &ffi);

    int detectBoundaryEdges(std::vector<std::vector<int>> &edges);
    int detectBoundaryEdges(std::vector<std::array<int, 2>> &edges);
    int detectBoundaryEdges(Eigen::Matrix2Xi &E);

    int detectDuplicateVextex(std::vector<int> &marks, double eps = 1E-4);
    int detectDuplicateVextex(Eigen::VectorXi &M, double eps = 1E-4);

    int deleteDuplicateVextices(const std::vector<int> &marks);
    int deleteDuplicateVextices(const Eigen::VectorXi &M);
    int deleteDuplicateVextices(double eps = 1E-4);

private:
    MA_DECLARE_PROPERTY(Eigen::MatrixX3d, V);
    MA_DECLARE_PROPERTY(Eigen::MatrixX3i, F);
    MA_DECLARE_PROPERTY(Eigen::VectorXi, M);
};

} // namespace TiGER