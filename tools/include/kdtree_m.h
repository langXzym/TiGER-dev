#pragma once
extern "C"
{
#include "kdtree.h"
}
#include "common/definitions.h"
#include <Eigen/Dense>
namespace TiGER {
class Tiger_API KdTreeM {
public:
    kdtree *kdTree;
    kdres *res;

    KdTreeM(int dimension);
    ~KdTreeM();

    bool insert3DNode(Eigen::Vector3d &point, int id);
    std::vector<int> query3DNodeByDistance(Eigen::Vector3d &point, double dis);

    bool insert2DNode(Eigen::Vector2d &point, int id);
    std::vector<int> query2DNodeByDistance(Eigen::Vector2d &point, double dis);

    int nearest3DNode(Eigen::Vector3d &point, double &dis);
};
} // namespace TiGER
