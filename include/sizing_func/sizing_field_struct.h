#pragma once
#include "../../tools/include/internal/bvh.hpp"
#include "../../tools/include/internal/kd_tree.hpp"
#include "./common/binary_tree.hpp"
#include "./sizing_func/sizing_field_parameters.h"
#include "pair_hash.hpp"
#include <array>
#include <memory>
#include <vector>
namespace TiGER {

class SizeField {
public:
    virtual double getsize(const double &x, const double &y, const double &z) = 0;
    virtual double getdistance(const double &x, const double &y, const double &z) = 0;

    void setValid() { this->valid = true; }
    void setInvalid() { this->valid = false; }
    bool ifValid() { return this->valid; }
    enum SizefieldType type;

private:
    bool valid = true;
};

struct SizingManager {
public:
    int combinetype = 0;
    std::vector<std::shared_ptr<SizeField>> sf;
    // 请通过TiGER::SizingFunc::getSizingValue()获得SizingManger在点P(x,y,z)处的尺寸值
    double getSizeAtPoint(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
class Functionsizefield : public TiGER::SizeField {
public:
    std::function<double(const double &, const double &, const double &)> Function;
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
class constsizefield : public TiGER::SizeField {
public:
    double size;
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
class PointSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::PointSourceParameters> args;
    PointSource(const std::shared_ptr<TiGER::PointSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getprojection(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
class LineSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::LineSourceParameters> args;
    LineSource(const std::shared_ptr<TiGER::LineSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getprojection(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
class TriangleSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::TriangleSourceParameters> args;
    TriangleSource(const std::shared_ptr<TiGER::TriangleSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
class CubicSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::CubicSourceParameters> args;
    CubicSource(const std::shared_ptr<TiGER::CubicSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

// Implemented, awaiting testing
// getsize函数缺少中心点到周长类型的判断
class CurveSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::CurveSourceParameters> args;
    std::vector<double> ratio;
    TiGER::BinaryTree<Eigen::Matrix3d> octree_;
    CurveSource(const std::shared_ptr<TiGER::CurveSourceParameters> params);
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class CircleSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::CircleSourceParameters> args;
    CircleSource(const std::shared_ptr<TiGER::CircleSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class PolygonSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::PolygonSourceParameters> args;
    PolygonSource(const std::shared_ptr<TiGER::PolygonSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class CylinderSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::CylinderSourceParameters> args;
    CylinderSource(const std::shared_ptr<TiGER::CylinderSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class SphereSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::SphereSourceParameters> args;
    SphereSource(const std::shared_ptr<TiGER::SphereSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class EllipsoidSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::EllipsoidSourceParameters> args;
    EllipsoidSource(const std::shared_ptr<TiGER::EllipsoidSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class PrismSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::PrismSourceParameters> args;
    PrismSource(const std::shared_ptr<TiGER::PrismSourceParameters> params)
        : args(params)
    {}
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class GeneralsSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::GeneralsSourceParameters> args;
    TiGER::BinaryTree<Eigen::Matrix3d> octree;
    GeneralsSource(const std::shared_ptr<TiGER::GeneralsSourceParameters> params);
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class BoundarySource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::BoundaryParameters> args;
    TiGER::BinaryTree<Eigen::Matrix3d> octree;
    std::vector<double> bary_space;
    std::vector<double> bary_recoup;
    BoundarySource(const std::shared_ptr<TiGER::BoundaryParameters> params);
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
};

class BackgroundSizefield : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::BackGroundParameters> args;
    TiGER::SurfaceMesh backgroundmesh;
    TiGER::BinaryTree<Eigen::Matrix3d> octree_;
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
    void smooth(const int &time);
    void exportSizeFieldToVTK(const std::string &filePath);
};

struct pointtt {
    int tris_id;
    double dist;
};

class BackgroundSource : public TiGER::SizeField {
public:
    std::shared_ptr<TiGER::BackGroundSourceParameters> args;
    TiGER::SurfaceMesh backgroundmesh_;
    TiGER::BinaryTree<Eigen::Matrix3d> octree_;
    TiGER::KDTree<Eigen::MatrixX3d> kdt_;
    std::unordered_map<std::pair<int, int>, std::vector<int>, pair_hash> edgeTable;
    BackgroundSource(const std::shared_ptr<TiGER::BackGroundSourceParameters> args);
    double getsize(const double &x, const double &y, const double &z);
    double getdistance(const double &x, const double &y, const double &z);
    void smooth(const int &time);
    void init();
    void exportSizeFieldToVTK(const std::string &filePath);
};

} // namespace TiGER
