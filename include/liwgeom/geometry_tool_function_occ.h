#pragma once
#include "geometry_interface_occ.h"
#include "../src/module/LiWGeom/OCC/common/geometry_occ.h"

namespace TiGER {
    enum class EdgeLabel : uint8_t {
        Unknown = 0,
        Internal = 1,
        Boundary = 2
    };
    struct GraphNode {
        std::vector<TopoDS_Face> faces;
        double area_sum = 0.0;
        double perim_sum = 0.0;
    };

    struct GraphEdge {
        int u = -1, v = -1;    
        TopoDS_Edge E;         
        EdgeLabel label = EdgeLabel::Unknown;
        bool isSeam = false;   
        bool isManifold = true;
        double length = 0.0;  
        double dihedral = 0.0; 
        double weight = 0.0;   
    };

    struct PairHash {
        size_t operator()(const std::pair<int, int> &p) const noexcept
        {
            return (size_t)p.first * 1315423911u + (size_t)p.second;
        }
    };
    bool IsCylinderSurface(const BRepAdaptor_Surface &surfaceAdapter);
    bool IsSphereSurface(const BRepAdaptor_Surface &surfaceAdapter);
    bool IsBSplinePlane(const Handle(Geom_BSplineSurface) & bs, double tol = 1e-6);
    bool IsBSplineCylinder(const Handle(Geom_BSplineSurface) & bs, double tol = 1e-6);
    bool IsBSplineSphere(const Handle(Geom_BSplineSurface) & bs, double tol = 1e-6);
    double computeAngleRange(const TopoDS_Face &face);
    double calculateWireLengthWithGProp(const TopoDS_Wire &wire);
    bool haveCommonEndpoints(const TopoDS_Wire &wire1,
                             const TopoDS_Wire &wire2,
                             double tolerance = 1e-6);
    TopoDS_Wire mergeWires(const TopoDS_Wire &wire1, const TopoDS_Wire &wire2);
    bool sameEdge(const gp_Pnt &a1,
                  const gp_Pnt &a2,
                  const gp_Pnt &amid,
                  const gp_Pnt &b1,
                  const gp_Pnt &b2,
                  const gp_Pnt &bmid,
                  double tol = 1e-6);
    void repairGeometryImp(TiGER::Geometry &geo, TiGER::repairModelParameters &arg);
    void tessellateGeometryImp(const TiGER::Geometry &geo,
                               const TiGER::generateStlParameters &argl,
                               TiGER::SurfaceMesh &stl,
                               std::vector<std::vector<int>> &faceEdgeIds);
    void tessellateGeometryImp(const TiGER::Geometry &geo,
                               const TiGER::generateStlParameters &argl,
                               TiGER::SurfaceMesh &stl,
                               std::vector<TiGER::SurfaceMesh> &surfsOut,
                               std::vector<TiGER::LineMesh> &linesOut);
    void initDiscreteGeometryParaCurveImp(TiGER::DiscreteGeometryParaCurve &c,
                                       const TiGER::LineMesh &mesh);
    void initDiscreteGeometryParaSurfaceImp(TiGER::DiscreteGeometryParaSurface &s,
                                         const TiGER::SurfaceMesh &smesh);
    void initVGeometryCurveImp(TiGER::VGeometryCurve &VC,
                            std::shared_ptr<GeometryCurve> &base,
                            double u_first,
                            double u_last,
                            bool clamp_on = false,
                            double tol = 1e-6);
    void initVGeometryCurveImp(TiGER::VGeometryCurve &VC,
                            std::vector<std::shared_ptr<GeometryCurve>> &subCurves,
                            bool clamp_on,
                            double tol);
    int travelShape(const std::vector<TopoDS_Shape> &shapes, TiGER::Geometry &geometry);
    std::shared_ptr<TiGER::GeometryCurve> createGeometryCurve(
        std::vector<std::array<double, 3>> &pointsSet);
    std::shared_ptr<TiGER::GeometrySurface> createGeometrySurface(
        std::vector<std::shared_ptr<TiGER::GeometryCurve>> &curves,
        bool isCylinder = false);
    std::shared_ptr<TiGER::GeometrySurface> createGeometrySurface(
        TiGER::SurfaceMesh &surfMesh);
    std::array<double, 3> getNormalAtPoint(
        const std::shared_ptr<TiGER::GeometrySurface> &surf,
        const std::array<double, 3> &point);
    void cutFace(TiGER::Geometry &geom);

    // 虚几何初始化函数
    void initVGeometryCurve(TiGER::VGeometryCurve &VC,
                                      std::shared_ptr<GeometryCurve> &base,
                                      double u_first,
                                      double u_last,
                                      bool clamp_on = false,
                                      double tol = 1e-6);
    void initVGeometryCurve(TiGER::VGeometryCurve &VC,
                                      std::vector<std::shared_ptr<GeometryCurve>> &subCurves,
                                      bool clamp_on = false,
                                      double tol = 1e-6);
    void initVGeometrySurface(
        TiGER::VGeometrySurface &VS,
        const std::shared_ptr<GeometrySurface> &comp,
        const std::vector<std::shared_ptr<GeometrySurface>> &facesSet);
}

