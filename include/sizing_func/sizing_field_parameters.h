#pragma once
#include "common/mesh_data_struct.h"
#include "common/parameters.h"
#include "liwgeom/geometry_data_struct.h"
#include <array>

#include <Eigen/Dense>

#define BACKGROUND_PARAMS_SETTER(variableType, variableName, className, default_value) \
public:                                                                                \
    className &set##variableName(variableType value)                                   \
    {                                                                                  \
        this->variableName = value;                                                    \
        this->isHas##variableName = true;                                              \
        return *this;                                                                  \
    }                                                                                  \
                                                                                       \
    const variableType &get##variableName() const { return variableName; }             \
    DEFINE_SETTER(bool, isHas##variableName, className, false);                        \
                                                                                       \
protected:                                                                             \
    variableType variableName = default_value;

namespace TiGER {

using SizingFunction = std::function<double(const double &, const double &, const double &)>;
using CurvatureFunction =
    std::function<double(const double &, const double &, const double &)>; // Ӧ��ʵ����liwgeom��

enum SizefieldType {
    Point,
    Line,
    Triangle,
    Cubic,
    Curve,
    Circle,
    Cylinder,
    Sphere,
    Prism,
    Polygon,
    Ellipsoid,
    Boundary,
    Generals,
    Function,
    Backgroundmesh,
    Background
};
struct BackGroundParameters : public APIPara {
    DEFINE_SETTER(SurfaceMesh, sizef_backgrondmesh, BackGroundParameters, SurfaceMesh());
    DEFINE_SETTER(Geometry, sizef_geo, BackGroundParameters, Geometry());
    DEFINE_SETTER(double, sizef_hmax, BackGroundParameters, -1);
    DEFINE_SETTER(double, sizef_hmin, BackGroundParameters, -1);

    DEFINE_SETTER(double, sizef_theta, BackGroundParameters, 0.1);
    DEFINE_SETTER(double, sizef_beta, BackGroundParameters, 1.2);

    DEFINE_SETTER(double, sizef_proximity, BackGroundParameters, 2);

    DEFINE_SETTER(int, SourceType, BackGroundParameters, Backgroundmesh);
};

struct SourceParameters : public APIPara {
    DEFINE_SETTER(int, sizef_version, SourceParameters, 0);
    DEFINE_SETTER(int, SourceType, SourceParameters, Point);

    // version=0
    DEFINE_SETTER(double, sizef_beta, SourceParameters, 1.2);
    DEFINE_SETTER(double, sizef_sizing_value, SourceParameters, 1);

    // version=1
    DEFINE_SETTER(double, sizef_beginSpacing, SourceParameters, 0.5);
    DEFINE_SETTER(double, sizef_endSpacing, SourceParameters, 0.5);
    DEFINE_SETTER(double, sizef_beginDecay, SourceParameters, 0.5);
    DEFINE_SETTER(double, sizef_endDecay, SourceParameters, 0.5);
    DEFINE_SETTER(int, sizef_spacingtype, SourceParameters, 0);
};

struct FunctionsizefieldParameters : SourceParameters {
    DEFINE_SETTER(SizingFunction, sizef_function, FunctionsizefieldParameters, SizingFunction());
};

struct PointSourceParameters : SourceParameters {
    using sobj = std::array<double, 3>;
    DEFINE_SETTER(sobj, sizef_xyz, PointSourceParameters, sobj());
};
struct LineSourceParameters : public SourceParameters {
    using sobj = std::array<std::array<double, 3>, 2>;
    DEFINE_SETTER(sobj, sizef_xyz, LineSourceParameters, sobj());
};
struct TriangleSourceParameters : public SourceParameters {
    using sobj = std::array<std::array<double, 3>, 3>;
    DEFINE_SETTER(sobj, sizef_xyz, TriangleSourceParameters, sobj());
};
struct CubicSourceParameters : public SourceParameters {
    using sobj = std::array<std::array<double, 3>, 8>;
    DEFINE_SETTER(sobj, sizef_xyz, CubicSourceParameters, sobj());
};

struct CurveSourceParameters : public SourceParameters {
    using sobj = std::vector<std::array<double, 3>>;
    DEFINE_SETTER(sobj, sizef_xyz, CurveSourceParameters, sobj());
};

struct CircleSourceParameters : public SourceParameters {
    using sobj = std::array<double, 3>;
    DEFINE_SETTER(sobj, sizef_xyz, CircleSourceParameters, sobj());

    using robj = std::array<double, 1>;
    DEFINE_SETTER(robj, radius, CircleSourceParameters, robj());

    using nobj = std::array<double, 3>;
    DEFINE_SETTER(nobj, normal, CircleSourceParameters, nobj());
};

struct PolygonSourceParameters : public SourceParameters {
    using sobj = std::vector<std::array<double, 3>>;
    DEFINE_SETTER(sobj, sizef_xyz, PolygonSourceParameters, sobj());
};

struct CylinderSourceParameters : public SourceParameters {
    using sobj = std::array<std::array<double, 3>, 2>;
    DEFINE_SETTER(sobj, sizef_xyz, CylinderSourceParameters, sobj());

    using robj = std::array<double, 2>;
    DEFINE_SETTER(robj, sizef_radius, CylinderSourceParameters, robj());
};
struct SphereSourceParameters : public SourceParameters {
    using sobj = std::array<double, 3>;
    DEFINE_SETTER(sobj, sizef_xyz, SphereSourceParameters, sobj());

    using robj = std::array<double, 1>;
    DEFINE_SETTER(robj, sizef_radius, SphereSourceParameters, robj());
};

struct EllipsoidSourceParameters : public SourceParameters {
    using sobj = std::array<double, 3>;
    DEFINE_SETTER(sobj, sizef_xyz, EllipsoidSourceParameters, sobj());

    using robj = std::array<double, 3>;
    DEFINE_SETTER(robj, sizef_radius, EllipsoidSourceParameters, robj());

    using rotobj = Eigen::Matrix3d;
    DEFINE_SETTER(rotobj, sizef_rotation, EllipsoidSourceParameters, rotobj());

    using transobj = Eigen::Matrix3d;
    DEFINE_SETTER(transobj, sizef_Trans, EllipsoidSourceParameters, transobj());
};

struct PrismSourceParameters : public SourceParameters {
    using sobj = std::array<std::vector<std::array<double, 3>>, 2>;
    DEFINE_SETTER(sobj, sizef_xyz, PrismSourceParameters, sobj());
};

struct BoundaryParameters : public SourceParameters {
    DEFINE_SETTER(double, sizef_bkgSpacing, BoundaryParameters, 0);
    DEFINE_SETTER(double, sizef_Decay, BoundaryParameters, 0.5);

    DEFINE_SETTER(double, sizef_combinetype, BoundaryParameters, 0);
    DEFINE_SETTER(SurfaceMesh, sizef_stl, BoundaryParameters, SurfaceMesh());
};
struct GeneralsSourceParameters : public SourceParameters {
    DEFINE_SETTER(SurfaceMesh, sizef_stl, GeneralsSourceParameters, SurfaceMesh());
    DEFINE_SETTER(int, SourceType, GeneralsSourceParameters, Generals);
};

class BackGroundSourceParameters : public SourceParameters {
public:
    enum class curvatureType {
        DEFAULT,
        // CONTINUOUS_GEOMETRY,
        CONTINUOUS_FUNCTION_CALLBACK,
        CURVATURE_RESULTS,
        DISCRETE_ANGLE,
        DISCRETE_VORONOI,
    };
    enum class featureEdgeType {
        DEFAULET,
        FEATURE_EDGE_RESULTS,
        GEOMETRY_PROJECTION,
        DISCRETE_REGIONS,
        DISCRETE_COMPUTATION,
    };

    DEFINE_SETTER(int, SourceType, BackGroundSourceParameters, Background);
    DEFINE_SETTER(double, sizef_hmax, BackGroundSourceParameters, -1);
    DEFINE_SETTER(double, sizef_hmin, BackGroundSourceParameters, -1);
    DEFINE_SETTER(double, sizef_curvature, BackGroundSourceParameters, 0.1);
    DEFINE_SETTER(double, sizef_beta, BackGroundSourceParameters, 1.2);
    DEFINE_SETTER(double, sizef_proximity, BackGroundSourceParameters, 2);
    DEFINE_SETTER(double, sizef_decay, BackGroundSourceParameters, 0.2);// decay > 0
    DEFINE_SETTER(bool, sizef_isIteration, BackGroundSourceParameters, false);
    DEFINE_SETTER(int, optimize_level, BackGroundSourceParameters, 2);
    DEFINE_SETTER(bool, sizef_isCalculateProximity, BackGroundSourceParameters, false);
    DEFINE_SETTER(bool, sizef_isAdaptiveRefinement, BackGroundSourceParameters, true);
    DEFINE_SETTER(bool, sizef_isSmooth, BackGroundSourceParameters, true);
    DEFINE_SETTER(curvatureType,
                  sizef_curvature_type,
                  BackGroundSourceParameters,
                  curvatureType::DISCRETE_VORONOI);
    DEFINE_SETTER(featureEdgeType,
                  sizef_feature_edge_type,
                  BackGroundSourceParameters,
                  featureEdgeType::DISCRETE_REGIONS);
    DEFINE_SETTER(SurfaceMesh, sizef_backgrondmesh, BackGroundSourceParameters, SurfaceMesh());

    BACKGROUND_PARAMS_SETTER(Geometry, sizef_geo, BackGroundSourceParameters, Geometry());

    // curvature
    // BACKGROUND_PARAMS_SETTER(Geometry, sizef_geo, BackGroundSourceParameters, Geometry()); //
    BACKGROUND_PARAMS_SETTER(CurvatureFunction,
                             sizef_curvature_function,
                             BackGroundSourceParameters,
                             nullptr);
    /*BACKGROUND_PARAMS_SETTER(double,
                             sizef_discrete_angle_eps,
                             BackGroundSourceParameters,
                             1e-4);
    BACKGROUND_PARAMS_SETTER(double,
                             sizef_discrete_voronoi_degree,
                             BackGroundSourceParameters,
                             10);*/
    BACKGROUND_PARAMS_SETTER(std::vector<double>,
                             sizef_point_curvature_array,
                             BackGroundSourceParameters,
                             {});

    // feature edge
    using sobj = std::vector<std::pair<int, int>>;
    BACKGROUND_PARAMS_SETTER(sobj, sizef_feature_edge, BackGroundSourceParameters, {});
    BACKGROUND_PARAMS_SETTER(std::vector<int>,
                             sizef_backgroundmesh_regions,
                             BackGroundSourceParameters,
                             {});

    BACKGROUND_PARAMS_SETTER(std::vector<TiGER::LineMesh>,
                             sizef_extern_linemeshs,
                             BackGroundSourceParameters,
                             {});

    BACKGROUND_PARAMS_SETTER(std::vector<std::vector<int>>,
                             sizef_extern_geom_curves_to_surfaces,
                             BackGroundSourceParameters,
                             {});
};

using BkgFeatureEdge = BackGroundSourceParameters::featureEdgeType;
using Bkgcurvature = BackGroundSourceParameters::curvatureType;

} // namespace TiGER
