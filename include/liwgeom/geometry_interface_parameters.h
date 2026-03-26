#pragma once
#ifndef _READ_MODEL_H_
#define _READ_MODEL_H_
#include "../common/parameters.h"
#include <sstream>
#include <vector>

#define M_PI 3.14159265358979323846
using Vec3 = std::array<double, 3>;

namespace TiGER {

struct readModelParameters : public APIPara {
public:
    readModelParameters()
    {};
    DEFINE_SETTER(bool, getname_flag, readModelParameters, false);
    DEFINE_SETTER(bool, bool_flag, readModelParameters, true);
    DEFINE_SETTER(bool, divideclosed_flag, readModelParameters, true);
    DEFINE_SETTER(bool, combinesolid_flag, readModelParameters, false);
    DEFINE_SETTER(int, heal, readModelParameters, 1);
    DEFINE_SETTER(int, bool_para, readModelParameters, 1);
};

struct generateStlParameters : public APIPara {
public:
    generateStlParameters()
        : Deflection(0.001)
        , Angle(3.14159)
        , Relative(true)
        , InParallel(true)
        , MinSize(1e-7)
        , InternalVerticesMode(true)
        , ControlSurfaceDeflection(true)
        , MergeTolerance (1e-6){};
    DEFINE_SETTER(double, Deflection, generateStlParameters, 0.001);
    DEFINE_SETTER(double, Angle, generateStlParameters, 3.14159); // 离散线段两端点切线夹角
    DEFINE_SETTER(double, MinSize, generateStlParameters, 1e-7);
    DEFINE_SETTER(bool, Relative, generateStlParameters, true);
    DEFINE_SETTER(bool, InParallel, generateStlParameters, true);
    DEFINE_SETTER(bool, InternalVerticesMode, generateStlParameters, true);
    DEFINE_SETTER(bool, ControlSurfaceDeflection, generateStlParameters, true);
    DEFINE_SETTER(bool, MergeTolerance, generateStlParameters, 1e-6);
};

struct generateStlDTParameters : public APIPara {
public:
    generateStlDTParameters()
        : Deflection(0.001)
        , Angle(5)
        , Layer(3)
        , holeLayer({})
        , sizealpha(0.7)
        , demension(10)
        , delta(0.1)
        , initU(15)
        , initV(15) {};
    DEFINE_SETTER(double, Deflection, generateStlDTParameters, 0.001);
    DEFINE_SETTER(double, Angle, generateStlDTParameters, 5);
    DEFINE_SETTER(int, Layer, generateStlDTParameters, 3);
    DEFINE_SETTER(std::vector<int>, holeLayer, generateStlDTParameters, {});
    DEFINE_SETTER(double, sizealpha, generateStlDTParameters, 0.7);
    DEFINE_SETTER(int, demension, generateStlDTParameters, 10);
    DEFINE_SETTER(double, delta, generateStlDTParameters, 0.1);
    DEFINE_SETTER(int, initU, generateStlDTParameters, 15);
    DEFINE_SETTER(int, initV, generateStlDTParameters, 15);
};

struct CurveBParameters : public APIPara {
public:
    CurveBParameters()
        : Deflection(0.001)
        , Angle(5)
        , Layer(5) {};
    DEFINE_SETTER(double, Deflection, CurveBParameters, 0.001);
    DEFINE_SETTER(double, Angle, CurveBParameters, 5);
    DEFINE_SETTER(int, Layer, CurveBParameters, 5);
};

struct MergeParams : public APIPara
{
    // 可合并的条件：1.面积小于给定阈值，2.公共边长度小于给定阈值，3.两个共边曲面的二面角小于阈值，4.与相邻曲线夹角小于阈值
    double Amin = 1e-6;                  //  面积阈值
    double Amax = 1.0;
    double Lmin = 1e-3;                  //  公共边长度阈值
    double ThetaMin = 30.0*M_PI/180.0; //  近似共面的二面角阈值(弧度)
    double tolVertex = 1e-7;             // 顶点共点判定容差
    double NearLenMin = 1;               // 判“内部”的全局阈值
    double AdjAngleMin = 160.0*M_PI/180.0;
    //  “不可合并”三个示例阈值
    bool TreatBoundaryEdgeAsBoundary = true; // 开口边→BOUNDARY
    bool TreatNonManifoldAsBoundary = true;  // 非流形边(>=3面)→BOUNDARY
    //  权重的系数
    double wAreaInv = 0.6;  // 小总面积优先
    double wLenInv = 0.2;   // 短公共边优先
    double wCoPlanar = 0.2; // 越共面权重越大
    double eps = 1e-12;

    double AlphaMin = 20 * M_PI / 180.0; // 规则(2)：二面角上限 α_max（大于则禁止合并）
    int NFanSamplesU = 3;    // 每个面的采样点数（U方向）
    int NFanSamplesV = 3;    // 每个面的采样点数（V方向）
    double normalTol = 1e-5; // 法向可定义/数值容差
    double piSlack = 1e-4;   // 判 >= π 的松弛：fan > π - piSlack

    double shortedge_L = 1e-3;
    double shortedge_A = 30.0;
};

struct repairModelParameters : public APIPara {
public:
    repairModelParameters() {};
    DEFINE_SETTER(int, repair, repairModelParameters, 1);
};
struct mergeVSurfaceParameters : public APIPara
{
public:
    bool automatic = false;
    double Amin = 1e-3;
    double Amax = 1;
    double Theta = 30;
    double CommonLength = 1e-3;

};

enum class GeometryType {
    Box,
    Cone,
    Sphere,
    PolygonPrism,
    PolygonFace,
    Cylinder,
    PolyhedronSolid
};
struct CreateGeometryPara : public APIPara {
public:
    CreateGeometryPara() {};
    DEFINE_SETTER(GeometryType, type, CreateGeometryPara, GeometryType::Box);
    DEFINE_SETTER(Vec3, center, CreateGeometryPara, (Vec3{0,0,0}));
    DEFINE_SETTER(Vec3, dimensions, CreateGeometryPara, (Vec3{0, 0, 0}));
    DEFINE_SETTER(Vec3, dir, CreateGeometryPara, (Vec3{0, 0, 0}));
    DEFINE_SETTER(double, r1, CreateGeometryPara, 0);
    DEFINE_SETTER(double, r2, CreateGeometryPara, 0);
    DEFINE_SETTER(double, height, CreateGeometryPara, 0);
    DEFINE_SETTER(std::vector<Vec3>, polygonPts, CreateGeometryPara, (std::vector<Vec3>{}));
    DEFINE_SETTER(std::vector<std::vector<int>>, facemapPoints, CreateGeometryPara, (std::vector<std::vector<int>>{}));

};

} // namespace TiGER

#endif
