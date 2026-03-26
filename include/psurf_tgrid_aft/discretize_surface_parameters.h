#pragma once

#ifndef DISCRETIZE_SURFACE_PARAMETERS_H_
#define DISCRETIZE_SURFACE_PARAMETERS_H_
#include "common/parameters.h"

namespace TiGER {
struct IsotropicSurfaceParametersTri : public APIPara {
public:
    struct ConstrainedEdge
    {
        ConstrainedEdge() {};
        ConstrainedEdge(const ConstrainedEdge& other) {
            point_3d = other.point_3d;
            edge_topo = other.edge_topo;
        };
        std::vector<std::array<double, 3>>point_3d;
        std::vector<std::pair<int, int>>edge_topo;
    };
public:
    DEFINE_SETTER(double, grid2d_mUserSpecifiedMaxEdgeLen, IsotropicSurfaceParametersTri, 0);
    DEFINE_SETTER(double, grid2d_mUserSpecifiedMinEdgeLen, IsotropicSurfaceParametersTri, 0);
    DEFINE_SETTER(double, grid2d_mMaxAngle, IsotropicSurfaceParametersTri, 0);
    DEFINE_SETTER(double, grid2d_mMaxDeviation, IsotropicSurfaceParametersTri, 0);
    DEFINE_SETTER(bool, grid2d_mSwapCellWithNoInteriorPoints, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(bool, grid2d_OutputInformation, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(bool, grid2d_ReadInformation, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(std::string, grid2d_Savepath, IsotropicSurfaceParametersTri, "");
    DEFINE_SETTER(double, grid2d_ExcessRate, IsotropicSurfaceParametersTri, 1.25);
    DEFINE_SETTER(int, grid2d_iteration, IsotropicSurfaceParametersTri, 5); 
    DEFINE_SETTER(bool, grid2d_ValidityCheck, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(bool, grid2d_NarrowSurface, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(bool, grid2d_LocalRemesh, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(bool, grid2d_VirtualSurface, IsotropicSurfaceParametersTri, false);
    DEFINE_SETTER(ConstrainedEdge, grid2d_ConstrainedEdge, IsotropicSurfaceParametersTri, ConstrainedEdge());

public:
    std::function<void(const std::array<double, 3>&,
        const double&,
        const std::array<double, 2>&,
        std::array<double, 2>&)>
        projection_fun =
        nullptr; // Point projection function: projects points onto the target surface.


};

struct AnisotropicSurfaceParametersTri : public APIPara {
public:
    DEFINE_SETTER(int, grid2d_MaxLayer, AnisotropicSurfaceParametersTri, 0);
    DEFINE_SETTER(double, grid2d_growth_ratio, AnisotropicSurfaceParametersTri, 1.2);
    DEFINE_SETTER(bool, grid2d_Topology_priority, AnisotropicSurfaceParametersTri, true);
    DEFINE_SETTER(double, grid2d_Energy_threshold, AnisotropicSurfaceParametersTri, 1e-4);
    DEFINE_SETTER(double, grid2d_Angle_threshold, AnisotropicSurfaceParametersTri, 5.0);
    DEFINE_SETTER(double, grid2d_ExcessRate, AnisotropicSurfaceParametersTri, 1.25);
    DEFINE_SETTER(bool, grid2d_OutputInformation, AnisotropicSurfaceParametersTri, false);
    DEFINE_SETTER(int, grid2d_SwapMethod, AnisotropicSurfaceParametersTri, 0);
    DEFINE_SETTER(std::string, grid2d_Savepath, AnisotropicSurfaceParametersTri, "");
};

struct DtSingleSurfaceParameters : public APIPara {
public:
    DEFINE_SETTER(double, grid2d_mMaxAngle, DtSingleSurfaceParameters, 0);
    DEFINE_SETTER(double, grid2d_mMaxDeviation, DtSingleSurfaceParameters, 0);
    DEFINE_SETTER(int, grid2d_iteration, DtSingleSurfaceParameters, 5);
    DEFINE_SETTER(bool, Imprint, DtSingleSurfaceParameters, true); // 是否压印
    DEFINE_SETTER(int, infolevel, DtSingleSurfaceParameters, 1);   // 是否细化
    DEFINE_SETTER(double, sizealpha, DtSingleSurfaceParameters, 0.7);
    DEFINE_SETTER(std::vector<int>, layer, DtSingleSurfaceParameters, {});

public:
    std::function<void(const std::array<double, 3>&,
        const double&,
        const std::array<double, 2>&,
        std::array<double, 2>&)>
        projection_fun =
        nullptr; // Point projection function: projects points onto the target surface.
};

struct QGridRingBisectionParameters : public APIPara {
public:
    DECLARE_PROPERTY(bool, debug, false);           // 是否启用debug
    DECLARE_PROPERTY(bool, logPrint, true);         // 是否启用日志打印

    DECLARE_PROPERTY(double, orthogonality, 0.5);   // 垂直性权重
    DECLARE_PROPERTY(double, areaBalance, 0.2);     // 面积均衡权重
    DECLARE_PROPERTY(double, splitLength, 0.35);    // 分割线长度权重
    DECLARE_PROPERTY(double, densityError, 0.0);    // 密度误差权重
    DECLARE_PROPERTY(double, concavityReward, 0.2); // 凹角奖励权重
    DECLARE_PROPERTY(bool,
                     normalizePositiveTerms,
                     false); // 将四个“正向项”自动归一化，凹角奖励不参与归一化

    DECLARE_PROPERTY(double, topoOrthogonality, 0.9);   // 分解线两端四个角对 90° 的偏差（越小越好）
    DECLARE_PROPERTY(double, topoLength, 0.1);          // 分解线的长度 / 全局对角线
    DECLARE_PROPERTY(double, topoConcavityReward, 0.0); // 凹角奖励（端点若为凹角则奖励，数值>0）
};

} // namespace TiGER

#endif
