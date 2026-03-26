#pragma once
#ifndef _GEOMETRY_DATA_STRUCT_H_
#define _GEOMETRY_DATA_STRUCT_H_
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include "../common/mesh_data_struct.h"

namespace TiGER {
typedef Eigen::Vector3d vec3d;
typedef Eigen::Vector2d vec2d;
typedef Eigen::Vector3i vec3i;
typedef Eigen::Vector2i vec2i;
typedef Eigen::MatrixXd mat;
/**
 * @brief 抽象几何曲线。
 */
struct GeometryCurve {
    virtual ~GeometryCurve() = default;
    std::vector<vec3d> points;
    //std::function<void *()> getptr;
    //int tag = 0;
    /**
     * @brief 函数对象，用于获取在指定U值处，曲线在U点的坐标值。
     *
     * @param[in] u 输入的UV参数空间中的U值。
     * @return std::array<double, 3> 曲线在U点的坐标值，为一个三维向量。
     */
    std::function<std::array<double, 3>(const double &)> d0Function;

    /**
     * @brief 函数对象，用于获取在指定U值处，曲线在U方向的导数。
     *
     * @param[in] u 输入的UV参数空间中的U值。
     * @param[out] du 曲线在U方向的导数，为一个三维向量。
     */
    std::function<void(const double &, std::array<double, 3> &)> d1Function;

    /**
     * @brief 函数对象，用于将3D空间中的一个点投影到曲线上，并返回其对应的U值。
     *
     * @param[in] xyz 输入的3D空间中的点坐标。
     * @param[in] eps 投影操作允许的最大误差阈值。
     * @param[in] hint 提供的初值提示，有助于提高投影的计算效率和成功率。
     * @param[out] res_u 投影得到的点在UV参数空间中的U值。
     */
    std::function<void(const std::array<double, 3> &, const double &, const double &, double &)>
        projectFunction;

    /**
     * @brief 函数对象，用于将3D空间中的一个点投影到曲线上，并返回其对应的U值。
     *
     * @param[in] xyz 输入的3D空间中的点坐标。
     * @param[in] eps 投影操作允许的最大误差阈值。
     * @param[in] hint 提供的初值提示，有助于提高投影的计算效率和成功率。
     * @param[out] res_u 投影得到的点在UV参数空间中的U值。
     * @param[out] dis 投影得到的点与输入点的距离
     */
    std::function<
        void(const std::array<double, 3> &, const double &, const double &, double &, double &)>
        projectFunction_dis;

    /**
     * @brief 函数对象，用于获取在指定U值处，曲线在U方向的二阶导数。
     *
     * @param[in] u 输入的UV参数空间中的U值。
     * @param[out] du 曲线在U方向的二阶导数，为一个三维向量。
     */
    std::function<void(const double &, std::array<double, 3> &)> d2Function;

    /**
     * @brief 函数对象，用于根据曲线上的弧长值，找到对应的3D空间中的点坐标和U值。
     *
     * @param[in] arc_length 输入的曲线上的弧长值。
     * @param[out] xyz 根据弧长值计算得到的3D空间中的点坐标。
     * @param[out] u 对应的UV参数空间中的U值。
     */
    std::function<void(const double &, std::array<double, 3> &, double &)> arcToCoordinateFunction;

    /**
     * @brief 函数对象，用于得到参数对应的长度
     *
     * @param[in] para 输入的参数
     * @param[out] length
     */
    std::function<double(double &)> paramToArcLength;

    /**
     * @brief 函数对象，获取曲线总长
     */
    std::function<double()> getTotalLenthFunction;

    /**
     * @brief 函数对象，用于获取曲面的参数域范围。
     * @param umin,umax
     */
    std::function<std::array<double, 2>()> getUVScaleFunction;

    /**
     * @brief 平滑曲线
     *
     */
    std::function<void()> SmoothCurve;
};

/**
 * @brief 抽象几何曲面。
 */
struct GeometrySurface {
    std::function<void *()> getptr;

    /**
     * @brief 函数对象，用于根据UV参数空间中的坐标得到对应的三维空间中的坐标。
     *
     * @param uv UV参数平面坐标，{u, v}。
     * @return std::array<double, 3> 三维空间中的坐标，{x, y, z}。
     */
    std::function<std::array<double, 3>(const std::array<double, 2>)> d0Function;

    /**
     * @brief 函数对象，用于计算UV参数空间中指定坐标处的U方向导数和V方向导数。
     *
     * @param uv UV参数平面坐标。
     * @param du U方向导数。
     * @param dv V方向导数。
     */
    std::function<
        void(const std::array<double, 2> &, std::array<double, 3> &, std::array<double, 3> &)>
        d1Function;

    /**
     * @brief
     * 函数对象，用于计算UV参数空间中指定坐标处的U方向二阶导数、V方向二阶导数和UV方向二阶导数。
     *
     * @param uv UV参数平面坐标。
     * @param duu U方向二阶导数。
     * @param dvv V方向二阶导数。
     * @param duv UV方向二阶导数。
     */
    std::function<void(const std::array<double, 2> &,
                       std::array<double, 3> &,
                       std::array<double, 3> &,
                       std::array<double, 3> &)>
        d2Function;

    /**
     * @brief 函数对象，用于将3D空间中的一个点投影到曲面上，并返回其对应的U值。
     *
     * @param[in] xyz 输入的3D空间中的点坐标。
     * @param[in] eps 投影操作允许的最大误差阈值。
     * @param[in] hint 提供的初值提示，有助于提高投影的计算效率和成功率。
     * @param[out] res_u 投影得到的点在UV参数空间中的U值。
     */
    std::function<void(const std::array<double, 3> &,
                       const double &,
                       const std::array<double, 2> &,
                       std::array<double, 2> &)>
        projectFunction;
    /**
     * @brief 函数对象，用于获取曲面的参数域范围。
     * @param umin,umax,vmin,vmax
     */
    std::function<std::array<double, 4>()> getUVScaleFunction;

    std::function<std::array<double, 3>(std::array<double, 2>&)> getNormal;
    /**
     * @brief 平滑曲面
     * @param
     */
    std::function<void()> SmoothFace;
};

/**
 * @brief 几何信息结构体。
 */
struct Geometry {
    /** 几何信息 */
    std::vector<std::shared_ptr<GeometryCurve>> curves_;
    std::vector<std::shared_ptr<GeometrySurface>> surfaces_;

    /** 拓扑信息 */
    std::vector<std::vector<int>> topo_surf_to_curves_; // 面到曲线的拓扑信息
    std::vector<std::vector<int>> topo_body_to_surfs_;  // 体到面的拓扑信息
    std::vector<std::vector<int>> topo_curve_to_surfs_; // 线到曲面的拓扑信息
    /** 面名字信息 **/
    std::map<int, std::string> mp_face_name;
    /** 体名字信息 **/
    std::map<int, std::string> mp_body_name;
};


} // namespace TiGER

#endif
