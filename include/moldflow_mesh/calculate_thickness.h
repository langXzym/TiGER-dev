/**
 * @file calculate_thickness.h
 * @author XuJianqi (solaxjq@163.com)
 * @brief 计算网格厚度以及匹配度
 * @version 0.4
 * @date 2025-06-27
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#pragma once

#include <vector>
#include <set>
#include <map>
#include <Eigen/Dense>
#include <memory>
#include "common/mesh_data_struct.h"
#include "common/definitions.h"

/**
 * @brief 厚度计算类
 * 输入的网格需要是一个表面网格
 * 构建八叉树加速结构，并自动修正网元的法向量的朝向为封闭网格内部
 * 
 */
namespace TiGER {

class Tiger_API ThicknessCalculator { 
    
public:
    explicit ThicknessCalculator();
    explicit ThicknessCalculator(const TiGER::SurfaceMesh &mesh_);
    explicit ThicknessCalculator(const ThicknessCalculator& rhs);
    ThicknessCalculator &operator=(const ThicknessCalculator &rhs);
    ~ThicknessCalculator();
    void run();
    enum class CellType {
        Edge = 0,
        UnMatch = 1,
        Match = 2,
    };
    /**
     * @brief 给定网元(三角形) id，计算得到网元厚度。
     * 
     * @param[in] cell_id 
     * @return double
     */
    double get_cell_thickness(size_t cell_id) const;
    /**
     * @brief 给定顶点 id, 计算得到顶点厚度
     * 
     * @param[in] vertex_id 
     * @return double 
     */
    double get_vertex_thickness(size_t vertex_id) const;
    /**
     * @brief 得到网格的平均制品厚度
     * 
     * @return double 
     */
    double get_average_thickness() const;
    /**
     * @brief 计算得到所有网元（三角形）的厚度
     * 
     * @return std::vector<double> 
     */
    std::vector<double> get_cell_thicknesses() const;
    /**
     * @brief 计算得到所有顶点的厚度
     * 
     * @return std::vector<double> 
     */
    std::vector<double> get_vertex_thicknesses() const;
    /**
     * @brief 给定射线，计算射线和网格的相交的单元以及距离
     * 
     * @param[in] ori 射线的源点
     * @param[in] dir 射线的方向
     * @param[out] distance 距离
     * @param[out] hit_id 相交单元的索引
     * @return true / false 
     */
    bool ray_cast(const Eigen::Vector3d &ori, const Eigen::Vector3d &dir, double &distance, size_t &hit_id) const;
    /**
     * @brief 得到网元的法向量
     * 
     * @param[in] cell_id 
     * @return Eigen::Vector3d 
     */
    Eigen::Vector3d get_cell_normal(size_t cell_id) const;
    /**
     * @brief 得到网元的质心坐标
     * 
     * @param[in] cell_id 
     * @return Eigen::Vector3d 
     */
    Eigen::Vector3d get_cell_center(size_t cell_id) const;
    /**
     * @brief 获取网格的 tolerance
     * 
     * @return double 
     */
    double get_tolerance() const;
    /**
     * @brief 获取网格的引用
     * 
     * @return const TiGER::SurfaceMesh& 
     */
    const TiGER::SurfaceMesh& getMesh() const;
    /**
     * @brief 获取三角形的邻接图
     * 
     * @return const std::vector<std::set<size_t>>& 
     */
    const std::vector<std::set<size_t>>& get_t2tGraph() const;
    /**
     * @brief 获取顶点对三角形的邻接图
     * 
     * @return const std::vector<std::set<size_t>>& 
     */
    const std::vector<std::vector<size_t>>& get_p2tGraph() const;
    /**
     * @brief 获取计算厚度时得到的匹配信息
     * 
     * @return const std::vector<size_t>& 
     */
    const std::vector<size_t> &get_tk_matched() const;
    /**
     * @brief 获得网元的匹配类型
     * 
     * @return const std::vector<CellType>& 
     */
    const std::vector<CellType> &get_cell_type() const;
    /**
     * @brief 设置网元的匹配类型
     * 
     * @param[in] cell_id 网元的索引
     * @param[in] type 网元的匹配类型
     */
    void set_cell_type(size_t cell_id, CellType type);
    /**
     * @brief Set the tolerance
     * 
     * @param tolerance 
     */
    void set_tolerance(double tolerance);
    /**
     * @brief Set the min thickness
     * 
     * @param min_thickness 
     */
    void set_min_thickness(double min_thickness);
    /**
     * @brief Set the max thickness
     * 
     * @param max_thickness 
     */
    void set_max_thickness(double max_thickness);
    /**
     * @brief Set the tolerance angle
     * 
     * @param angle 
     */
    void set_tolerance_angle(double angle);
private:
    struct Impl;
    std::unique_ptr<Impl> pimpl;
};

Tiger_API double calcluateTriangleArea(Eigen::Vector3d v0, Eigen::Vector3d v1, Eigen::Vector3d v2);
Tiger_API double calcluateTriangleArea(arrayd3 v0, arrayd3 v1, arrayd3 v2);
Tiger_API double calculateMeshArea(const TiGER::SurfaceMesh &mesh);

double calculateMeshVolume(const TiGER::SurfaceMesh &mesh, const std::vector<bool> &isInward);

void projectPointToPlane(const Eigen::Vector3d &p, const Eigen::Vector3d &a, const Eigen::Vector3d &b, const Eigen::Vector3d &c, Eigen::Vector3d &projectPoint);

void projectPointToSegment(const Eigen::Vector3d &p, const Eigen::Vector3d &a, const Eigen::Vector3d &b, Eigen::Vector3d &projectPoint, double &pointToSegmentDistance);

void projectPointToTriangle(const Eigen::Vector3d &p, const Eigen::Vector3d &a, const Eigen::Vector3d &b, const Eigen::Vector3d &c, Eigen::Vector3d &projectPoint, double &pointToTriDistance);

Tiger_API void calculate_vertex_thicknesses3d(
    const TiGER::ThicknessCalculator &calculator,
    const TiGER::VolumeMesh &volMesh,
    std::vector<double> &thicknesses,
    std::vector<int> &match_id,
    std::vector<bool> &is_inner,
    const double eps = 8e-5);


}