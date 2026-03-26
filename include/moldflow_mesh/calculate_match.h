/**
 * @file calculate_match.h
 * @author XuJianqi(solaxjq@163.com)
 * @brief 预测网格顶点匹配节点，并计算一个匹配率。
 * 匹配率的计算方法根据预测得到的顶点匹配列表用一般图匹配算法判断哪些点能够匹配从而得到匹配率
 * @version 0.4
 * @date 2025-06-24
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#pragma once

#include <queue>
#include <vector>
// #include <array>
#include <algorithm>
#include <numeric>
#include <random>
#include <Eigen/Dense>
#include <memory>
#include "common/mesh_data_struct.h"
#include "common/definitions.h"

namespace TiGER {

struct LevelRecord {
    int level;
    size_t a;
    size_t b;
    LevelRecord(int level, size_t a, size_t b) : level(level), a(a), b(b) {}
    bool operator<(const LevelRecord &rhs) const {
        return level < rhs.level;
    }
};

class Tiger_API MatchCalculator {
public:
    explicit MatchCalculator();
    explicit MatchCalculator(const TiGER::SurfaceMesh &mesh);
    explicit MatchCalculator(const MatchCalculator &rhs);
    MatchCalculator &operator=(const MatchCalculator &rhs);
    ~MatchCalculator();
    void run();
    /**
     * @brief 计算所有点的可能匹配到的点的列表。
     * 
     * @param[in] mesh 
     * @return std::vector<LevelRecord> 所有可能匹配情况的列表
     */
    std::vector<LevelRecord> predict_all_point_pair();

    /**
     * @brief 计算得到所有可能匹配的情况。
     * 
     * @param[in] mesh 
     * @return std::vector<LevelRecord> 所有可能匹配情况的列表
     */
    std::vector<LevelRecord> predict_all_cell_pair();

    /**
     * @brief Get the cell match list
     * 
     * @return std::vector<int> if the item is not matched, the value will be -1. 
     */
    const std::vector<int>& get_cell_match() const;
    /**
     * @brief Get the point match list
     * 
     * @return std::vector<int> if the item is not matched, the value will be -1.
     */
    const std::vector<int>& get_point_match() const;

    enum class matchType { Point, Cell };
    /**
     * @brief 计算匹配率。
     * 
     * @param[in] type 匹配的类型点or单元
     * @return double 百分比
     */
    double matched_rate(matchType type = matchType::Cell);
    /**
     * @brief Get the cell type. 0: EDGE, 1: UnMatch, 2: Match
     * 
     * @param[in] cell_id 
     * @return int 
     */
    int get_cell_type(size_t cell_id);
    /**
     * @brief Get the confidence level of the cell matched.
     * 
     * @param[in] cell_id 
     * @return int level
     */
    int matched_level(size_t cell_id);
// --------------------------------------------------- Option Setting ---------------------------------------------------------
    /**
     * @brief Set the depth of the BFS search which is used to find possible point matches.
     * 
     * @param[in] depth 
     */
    void set_depth(int depth);
    /**
     * @brief Set the tolerance for distance calculation. This is necessary to obtain a more accurate result 
     * by introducing a slight disturbance.
     * 
     * @param[in] tolerance 
     */
    void set_tolerance(double tolerance);
    /**
     * @brief Set the relax factor, an important parameter to determine whether two points/cells are matched.
     * 
     * @param[in] relax_factor 
     */
    void set_relax_factor(double relax_factor);
    /**
     * @brief Set the angle, an important parameter to determine whether two points/cells are matched.
     * 
     * @param[in] angle degrees
     */
    void set_angle(double angle);
private:
    struct Impl;
    std::unique_ptr<Impl> pimpl;
};

Eigen::Vector3d get_another_point_on_plane(
    const Eigen::Vector3d& P0, 
    const Eigen::Vector3d& normal,
    double distance = 1.0
);

void projectPointTo2dm(
    const Eigen::Vector3d &p,
    const Eigen::Vector3d &origin,
    const Eigen::Vector3d &dir1,
    const Eigen::Vector3d &dir2,
    double &u, double &v
);


namespace Geometry_2D {
struct Point;
struct Line;
struct Seg;
struct Polygon;
};

}