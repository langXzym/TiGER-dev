#pragma once

#include "tiger.h"

#include <array>
#include <functional>
#include <map>
#include <utility>
#include <vector>


namespace legacy_loop_snippet {

using Point3 = std::array<double, 3>;
using Point2 = std::array<double, 2>;

/**
 * @brief 示例输出结构：记录“全局去重点索引 -> (第几条边界, 该边界上的第几个点)”
 */
struct OutputMeshIndex {
    std::map<int, std::pair<int, int>> v_linemesh_index;
};

/**
 * @brief 该老代码片段执行后的结果容器。
 */
struct LegacyLoopBuildResult {
    TiGER::LineMesh loop_in;                        // 投影到参数平面后的折线网格（z=0）
    std::vector<Point3> boundary_points_3d;        // 与 loop_in.coord 一一对应的3D点
    std::map<Point3, Point3> boundary_pt_map;      // UV点(以xyz形式存: u,v,0) -> 原3D点
    OutputMeshIndex output_mesh;
};

/**
 * @brief 旧版片段的“补全可运行版”。
 *
 * 输入：
 * - boundary_points: 多条边界折线（每条是3D点序列）
 * - project_func:    把3D点投影到UV平面的函数
 *
 * 说明：
 * - 该函数忠实保留原片段思路：
 *   1) 用 map 去重 3D 点并分配全局编号；
 *   2) 每个新点做投影，存入 loop_in.coord（以 {u,v,0} 形式保存）；
 *   3) 每条边界按相邻点连线，写入 loop_in.segments。
 */
inline auto build_loop_from_boundary_points(
    const std::vector<std::vector<Point3>>& boundary_points,
    const std::function<void(const Point3&, const double&, Point2&)>& project_func,
    const double eps = 1e-5) -> LegacyLoopBuildResult
{
    LegacyLoopBuildResult result;

    // 原片段中的 mp: 3D点去重映射（点 -> 全局编号）
    std::map<Point3, int> mp;

    for (int i = 0; i < static_cast<int>(boundary_points.size()); ++i) {
        const std::vector<Point3>& bs = boundary_points[i];
        std::vector<int> coord_idx;
        coord_idx.reserve(bs.size());

        for (int j = 0; j < static_cast<int>(bs.size()); ++j) {
            const Point3& co = bs[j];
            int n = -1;

            std::map<Point3, int>::const_iterator it = mp.find(co);
            if (it != mp.end()) {
                // 该点已出现，直接复用全局编号
                n = it->second;
            } else {
                // 新点：分配新编号并做投影
                n = static_cast<int>(mp.size());
                mp[co] = n;

                Point2 res_uv = {0.0, 0.0};
                project_func(co, eps, res_uv);

                Point3 pt = {res_uv[0], res_uv[1], 0.0};
                result.loop_in.coord.push_back(pt);
                result.boundary_points_3d.push_back(co);
                result.boundary_pt_map[pt] = co;
            }

            coord_idx.push_back(n);
            result.output_mesh.v_linemesh_index[n] = std::make_pair(i, j);
        }

        // 按每条边界内部相邻点连段
        const int nn = static_cast<int>(coord_idx.size());
        if (nn >= 2) {
            for (int k = 1; k < nn; ++k) {
                std::array<int, 2> a = {coord_idx[k - 1], coord_idx[k]};
                result.loop_in.segments.push_back(a);
            }
        }
    }

    return result;
}

} // namespace legacy_loop_snippet
