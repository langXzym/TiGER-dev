#pragma once

#include "tiger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace loop_builder {

/**
 * @brief 曲面点投影函数类型。
 *
 * 输入 3D 点，输出 UV 参数。
 */
using ProjectFunction = std::function<void(const std::array<double, 3>&,
                                           const double&,
                                           const std::array<double, 2>&,
                                           std::array<double, 2>&)>;

/**
 * @brief 单个环信息（含3D和UV表示）。
 */
struct LoopInfo {
    std::vector<int> vertex_ids;                    // 去重后的全局点编号
    std::vector<std::array<double, 3>> xyz_points;  // 环上的3D点（首尾不重复）
    std::vector<std::array<double, 2>> uv_points;   // 对应UV点（首尾不重复）
    double signed_area = 0.0;                       // UV平面有向面积
    double abs_area = 0.0;                          // UV平面绝对面积
    bool is_outer = false;                          // 是否外环（面积最大）
};

/**
 * @brief 绕环构造结果。
 */
struct BuildLoopsResult {
    bool ok = false;
    std::string message;

    std::vector<std::array<double, 3>> unique_xyz; // 去重点坐标
    std::vector<std::array<double, 2>> unique_uv;  // 去重点UV
    std::vector<int> degrees;                      // 点度
    std::vector<LoopInfo> loops;                   // 提取出的闭环
};

/**
 * @brief 绕环参数。
 */
struct BuildLoopsOptions {
    double merge_tolerance = 1e-8;     // 3D点去重容差
    double project_tolerance = 1e-6;   // 投影容差
    int max_walk_multiplier = 8;       // 防死循环上限系数
};

namespace detail {

struct QuantKey {
    std::int64_t ix;
    std::int64_t iy;
    std::int64_t iz;

    bool operator<(const QuantKey& rhs) const
    {
        if (ix != rhs.ix) return ix < rhs.ix;
        if (iy != rhs.iy) return iy < rhs.iy;
        return iz < rhs.iz;
    }
};

inline auto make_key(const std::array<double, 3>& p, const double tol) -> QuantKey
{
    const double inv = 1.0 / tol;
    return QuantKey{static_cast<std::int64_t>(std::llround(p[0] * inv)),
                    static_cast<std::int64_t>(std::llround(p[1] * inv)),
                    static_cast<std::int64_t>(std::llround(p[2] * inv))};
}

inline auto uv_signed_area(const std::vector<std::array<double, 2>>& poly) -> double
{
    if (poly.size() < 3) return 0.0;
    double area2 = 0.0;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const auto& a = poly[i];
        const auto& b = poly[(i + 1) % poly.size()];
        area2 += a[0] * b[1] - b[0] * a[1];
    }
    return 0.5 * area2;
}

inline auto turn_angle(const std::array<double, 2>& vin, const std::array<double, 2>& vout)
    -> double
{
    const double cross = vin[0] * vout[1] - vin[1] * vout[0];
    const double dot = vin[0] * vout[0] + vin[1] * vout[1];
    double ang = std::atan2(cross, dot);
    if (ang < 0.0) ang += 2.0 * 3.14159265358979323846;
    return ang;
}

inline auto make_edge_key(int a, int b) -> std::pair<int, int>
{
    if (a < b) return std::make_pair(a, b);
    return std::make_pair(b, a);
}

} // namespace detail

/**
 * @brief 将一组边界线网格绕成闭环，并做拓扑有效性检查。
 *
 * 主要规则：
 * 1. 跨 LineMesh 去重顶点。
 * 2. 去重无向边。
 * 3. 要求所有顶点度为 2 或 4。
 * 4. 提取闭环，投影到 UV 平面，按面积区分外环/内环。
 */
inline auto build_surface_loops(const std::vector<TiGER::LineMesh>& boundaries,
                                const ProjectFunction& project_fn,
                                const BuildLoopsOptions& opt = BuildLoopsOptions{})
    -> BuildLoopsResult
{
    BuildLoopsResult result;

    if (!project_fn) {
        result.message = "project_fn is empty";
        return result;
    }

    if (boundaries.empty()) {
        result.message = "input boundaries is empty";
        return result;
    }

    const double tol = std::max(opt.merge_tolerance, 1e-12);

    std::map<detail::QuantKey, int> vertex_map;
    std::vector<std::array<double, 3>> unique_xyz;
    std::set<std::pair<int, int>> undirected_edges;

    auto get_or_add_vertex = [&](const std::array<double, 3>& p) -> int {
        const auto key = detail::make_key(p, tol);
        std::map<detail::QuantKey, int>::iterator it = vertex_map.find(key);
        if (it != vertex_map.end()) {
            return it->second;
        }
        const int id = static_cast<int>(unique_xyz.size());
        unique_xyz.push_back(p);
        vertex_map[key] = id;
        return id;
    };

    // 1) 解析输入线网格，统一转为无向边集合
    for (std::size_t lm_i = 0; lm_i < boundaries.size(); ++lm_i) {
        const TiGER::LineMesh& lm = boundaries[lm_i];
        if (lm.coord.size() < 2) {
            continue;
        }

        // 预先把坐标映射到全局点ID
        std::vector<int> ids(lm.coord.size(), -1);
        for (std::size_t i = 0; i < lm.coord.size(); ++i) {
            ids[i] = get_or_add_vertex(lm.coord[i]);
        }

        if (!lm.segments.empty()) {
            for (std::size_t s = 0; s < lm.segments.size(); ++s) {
                const int a_local = lm.segments[s][0];
                const int b_local = lm.segments[s][1];
                if (a_local < 0 || b_local < 0 ||
                    a_local >= static_cast<int>(ids.size()) ||
                    b_local >= static_cast<int>(ids.size())) {
                    continue;
                }

                const int a = ids[a_local];
                const int b = ids[b_local];
                if (a == b) continue;

                undirected_edges.insert(detail::make_edge_key(a, b));
            }
        } else {
            // 如果 segments 为空，则按折线相邻点连接
            for (std::size_t i = 1; i < ids.size(); ++i) {
                const int a = ids[i - 1];
                const int b = ids[i];
                if (a == b) continue;
                undirected_edges.insert(detail::make_edge_key(a, b));
            }
        }
    }

    if (undirected_edges.empty()) {
        result.message = "no valid edges after dedup";
        return result;
    }

    // 2) 建图
    std::vector<std::vector<int>> adj(unique_xyz.size());
    for (std::set<std::pair<int, int>>::const_iterator it = undirected_edges.begin();
         it != undirected_edges.end(); ++it) {
        const int a = it->first;
        const int b = it->second;
        adj[a].push_back(b);
        adj[b].push_back(a);
    }

    result.degrees.resize(adj.size(), 0);
    for (std::size_t i = 0; i < adj.size(); ++i) {
        result.degrees[i] = static_cast<int>(adj[i].size());
        if (!(result.degrees[i] == 2 || result.degrees[i] == 4)) {
            std::ostringstream oss;
            oss << "invalid topology: vertex " << i << " degree = " << result.degrees[i]
                << ", expected 2 or 4";
            result.message = oss.str();
            return result;
        }
    }

    // 3) 投影到UV
    std::vector<std::array<double, 2>> unique_uv(unique_xyz.size(), std::array<double, 2>{0.0, 0.0});
    std::array<double, 2> hint = {0.0, 0.0};
    for (std::size_t i = 0; i < unique_xyz.size(); ++i) {
        std::array<double, 2> uv = {0.0, 0.0};
        project_fn(unique_xyz[i], opt.project_tolerance, hint, uv);
        unique_uv[i] = uv;
        hint = uv;
    }

    // 4) 逐边走环（每条无向边仅使用一次）
    std::set<std::pair<int, int>> unused_edges = undirected_edges;

    while (!unused_edges.empty()) {
        const std::pair<int, int> seed = *unused_edges.begin();
        int prev = seed.first;
        int curr = seed.second;

        std::vector<int> loop_ids;
        loop_ids.push_back(prev);

        const int max_steps = std::max(32, static_cast<int>(undirected_edges.size()) * opt.max_walk_multiplier);
        bool closed = false;

        for (int step = 0; step < max_steps; ++step) {
            loop_ids.push_back(curr);

            const std::pair<int, int> used_key = detail::make_edge_key(prev, curr);
            std::set<std::pair<int, int>>::iterator it_used = unused_edges.find(used_key);
            if (it_used != unused_edges.end()) {
                unused_edges.erase(it_used);
            }

            // 选下一条边：必须未使用，且不回退到 prev
            std::vector<int> candidates;
            for (std::size_t k = 0; k < adj[curr].size(); ++k) {
                const int nxt = adj[curr][k];
                if (nxt == prev) continue;
                const std::pair<int, int> kedge = detail::make_edge_key(curr, nxt);
                if (unused_edges.find(kedge) != unused_edges.end()) {
                    candidates.push_back(nxt);
                }
            }

            if (candidates.empty()) {
                // 若回到起点，则环闭合
                if (curr == loop_ids.front()) {
                    closed = true;
                }
                break;
            }

            int next = candidates[0];
            if (candidates.size() > 1) {
                // 在UV平面中按最小转角选下一边，保证局部一致性
                const std::array<double, 2> vin = {
                    unique_uv[curr][0] - unique_uv[prev][0],
                    unique_uv[curr][1] - unique_uv[prev][1]};

                double best_ang = std::numeric_limits<double>::max();
                for (std::size_t c = 0; c < candidates.size(); ++c) {
                    const int cand = candidates[c];
                    const std::array<double, 2> vout = {
                        unique_uv[cand][0] - unique_uv[curr][0],
                        unique_uv[cand][1] - unique_uv[curr][1]};
                    const double ang = detail::turn_angle(vin, vout);
                    if (ang < best_ang) {
                        best_ang = ang;
                        next = cand;
                    }
                }
            }

            prev = curr;
            curr = next;

            if (curr == loop_ids.front()) {
                closed = true;
                loop_ids.push_back(curr);
                // 移除闭合边（末节点→起始节点），防止下一轮 while 把它当种子
                const std::pair<int, int> closing_key = detail::make_edge_key(prev, curr);
                std::set<std::pair<int, int>>::iterator it_close = unused_edges.find(closing_key);
                if (it_close != unused_edges.end()) {
                    unused_edges.erase(it_close);
                }
                break;
            }
        }

        if (!closed) {
            result.message = "failed to build closed loops, graph may be ambiguous";
            return result;
        }

        // 清理首尾重复（内部按闭环处理时不再保留尾部重复点）
        if (loop_ids.size() >= 2 && loop_ids.front() == loop_ids.back()) {
            loop_ids.pop_back();
        }
        if (loop_ids.size() < 3) {
            result.message = "invalid loop with less than 3 vertices";
            return result;
        }

        LoopInfo loop;
        loop.vertex_ids = loop_ids;
        loop.xyz_points.reserve(loop_ids.size());
        loop.uv_points.reserve(loop_ids.size());

        for (std::size_t i = 0; i < loop_ids.size(); ++i) {
            const int vid = loop_ids[i];
            loop.xyz_points.push_back(unique_xyz[vid]);
            loop.uv_points.push_back(unique_uv[vid]);
        }

        loop.signed_area = detail::uv_signed_area(loop.uv_points);
        loop.abs_area = std::fabs(loop.signed_area);
        result.loops.push_back(loop);
    }

    if (result.loops.empty()) {
        result.message = "no loops extracted";
        return result;
    }

    // 5) 面积最大者判定为外环
    int outer_id = 0;
    double max_area = result.loops[0].abs_area;
    for (std::size_t i = 1; i < result.loops.size(); ++i) {
        if (result.loops[i].abs_area > max_area) {
            max_area = result.loops[i].abs_area;
            outer_id = static_cast<int>(i);
        }
    }
    for (std::size_t i = 0; i < result.loops.size(); ++i) {
        result.loops[i].is_outer = (static_cast<int>(i) == outer_id);
    }

    result.unique_xyz = unique_xyz;
    result.unique_uv = unique_uv;
    result.ok = true;
    result.message = "ok";
    return result;
}

} // namespace loop_builder
