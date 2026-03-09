#pragma once

/**
 * @file endpoint_dedup.hpp
 * @brief 端点去重与绕环检测
 *
 * 解决问题：几何核（OCC）对曲面进行拓扑分类后，同一几何顶点可能在不同曲线端点处
 * 被描述为坐标极近但数值上不完全相同的两个点。这导致后续绕环 DFS 无法正确成环。
 *
 * 核心策略：
 *   - 对 LineMesh 端点（coord.front() / coord.back()）做全量配对检测，
 *     包括同一条 LineMesh 的首尾（自闭合曲线识别依赖于此）；
 *   - 采用自适应阈值 eps = min_segment_length × 1e-2，而非固定常数；
 *     理由：自闭合曲线首尾距离 ≈ OCC 浮点噪声（~1e-9），远小于 eps；
 *           开放曲线首尾在几何意义上相距 >> eps，不会误合并。
 *   - 用 Union-Find 聚类后写回 LineMesh，保证共享顶点坐标完全一致。
 *   - 之后直接基于端点拓扑运行 DFS 寻环（改编自 examples/samples/loop.cpp）。
 */

#include "tiger.h"

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <stack>
#include <string>
#include <unordered_map>
#include <vector>

namespace endpoint_dedup {

// ================================================================
// 1. Union-Find（路径压缩 + 按秩合并）
// ================================================================

struct UnionFind {
    std::vector<int> parent, rank_;

    explicit UnionFind(int n) : parent(n), rank_(n, 0)
    {
        for (int i = 0; i < n; ++i)
            parent[i] = i;
    }

    int find(int x)
    {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]]; // 路径减半
            x         = parent[x];
        }
        return x;
    }

    void unite(int a, int b)
    {
        a = find(a);
        b = find(b);
        if (a == b)
            return;
        if (rank_[a] < rank_[b])
            std::swap(a, b);
        parent[b] = a;
        if (rank_[a] == rank_[b])
            ++rank_[a];
    }

    bool same(int a, int b) { return find(a) == find(b); }
};

// ================================================================
// 2. 端点去重结果
// ================================================================

/**
 * @brief dedupe_endpoints() 的返回值。
 *
 * 端点编码约定（与 boundaries 的下标对应）：
 *   canonical_id[2*i]   = boundaries[i].coord.front() 的规范点 ID
 *   canonical_id[2*i+1] = boundaries[i].coord.back()  的规范点 ID
 */
/// 一次端点合并的详细记录
struct MergeRecord {
    int    lm_a;       ///< 端点 A 所在的 LineMesh 下标
    bool   is_front_a; ///< true = coord.front()，false = coord.back()
    int    lm_b;       ///< 端点 B 所在的 LineMesh 下标
    bool   is_front_b;
    std::array<double, 3> coord_a; ///< 原始坐标 A
    std::array<double, 3> coord_b; ///< 原始坐标 B
    double dist;                   ///< 两点距离
};

struct DedupeResult {
    std::vector<int>                       canonical_id;     ///< 每个端点对应的规范点 ID
    std::vector<std::array<double, 3>>     canonical_coords; ///< 规范点坐标（去重后唯一）
    double                                 merge_tol_used = 0.0; ///< 实际使用的合并阈值
    int                                    num_merges     = 0;   ///< 发生合并的配对数
    int                                    num_endpoints  = 0;   ///< 合并前端点总数 (= 2N)
    std::vector<MergeRecord>               merge_log;        ///< 每次实际合并的详情
};

// ================================================================
// 3. 核心去重函数
// ================================================================

/**
 * @brief 对一组 LineMesh 的端点进行自适应精准合并。
 *
 * 对所有端点（包括同一条 LineMesh 的首尾）做全量配对检测。
 * 自闭合曲线（如整圆、整椭圆）的首尾距离 ≈ OCC 浮点噪声，会被合并为同一规范点，
 * 后续 detect_loops 步骤2a 依赖此行为来识别自闭合环。
 * 开放曲线首尾距离在几何意义上 >> eps，不会被误合并。
 * 合并后将规范坐标写回 LineMesh 的 coord.front() / coord.back()，
 * 保证后续拓扑建图时共享顶点坐标完全一致。
 *
 * @param[in,out] boundaries  当前面的边界 LineMesh 列表（端点将被就地修改）
 * @return DedupeResult       合并元信息
 */
inline DedupeResult dedupe_endpoints(std::vector<TiGER::LineMesh>& boundaries)
{
    DedupeResult result;
    const int N = static_cast<int>(boundaries.size());
    result.num_endpoints = 2 * N;
    if (N == 0)
        return result;

    // ---- 步骤 1：计算自适应阈值 ----
    //
    // eps = d_min_seg * 1e-2
    //
    // d_min_seg = 当前面所有 LineMesh 内相邻点的最短距离（即最短离散线段长度）。
    //
    // 乘数选择依据（基于 crankcse_cf.stp 实测数据）：
    //   - 典型 OCC 浮点噪声：~1e-19 ~ ~1e-16（机器精度 × 坐标量级）
    //   - 实测最大 OCC 拓扑端点误差：~8.55e-7 m
    //   - 该模型最短线段：~7e-4 m
    //   - 实测最大比值：8.55e-7 / 7e-4 ≈ 1.2e-3
    //
    //   使用 1e-3 时 eps ≈ 7e-7 < 8.55e-7，存在漏合并风险；
    //   使用 1e-2 时 eps ≈ 7e-6 >> 8.55e-7，有 ~8x 安全裕量，
    //   同时仍有 eps / d_min_seg = 1% ≪ 1，不会误合并真实独立顶点。
    double d_min_seg = std::numeric_limits<double>::max();
    for (const auto& lm : boundaries) {
        for (std::size_t k = 0; k + 1 < lm.coord.size(); ++k) {
            const double dx = lm.coord[k + 1][0] - lm.coord[k][0];
            const double dy = lm.coord[k + 1][1] - lm.coord[k][1];
            const double dz = lm.coord[k + 1][2] - lm.coord[k][2];
            const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d > 0.0 && d < d_min_seg)
                d_min_seg = d;
        }
    }
    // 回退：所有 LineMesh 都只有单点（不正常情况），给一个安全默认值
    if (d_min_seg == std::numeric_limits<double>::max() || d_min_seg <= 0.0)
        d_min_seg = 1.0;

    const double eps       = d_min_seg * 1e-2;
    result.merge_tol_used  = eps;

    // ---- 步骤 2：收集所有端点（编码 2*i = front, 2*i+1 = back） ----
    std::vector<std::array<double, 3>> endpoints(2 * N);
    for (int i = 0; i < N; ++i) {
        endpoints[2 * i]     = boundaries[i].coord.front();
        endpoints[2 * i + 1] = boundaries[i].coord.back();
    }

    // ---- 步骤 3：全量端点配对 + Union-Find 聚类 ----
    // 包括同一条 LineMesh 的首尾（自闭合曲线首尾 ≈ 0，会被正确合并）
    // O(N^2)，N 通常 < 100，完全可接受
    UnionFind uf(2 * N);
    for (int i = 0; i < 2 * N; ++i) {
        for (int j = i + 1; j < 2 * N; ++j) {
            const double dx   = endpoints[i][0] - endpoints[j][0];
            const double dy   = endpoints[i][1] - endpoints[j][1];
            const double dz   = endpoints[i][2] - endpoints[j][2];
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

            if (dist < eps) {
                if (!uf.same(i, j)) {
                    uf.unite(i, j);
                    ++ result.num_merges;
                    MergeRecord rec;
                    rec.lm_a       = i / 2;
                    rec.is_front_a = (i % 2 == 0);
                    rec.lm_b       = j / 2;
                    rec.is_front_b = (j % 2 == 0);
                    rec.coord_a    = endpoints[i];
                    rec.coord_b    = endpoints[j];
                    rec.dist       = dist;
                    result.merge_log.push_back(rec);
                }
            }
        }
    }

    // ---- 步骤 4：分配规范 ID（组内第一个成员的坐标作为代表） ----
    std::unordered_map<int, int> root_to_cid;
    result.canonical_id.resize(2 * N);
    for (int i = 0; i < 2 * N; ++i) {
        const int root = uf.find(i);
        auto      it   = root_to_cid.find(root);
        if (it == root_to_cid.end()) {
            const int cid = static_cast<int>(result.canonical_coords.size());
            result.canonical_coords.push_back(endpoints[i]);
            root_to_cid[root]     = cid;
            result.canonical_id[i] = cid;
        } else {
            result.canonical_id[i] = it->second;
        }
    }

    // ---- 步骤 5：将规范坐标写回 LineMesh 端点 ----
    for (int i = 0; i < N; ++i) {
        boundaries[i].coord.front() =
            result.canonical_coords[result.canonical_id[2 * i]];
        boundaries[i].coord.back() =
            result.canonical_coords[result.canonical_id[2 * i + 1]];
    }

    return result;
}

// ================================================================
// 4. 拓扑边构建
// ================================================================

/**
 * @brief 从 DedupeResult 构造拓扑边列表。
 *
 * 每条 LineMesh → 一条无向边 (canonical_front_id, canonical_back_id)。
 * 退化情况（首尾合并到同一规范点的闭合单段曲线）将被跳过。
 *
 * @param dr  dedupe_endpoints() 的返回值
 * @param N   LineMesh 条数
 * @return    边列表（每条边 = Eigen::Vector2i）
 */
inline std::vector<Eigen::Vector2i> build_topo_edges(const DedupeResult& dr, int N)
{
    std::vector<Eigen::Vector2i> topo;
    topo.reserve(N);
    for (int i = 0; i < N; ++i) {
        const int a = dr.canonical_id[2 * i];
        const int b = dr.canonical_id[2 * i + 1];
        if (a == b)
            continue; // 退化闭合曲线，跳过
        topo.emplace_back(a, b);
    }
    return topo;
}

// ================================================================
// 5. DFS 寻环（改编自 examples/samples/loop.cpp）
// ================================================================

namespace detail {

/**
 * @brief 迭代式 DFS 寻环。
 *
 * 与 loop.cpp 中的 dfs_loop_iterative 逻辑完全一致，
 * 移至此处以便在 header-only 方式使用。
 * 每找到一个环，将该环所有节点的 point_degree -= 2，
 * 确保度为 4 的交叉点在两个环都被找到后归零（不再参与搜索）。
 */
inline void dfs_loop_iterative(
    int                              start,
    std::vector<bool>&               vis,
    std::unordered_map<int, int>&    point_degree,
    std::vector<std::vector<int>>&   G,
    std::vector<int>&                path,
    std::vector<std::vector<int>>&   loop_lst)
{
    std::stack<int>              node_stack;
    std::stack<int>              pre_stack;
    std::stack<int>              idx_stack;
    std::set<std::vector<int>>   unique_loops; // 去重：同一环不重复收录

    node_stack.push(start);
    pre_stack.push(-1);
    idx_stack.push(0);
    path.push_back(start);
    vis[start] = true;

    while (!node_stack.empty()) {
        const int cur = node_stack.top();
        const int pre = pre_stack.top();
        const int idx = idx_stack.top();

        if (idx >= static_cast<int>(G[cur].size())) {
            // 当前节点的所有邻居均已遍历，回溯
            vis[cur] = false;
            node_stack.pop();
            pre_stack.pop();
            idx_stack.pop();
            path.pop_back();
            continue;
        }

        idx_stack.top()++;
        const int next = G[cur][idx];

        // 跳过：回到父节点，或节点度数已耗尽
        if (next == pre || point_degree[next] == 0)
            continue;

        if (vis[next]) {
            // 发现环：从 path 末尾向上回溯至 next
            std::vector<int> tmp;
            for (int k = static_cast<int>(path.size()) - 1; k >= 0; --k) {
                tmp.push_back(path[k]);
                if (path[k] == next)
                    break;
            }

            if (tmp.size() > 1) {
                std::vector<int> sorted_tmp = tmp;
                std::sort(sorted_tmp.begin(), sorted_tmp.end());
                if (unique_loops.find(sorted_tmp) == unique_loops.end()) {
                    unique_loops.insert(sorted_tmp);
                    loop_lst.push_back(tmp);
                    // 消耗度数，使度为 4 的节点在两个环都找到后停止搜索
                    for (int v : tmp)
                        point_degree[v] -= 2;
                }
            }
            continue;
        }

        // 首次访问 next，继续 DFS
        vis[next] = true;
        path.push_back(next);
        node_stack.push(next);
        pre_stack.push(cur);
        idx_stack.push(0);
    }
}

} // namespace detail

/**
 * @brief 在给定拓扑图上寻找所有闭环。
 *
 * 对应 loop.cpp 中的 GetAllLoop_noRecursion，但接口改为接受
 * std::vector<Eigen::Vector2i> 形式的边列表。
 *
 * @param num_nodes  节点总数（= DedupeResult::canonical_coords.size()）
 * @param topo       边列表
 * @param[out] loops 找到的所有闭环（节点 ID 序列）
 * @return true
 */
inline bool get_all_loops(
    int                                   num_nodes,
    const std::vector<Eigen::Vector2i>&   topo,
    std::vector<std::vector<int>>&        loops)
{
    std::vector<std::vector<int>>          G(num_nodes);
    std::unordered_map<int, std::set<int>> point_neighbor;
    std::unordered_map<int, int>           point_degree;
    std::vector<bool>                      vis(num_nodes, false);
    std::vector<int>                       path;

    for (const auto& e : topo) {
        const int a = e.x(), b = e.y();
        G[a].push_back(b);
        G[b].push_back(a);
        point_neighbor[a].insert(b);
        point_neighbor[b].insert(a);
    }

    for (const auto& nb : point_neighbor)
        point_degree[nb.first] = static_cast<int>(nb.second.size());

    for (int i = 0; i < num_nodes; ++i) {
        if (!G[i].empty() && point_degree[i] > 0)
            detail::dfs_loop_iterative(i, vis, point_degree, G, path, loops);
    }

    return true;
}

// ================================================================
// 6. 一体化流水线
// ================================================================

/** @brief detect_loops() 的返回值 */
struct LoopDetectionResult {
    bool                               ok      = false;
    std::string                        message;
    DedupeResult                       dedup;  ///< 去重元信息
    std::vector<Eigen::Vector2i>       topo;   ///< 去重后的拓扑边列表
    std::vector<std::vector<int>>      loops;  ///< 找到的所有闭环（规范点 ID）
    std::vector<int>                   dangling_edge_indices; ///< 未被任何环覆盖的拓扑边下标（空则全部成环）
};

/**
 * @brief 端点去重 + 绕环检测 完整流水线。
 *
 * 调用方只需传入一个面的边界 LineMesh 列表，函数将：
 *   1. 自适应合并近重端点（就地修改 boundaries 的首尾坐标）；
 *   2a. 识别自闭合曲线（去重后首尾规范 ID 相同），直接作为独立闭环加入 loops；
 *   2b. 对其余开放曲线构建端点拓扑图；
 *   3. DFS 在开放链边上提取所有闭环（追加到 loops）；
 *   4. 悬挂边检测：确保所有开放链边均已被某个闭环覆盖。
 *
 * 自闭合曲线场景：圆、椭圆等单曲线边界，OCC 拓扑将其首尾描述为同一顶点，
 * 或离散后 coord.front() ≈ coord.back() 被合并为同一规范点。
 * 这类曲线本身即为完整闭合环，以单节点列表 {id} 存入 loops，不参与 DFS。
 *
 * @param[in,out] boundaries 边界 LineMesh（端点坐标将被就地修改）
 * @return LoopDetectionResult
 */
inline LoopDetectionResult detect_loops(std::vector<TiGER::LineMesh>& boundaries)
{
    LoopDetectionResult result;

    if (boundaries.empty()) {
        result.message = "empty boundaries";
        return result;
    }

    // 1) 端点去重
    result.dedup = dedupe_endpoints(boundaries);

    // 2a) 识别自闭合曲线：去重后首尾规范 ID 相同，直接作为独立闭环
    const int N = static_cast<int>(boundaries.size());
    for (int i = 0; i < N; ++i) {
        if (result.dedup.canonical_id[2 * i] == result.dedup.canonical_id[2 * i + 1])
            result.loops.push_back({result.dedup.canonical_id[2 * i]});
    }
    const int n_self_closing = static_cast<int>(result.loops.size());

    // 2b) 构建拓扑边（build_topo_edges 内部跳过自闭合边，仅保留开放链）
    result.topo = build_topo_edges(result.dedup, N);

    if (result.topo.empty()) {
        // 所有边界曲线均已自闭合，拓扑合法
        if (n_self_closing > 0) {
            std::ostringstream oss;
            oss << "ok | " << n_self_closing << " self-closing loop(s)"
                << " | eps=" << result.dedup.merge_tol_used;
            result.ok      = true;
            result.message = oss.str();
        } else {
            result.message = "no valid topology edges after dedup";
        }
        return result;
    }

    // 3) DFS 寻环（仅处理开放链边，向 result.loops 追加）
    const int num_nodes = static_cast<int>(result.dedup.canonical_coords.size());
    get_all_loops(num_nodes, result.topo, result.loops);

    if (static_cast<int>(result.loops.size()) == n_self_closing) {
        // DFS 未能从开放链中找到任何新环
        result.message = "no loops found (graph may be disconnected or topology invalid)";
        return result;
    }

    // 4) 悬挂边检测：确保每条开放链边（topo 中的边）都被某个 DFS 闭环覆盖。
    //    单节点自闭合环（sz < 2）不参与开放链的覆盖关系，跳过。
    {
        std::set<std::pair<int, int>> loop_edges;
        for (const auto& loop : result.loops) {
            const int sz = static_cast<int>(loop.size());
            if (sz < 2) continue; // 自闭合环，跳过
            for (int k = 0; k < sz; ++k) {
                const int u = loop[k];
                const int v = loop[(k + 1) % sz];
                loop_edges.insert({std::min(u, v), std::max(u, v)});
            }
        }
        for (int i = 0; i < static_cast<int>(result.topo.size()); ++i) {
            const int a = result.topo[i].x();
            const int b = result.topo[i].y();
            if (!loop_edges.count({std::min(a, b), std::max(a, b)}))
                result.dangling_edge_indices.push_back(i);
        }
        if (!result.dangling_edge_indices.empty()) {
            std::ostringstream oss;
            oss << "dangling edge(s) detected: "
                << result.dangling_edge_indices.size()
                << " boundary curve(s) not part of any closed loop";
            result.message = oss.str();
            return result; // ok remains false
        }
    }

    std::ostringstream oss;
    oss << "ok | " << result.loops.size() << " loop(s) | "
        << result.dedup.num_merges << " endpoint-pair(s) merged"
        << " | eps=" << result.dedup.merge_tol_used;
    result.ok      = true;
    result.message = oss.str();
    return result;
}

} // namespace endpoint_dedup
