#pragma once

/**
 * @file endpoint_dedup.hpp
 * @brief 端点去重与绕环检测
 *
 * 解决问题：几何核（OCC）对曲面进行拓扑分类后，同一几何顶点可能在不同曲线端点处
 * 被描述为坐标极近但数值上不完全相同的两个点。这导致后续绕环 DFS 无法正确成环。
 *
 * 核心策略：
 *   - 对 boundaries 中所有 LineMesh 的全部 coord（非只有首尾端点）做全量去重；
 *   - 采用自适应阈值 eps = min_segment_length × 0.1，基于网格哈希实现近邻搜索（O(M) 均摊）；
 *     理由：自闭合曲线首尾距离 ≈ OCC 浮点噪声（~1e-9），远小于 eps；
 *           相距 >> eps 的点不会被误合并。
 *   - 用 Union-Find 聚类后写回所有 LineMesh 的全部 coord（规范坐标全局一致）。
 *   - 对每条 LineMesh 的 segments（或隐式顺序边）建段级拓扑边，DFS 寻环。
 *   - 每个环对应一条 LineMesh（loops_lm），含按绕环顺序排列的规范点坐标。
 */

#include "tiger.h"

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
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
 * canonical_id_map[i][j] = boundaries[i].coord[j] 经去重后的规范点 ID。
 * canonical_coords[id]   = 规范点 ID 对应的 3D 坐标。
 */
/// 一次点合并的详细记录
struct MergeRecord {
    int    lm_a;  ///< 点 A 所在的 LineMesh 下标
    int    pt_a;  ///< 点 A 在 boundaries[lm_a].coord 中的下标
    int    lm_b;  ///< 点 B 所在的 LineMesh 下标
    int    pt_b;  ///< 点 B 在 boundaries[lm_b].coord 中的下标
    std::array<double, 3> coord_a; ///< 原始坐标 A
    std::array<double, 3> coord_b; ///< 原始坐标 B
    double dist;                   ///< 两点距离
};

struct DedupeResult {
    std::vector<std::vector<int>>          canonical_id_map; ///< [lm_idx][pt_idx] → 规范点 ID
    std::vector<std::array<double, 3>>     canonical_coords; ///< 规范点坐标（去重后唯一）
    double                                 merge_tol_used = 0.0; ///< 实际使用的合并阈值
    int                                    num_merges     = 0;   ///< 发生合并的配对数
    int                                    num_endpoints  = 0;   ///< 合并前点总数（所有 coord 之和）
    std::vector<MergeRecord>               merge_log;            ///< 每次实际合并的详情
};

// ================================================================
// 3. 核心去重函数
// ================================================================

/**
 * @brief 对一组 LineMesh 的所有坐标点进行自适应精准合并。
 *
 * 对 boundaries 中每条 LineMesh 的全部 coord 做全量去重（不只是首尾端点）。
 * 不同 LineMesh 在几何上共享的顶点（如曲线交汇处的近重点）会被合并为同一规范点。
 * 自闭合曲线（如整圆）首尾 ≈ 同一点，去重后得到相同规范 ID，其各段在拓扑图中
 * 自然形成闭合回路，DFS 可直接找到该环。
 *
 * 算法：以 eps 为格子大小的网格哈希 + Union-Find，平均 O(M) 复杂度，
 * 其中 M 为所有 LineMesh 的 coord 总数。
 *
 * @param[in,out] boundaries  边界 LineMesh 列表（所有 coord 将被就地修改为规范坐标）
 * @return DedupeResult       合并元信息
 */
inline DedupeResult dedupe_endpoints(std::vector<TiGER::LineMesh>& boundaries)
{
    DedupeResult result;
    const int N = static_cast<int>(boundaries.size());
    if (N == 0)
        return result;

    // ---- 步骤 1：构建平坦坐标表（flat_pts）及逆映射 ----
    std::vector<int> offset(N + 1, 0);
    for (int i = 0; i < N; ++i)
        offset[i + 1] = offset[i] + static_cast<int>(boundaries[i].coord.size());
    const int total_pts = offset[N];
    result.num_endpoints = total_pts;
    if (total_pts == 0)
        return result;

    std::vector<std::array<double, 3>> flat_pts(total_pts);
    std::vector<int>                   flat_to_lm(total_pts);
    std::vector<int>                   flat_to_pt(total_pts);
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < static_cast<int>(boundaries[i].coord.size()); ++j) {
            const int fi   = offset[i] + j;
            flat_pts[fi]   = boundaries[i].coord[j];
            flat_to_lm[fi] = i;
            flat_to_pt[fi] = j;
        }
    }

    // ---- 步骤 2：计算自适应阈值 eps = d_min_seg * 0.1 ----
    double d_min_seg = std::numeric_limits<double>::max();
    for (int i = 0; i < N; ++i) {
        const auto& lm = boundaries[i];
        if (!lm.segments.empty()) {
            for (const auto& seg : lm.segments) {
                const auto& a  = lm.coord[seg[0]];
                const auto& b  = lm.coord[seg[1]];
                const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
                const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d > 0.0 && d < d_min_seg)
                    d_min_seg = d;
            }
        } else {
            // segments是空的，是否会出问题？
            for (std::size_t k = 1; k < lm.coord.size(); ++k) {
                const auto& a  = lm.coord[k - 1];
                const auto& b  = lm.coord[k];
                const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
                const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d > 0.0 && d < d_min_seg)
                    d_min_seg = d;
            }
        }
    }
    if (d_min_seg == std::numeric_limits<double>::max() || d_min_seg <= 0.0)
        d_min_seg = 1.0;
    const double eps      = d_min_seg * 0.1;
    result.merge_tol_used = eps;

    // ---- 步骤 3：网格哈希 + Union-Find 聚类（O(M) 平均）----
    // 以 eps 为格子大小，对每个点检查相邻 3×3×3 = 27 个格子中的近邻点
    struct GridKey {
        std::int64_t ix, iy, iz;
        bool operator==(const GridKey& o) const {
            return ix == o.ix && iy == o.iy && iz == o.iz;
        }
    };
    struct GridKeyHash {
        std::size_t operator()(const GridKey& k) const {
            std::size_t h = 0;
            auto combine = [&](std::int64_t v) {
                h ^= std::hash<std::int64_t>{}(v) + 0x9e3779b9ull + (h << 6) + (h >> 2);
            };
            combine(k.ix); combine(k.iy); combine(k.iz);
            return h;
        }
    };
    const double inv_eps = 1.0 / eps;
    std::unordered_map<GridKey, std::vector<int>, GridKeyHash> grid;
    grid.reserve(static_cast<std::size_t>(total_pts) * 2);
    for (int i = 0; i < total_pts; ++i) {
        const auto& p = flat_pts[i];
        grid[{static_cast<std::int64_t>(std::floor(p[0] * inv_eps)),
              static_cast<std::int64_t>(std::floor(p[1] * inv_eps)),
              static_cast<std::int64_t>(std::floor(p[2] * inv_eps))}]
            .push_back(i);
    }

    UnionFind uf(total_pts);
    for (int i = 0; i < total_pts; ++i) {
        const auto& p = flat_pts[i];
        const std::int64_t cx = static_cast<std::int64_t>(std::floor(p[0] * inv_eps));
        const std::int64_t cy = static_cast<std::int64_t>(std::floor(p[1] * inv_eps));
        const std::int64_t cz = static_cast<std::int64_t>(std::floor(p[2] * inv_eps));
        for (std::int64_t ddx = -1; ddx <= 1; ++ddx)
        for (std::int64_t ddy = -1; ddy <= 1; ++ddy)
        for (std::int64_t ddz = -1; ddz <= 1; ++ddz) {
            auto it = grid.find({cx + ddx, cy + ddy, cz + ddz});
            if (it == grid.end()) continue;
            for (int j : it->second) {
                if (j <= i) continue;
                const double dx   = p[0] - flat_pts[j][0];
                const double dy   = p[1] - flat_pts[j][1];
                const double dz   = p[2] - flat_pts[j][2];
                const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dist < eps && !uf.same(i, j)) {
                    uf.unite(i, j);
                    ++result.num_merges;
                    result.merge_log.push_back(
                        {flat_to_lm[i], flat_to_pt[i],
                         flat_to_lm[j], flat_to_pt[j],
                         flat_pts[i], flat_pts[j], dist});
                }
            }
        }
    }

    // ---- 步骤 4：分配规范 ID（组内首个成员的坐标作为代表） ----
    std::unordered_map<int, int> root_to_cid;
    result.canonical_id_map.resize(N);
    for (int i = 0; i < N; ++i)
        result.canonical_id_map[i].resize(
            static_cast<std::size_t>(boundaries[i].coord.size()));
    for (int fi = 0; fi < total_pts; ++fi) {
        const int root = uf.find(fi);
        auto      it   = root_to_cid.find(root);
        int       cid;
        if (it == root_to_cid.end()) {
            cid = static_cast<int>(result.canonical_coords.size());
            result.canonical_coords.push_back(flat_pts[fi]);
            root_to_cid[root] = cid;
        } else {
            cid = it->second;
        }
        result.canonical_id_map[flat_to_lm[fi]][flat_to_pt[fi]] = cid;
    }

    // ---- 步骤 5：将规范坐标写回所有 LineMesh 的全部 coord ----
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < static_cast<int>(boundaries[i].coord.size()); ++j) {
            boundaries[i].coord[j] =
                result.canonical_coords[result.canonical_id_map[i][j]];
        }
    }

    return result;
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
 * @brief 在给定拓扑图上寻找所有闭环，并收集悬挂链。
 *
 * 对应 loop.cpp 中的 GetAllLoop_noRecursion，但接口改为接受
 * std::vector<Eigen::Vector2i> 形式的边列表。
 *
 * 悬挂链检测策略：
 *   DFS 寻环时每找到一个环就将环上所有节点的 point_degree -= 2，
 *   循环结束后 point_degree > 0 的节点即未被任何环完全消耗（悬挂结构）。
 *   从 point_degree == 1 的节点（悬挂端点）出发，沿 point_degree > 0
 *   的邻居贪心延伸，直到无法继续，收集出完整悬挂链。
 *   同一悬挂链不重复收录（通过已访问标记控制）。
 *
 * @param num_nodes       节点总数（= DedupeResult::canonical_coords.size()）
 * @param topo            边列表
 * @param[out] loops          找到的所有闭环（节点 ID 序列）
 * @param[out] dangling_chains 悬挂链，每条链为按延伸顺序排列的节点 ID 序列
 * @return true
 */
inline bool get_all_loops(
    int                                    num_nodes,
    const std::vector<Eigen::Vector2i>&    topo,
    std::vector<std::vector<int>>&         loops,
    std::vector<std::vector<int>>&         dangling_chains)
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

    // ------------------------------------------------------------------
    // 悬挂链检测
    // DFS 结束后 point_degree 的残量反映了「未被任何环消耗的度数」：
    //   - 环上节点每次入环消耗 2 度，若初始度 == 2 则归零；
    //   - 度仍 > 0 的节点属于悬挂结构。
    // 从度 == 1 的悬挂端点出发，沿度 > 0 的邻居贪心延伸，
    // 直到找不到可延伸的邻居为止。
    // ------------------------------------------------------------------
    std::vector<bool> dang_vis(num_nodes, false);

    for (int start = 0; start < num_nodes; ++start) {
        // 悬挂端点：point_degree 残量为 1，且尚未被收录到某条链
        if (point_degree.count(start) == 0) continue;
        if (point_degree[start] != 1)       continue;
        if (dang_vis[start])                continue;

        std::vector<int> chain;
        int cur  = start;
        int prev = -1;
        while (true) {
            dang_vis[cur] = true;
            chain.push_back(cur);

            // 寻找下一个：邻居中 degree > 0 且未回到上一个节点
            int next = -1;
            for (int nb : G[cur]) {
                if (nb == prev) continue;
                if (point_degree.count(nb) && point_degree[nb] > 0 && !dang_vis[nb]) {
                    next = nb;
                    break;
                }
            }
            if (next == -1) break; // 到达链的另一端（或无路可走）
            prev = cur;
            cur  = next;
        }

        if (chain.size() >= 2)
            dangling_chains.push_back(std::move(chain));
    }

    return true;
}

// ================================================================
// 6. 一体化流水线
// ================================================================

/** @brief detect_loops() 的返回值 */
struct DuplicateTopoEdgeRecord {
    int boundary_idx = -1;
    int segment_idx  = -1;
    int local_start  = -1;
    int local_end    = -1;
    int canonical_a  = -1;
    int canonical_b  = -1;
};

struct LoopDetectionResult {
    bool                               ok      = false;
    std::string                        message;
    DedupeResult                       dedup;           ///< 去重元信息
    std::vector<Eigen::Vector2i>       topo;            ///< 去重后的段级拓扑边列表
    std::vector<DuplicateTopoEdgeRecord> duplicate_topo_edges; ///< 建图时被无向去重丢弃的重复边
    std::vector<std::vector<int>>      loops;           ///< 找到的所有闭环（规范点 ID 序列）
    std::vector<TiGER::LineMesh>       loops_lm;        ///< 每个闭环按绕环顺序拼成的 LineMesh
    /// 悬挂链：每条链为按延伸顺序排列的规范点 ID 序列（链端度为 1，内部度可 > 2）。
    /// 原 dangling_edge_indices（topo 下标列表）已替换为更直观的链式结构。
    std::vector<std::vector<int>>      dangling_chains;
    std::vector<TiGER::LineMesh>       dangling_chains_lm;  ///< 每条悬挂链对应的 LineMesh（与 dangling_chains 一一对应）
    std::vector<TiGER::LineMesh>*      boundaries = nullptr; ///< 对应的原边界线，非 owning
};

/**
 * @brief 全量点去重 + 段级拓扑 + 绕环检测 完整流水线。
 *
 * 调用方只需传入一个面的边界 LineMesh 列表，函数将：
 *   1. 对所有 LineMesh 的全部 coord 做自适应全量去重（就地修改 boundaries 的 coord）；
 *   2. 对每条 LineMesh 的 segments（或隐式顺序边）建段级拓扑边；
 *      自闭合曲线（首尾规范 ID 相同）的各段在图中自然形成回路，不再特殊处理；
 *   3. DFS 在点级拓扑图上提取所有闭环（loops）；
 *   4. 悬挂边检测：确保所有段级拓扑边均已被某个闭环覆盖；
 *   5. 为每个闭环按绕环顺序构建对应的 LineMesh（loops_segments）。
 *
 * @param[in,out] boundaries 边界 LineMesh（coord 将被就地修改为规范坐标）
 * @return LoopDetectionResult
 */
inline LoopDetectionResult detect_loops(std::vector<TiGER::LineMesh>& boundaries)
{
    LoopDetectionResult result;
    result.boundaries = &boundaries;

    if (boundaries.empty()) {
        result.message = "empty boundaries";
        return result;
    }

    // 1) 全量点去重
    result.dedup = dedupe_endpoints(boundaries);

    // 2) 枚举每条 LineMesh 的各个段，建段级拓扑边（规范 ID 级，自动去重）
    const int N = static_cast<int>(boundaries.size());
    std::set<std::pair<int, int>> seen_topo_edges;
    for (int i = 0; i < N; ++i) {
        const auto& lm     = boundaries[i];
        const auto& id_map = result.dedup.canonical_id_map[i];
        if (id_map.empty()) continue;

        auto add_edge = [&](int a, int b, int segment_idx, int local_start, int local_end) {
            if (a == b) return;
            const auto key = std::make_pair(std::min(a, b), std::max(a, b));
            if (seen_topo_edges.insert(key).second) {
                result.topo.emplace_back(a, b);
            } else {
                result.duplicate_topo_edges.push_back(
                    {i, segment_idx, local_start, local_end, a, b});
            }
        };

        if (!lm.segments.empty()) {
            for (int seg_idx = 0; seg_idx < static_cast<int>(lm.segments.size()); ++seg_idx) {
                const auto& seg = lm.segments[seg_idx];
                const int s0 = seg[0], s1 = seg[1];
                if (s0 < 0 || s1 < 0 ||
                    s0 >= static_cast<int>(id_map.size()) ||
                    s1 >= static_cast<int>(id_map.size())) continue;
                add_edge(id_map[s0], id_map[s1], seg_idx, s0, s1);
            }
        } else {
            // 目前可能是走到出现了问题，因为segments是空的。
            for (int j = 1; j < static_cast<int>(id_map.size()); ++j)
                add_edge(id_map[j - 1], id_map[j], j - 1, j - 1, j);
        }
    }

    // 3) DFS 寻环 + 悬挂链收集
    const int num_nodes = static_cast<int>(result.dedup.canonical_coords.size());
    get_all_loops(num_nodes, result.topo, result.loops, result.dangling_chains);

    if (result.loops.empty()) {
        result.message = "no loops found (graph may be disconnected or topology invalid)";
        return result;
    }

    // 4) 无论最终是否因 dangling 失败，都先构建 loops_lm，便于诊断输出。
    result.loops_lm.resize(result.loops.size());
    for (int li = 0; li < static_cast<int>(result.loops.size()); ++li) {
        const auto& loop_nodes = result.loops[li];
        TiGER::LineMesh lm;
        const int sz = static_cast<int>(loop_nodes.size());
        lm.coord.reserve(sz);
        for (int vid : loop_nodes)
            lm.coord.push_back(result.dedup.canonical_coords[vid]);
        lm.segments.reserve(sz);
        for (int k = 0; k < sz; ++k)
            lm.segments.push_back({k, (k + 1) % sz});
        result.loops_lm[li] = std::move(lm);
    }

    // 5) 悬挂边检测：get_all_loops 已将悬挂链写入 dangling_chains；构建对应 LineMesh
    if (!result.dangling_chains.empty()) {
        result.dangling_chains_lm.resize(result.dangling_chains.size());
        for (int ci = 0; ci < static_cast<int>(result.dangling_chains.size()); ++ci) {
            const auto& chain = result.dangling_chains[ci];
            TiGER::LineMesh lm;
            const int sz = static_cast<int>(chain.size());
            lm.coord.reserve(sz);
            for (int vid : chain)
                lm.coord.push_back(result.dedup.canonical_coords[vid]);
            lm.segments.reserve(sz - 1);
            for (int k = 0; k < sz - 1; ++k)
                lm.segments.push_back({k, k + 1}); // 链是开放的，不闭合
            result.dangling_chains_lm[ci] = std::move(lm);
        }
        std::ostringstream oss;
        oss << "dangling edge(s) detected: "
            << result.dangling_chains.size()
            << " chain(s) not part of any closed loop";
        result.message = oss.str();
        return result; // ok remains false
    }

    std::ostringstream oss;
    oss << "ok | " << result.loops.size() << " loop(s) | "
        << result.dedup.num_merges << " point-pair(s) merged"
        << " | eps=" << result.dedup.merge_tol_used;
    result.ok      = true;
    result.message = oss.str();
    return result;
}

} // namespace endpoint_dedup
