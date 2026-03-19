#pragma once

/**
 * @file endpoint_dedup.hpp
 * @brief 端点去重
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
 *
 * 绕环检测、悬挂链诊断等拓扑逻辑已拆分至 endpoint_loop_detect.hpp。
 */

#include "tiger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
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

} // namespace endpoint_dedup
