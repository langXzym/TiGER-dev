#pragma once

/**
 * @file endpoint_dedup.hpp
 * @brief 端点去重
 *
 * 解决问题：几何核（OCC）对曲面进行拓扑分类后，同一几何顶点可能在不同曲线端点处
 * 被描述为坐标极近但数值上不完全相同的两个点。这导致后续绕环 DFS 无法正确成环。
 *
 * 核心策略：
 *   - 只对 boundaries 中每条 LineMesh 的首尾端点做规范化；
 *   - 采用自适应阈值 eps = min_segment_length × 0.1 作为风险告警阈值；
 *   - 端点合并使用 O(n^2) 暴力最近邻策略：每个端点都与其最近端点并查集合并；
 *   - 若最近距离 > eps，报警但仍执行合并；
 *   - 并查集分量坐标取分量中点（均值）并仅写回各 LineMesh 的首尾端点。
 *
 * 绕环检测、悬挂链诊断等拓扑逻辑已拆分至 endpoint_loop_detect.hpp。
 */

#include "tiger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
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
    double                                 merge_tol_used = 0.0; ///< 实际使用的合并阈值
    int                                    num_merges     = 0;   ///< 发生合并的配对数
    int                                    num_endpoints  = 0;   ///< 合并前端点总数（每条曲线首尾）
    std::vector<MergeRecord>               merge_log;            ///< 每次实际合并的详情
};

// ================================================================
// 3. 核心去重函数
// ================================================================

/**
 * @brief 对一组 LineMesh 的首尾端点进行自适应精准合并。
 *
 * 对 boundaries 中每条 LineMesh 的首尾端点做规范化（中间点不改）。
 * 每个端点选择其最近端点进行并查集合并，若最近距离超过 eps 则报警但不阻断。
 * 自闭合曲线（如整圆）仅有首尾端点时也可在该策略下被合并。
 *
 * 算法：O(E^2) 暴力最近邻 + Union-Find，E 为所有曲线端点数。
 *
 * @param[in,out] boundaries  边界 LineMesh 列表（仅首尾端点将被就地修改为规范坐标）
 * @return DedupeResult       合并元信息
 */
inline DedupeResult dedupe_endpoints(std::vector<TiGER::LineMesh>& boundaries,
            std::vector<std::vector<int>>& topo_surf_to_curves_,
            std::ostream* log_stream = nullptr)
{
    topoMap::init_global_map(boundaries);
    DedupeResult result;
    const int N = static_cast<int>(boundaries.size());
    if (N == 0)
        return result;

    struct EndpointRef {
        int lm_idx = -1;
        int pt_idx = -1;
    };

    std::vector<EndpointRef> endpoint_refs;
    endpoint_refs.reserve(static_cast<std::size_t>(N) * 2);
    for (int i = 0; i < N; ++i) {
        const int sz = static_cast<int>(boundaries[i].coord.size());
        if (sz <= 0)
            continue;
        endpoint_refs.push_back({i, 0});
        if (sz > 1)
            endpoint_refs.push_back({i, sz - 1});
    }

    const int total_endpoints = static_cast<int>(endpoint_refs.size());
    result.num_endpoints = total_endpoints;
    if (total_endpoints == 0)
        return result;

    std::vector<std::array<double, 3>> endpoint_pts(total_endpoints);
    for (int i = 0; i < total_endpoints; ++i) {
        const auto& ref = endpoint_refs[i];
        endpoint_pts[i] = boundaries[ref.lm_idx].coord[ref.pt_idx];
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

    // ---- 步骤 3：O(E^2) 暴力最近邻并查集 ----
    UnionFind uf(total_endpoints);
    for (int i = 0; i < total_endpoints; ++i) {
        const auto& pi = endpoint_pts[i];
        const int   lm_i = endpoint_refs[i].lm_idx;

        int best_j = -1;
        double best_dist2_any = std::numeric_limits<double>::max();

        for (int j = 0; j < total_endpoints; ++j) {
            if (j == i)
                continue;
            const auto& pj = endpoint_pts[j];
            const double dx = pi[0] - pj[0];
            const double dy = pi[1] - pj[1];
            const double dz = pi[2] - pj[2];
            const double dist2 = dx * dx + dy * dy + dz * dz;

            if (dist2 < best_dist2_any) {
                best_dist2_any = dist2;
                best_j = j;
            }
        }

        if (best_j < 0)
            continue;
        
        const double dist = std::sqrt(best_dist2_any);
        if (dist > eps) {
            std::ostream* out = log_stream ? log_stream : &std::cerr;
            (*out) << "[endpoint_dedup] warning: forced endpoint merge over eps"
                   << " | dist=" << dist
                   << " | eps=" << eps
                   << " | A=(lm" << endpoint_refs[i].lm_idx
                   << ",pt" << endpoint_refs[i].pt_idx << ")"
                   << " | B=(lm" << endpoint_refs[best_j].lm_idx
                   << ",pt" << endpoint_refs[best_j].pt_idx << ")"
                   << std::endl;
        }

        if (!uf.same(i, best_j)) {
            uf.unite(i, best_j);
            ++result.num_merges;
            result.merge_log.push_back(
                {endpoint_refs[i].lm_idx, endpoint_refs[i].pt_idx,
                 endpoint_refs[best_j].lm_idx, endpoint_refs[best_j].pt_idx,
                 endpoint_pts[i], endpoint_pts[best_j], dist});
        }
    }

    // for(int i = 0; i < total_endpoints; ++i) {
    //     if (best_match[i] >= 0) {
    //         if(best_match[best_match[i]] == i) {
    //             int j = best_match[i];
    //             double dx = endpoint_pts[i][0] - endpoint_pts[j][0];
    //             double dy = endpoint_pts[i][1] - endpoint_pts[j][1];
    //             double dz = endpoint_pts[i][2] - endpoint_pts[j][2];
    //             double dist2 = dx * dx + dy * dy + dz * dz;
    //             const double dist = std::sqrt(dist2);
    //             if(dist > eps) {
    //                 std::cerr << "[endpoint_dedup] warning: forced endpoint merge over eps"
    //                           << " | dist=" << dist
    //                           << " | eps=" << eps
    //                           << " | A=(lm" << endpoint_refs[i].lm_idx
    //                           << ",pt" << endpoint_refs[i].pt_idx << ")"
    //                           << " | B=(lm" << endpoint_refs[j].lm_idx
    //                           << ",pt" << endpoint_refs[j].pt_idx << ")"
    //                           << std::endl;
    //             }
    //             if (!uf.same(i, j)) {
    //                 uf.unite(i, j);
    //                 ++result.num_merges;
    //                 result.merge_log.push_back(
    //                     {endpoint_refs[i].lm_idx, endpoint_refs[i].pt_idx,
    //                      endpoint_refs[j].lm_idx, endpoint_refs[j].pt_idx,
    //                      endpoint_pts[i], endpoint_pts[j], dist});
    //             }
    //         }
    //     }
    // }

    // ---- 步骤 4：分量中点 ----
    struct RootAccum {
        std::array<double, 3> sum {{0.0, 0.0, 0.0}};
        int count = 0;
    };
    std::unordered_map<int, RootAccum> root_accum;
    root_accum.reserve(static_cast<std::size_t>(total_endpoints));
    for (int i = 0; i < total_endpoints; ++i) {
        const int root = uf.find(i);
        auto& acc = root_accum[root];
        acc.sum[0] += endpoint_pts[i][0];
        acc.sum[1] += endpoint_pts[i][1];
        acc.sum[2] += endpoint_pts[i][2];
        ++acc.count;
    }

    std::unordered_map<int, std::array<double, 3>> root_midpoint;
    root_midpoint.reserve(root_accum.size());
    for (auto& kv : root_accum) {
        const int root = kv.first;
        const auto& acc = kv.second;
        std::array<double, 3> mid {{
            acc.sum[0] / static_cast<double>(acc.count),
            acc.sum[1] / static_cast<double>(acc.count),
            acc.sum[2] / static_cast<double>(acc.count)}};
        root_midpoint[root] = mid;
    }

    // ---- 步骤 5：仅写回每条 LineMesh 的首尾端点 ----
    for (int i = 0; i < total_endpoints; ++i) {
        const int root = uf.find(i);
        const auto it = root_midpoint.find(root);
        if (it == root_midpoint.end())
            continue;
        const auto& ref = endpoint_refs[i];
        boundaries[ref.lm_idx].coord[ref.pt_idx] = it->second;
    }

    return result;
}

struct Idcoord{
    int id;
    std::array<double, 3> coord;
};

struct IdLineMesh{
    std::vector<Idcoord> id_coords;
    TiGER::LineMesh lm;
    IdLineMesh(const TiGER::LineMesh& line_mesh) : lm(line_mesh) {}
};

struct curve_index{
    int curveId;
    int index;
};

struct topoMap{
public:
    std::unordered_map<int,int> curve_gtol;    
    std::unordered_map<int,int> curve_ltog;
    std::vector<IdLineMesh> idBoundaries;

    topoMap(const std::unordered_map<int,int>& curve_ltog_,
            const std::unordered_map<int,int>& curve_gtol_)
    {
        curve_ltog = curve_ltog_;
        curve_gtol = curve_gtol_;
    }

    topoMap(std::vector<int>& topo_surf_to_curves){
        int curve_count = 0;
        for (const auto& curve_id : topo_surf_to_curves) {
            curve_ltog[curve_count] = curve_id;
            curve_gtol[curve_id] = curve_count;
            idBoundaries.emplace_back(global_idLineMeshes[curve_id]);
            ++curve_count;
        }
    }

    static std::vector<IdLineMesh> global_idLineMeshes;
    static std::unordered_map<int, curve_index> coordId_to_gcurveIndex;
    static void init_global_map(const std::vector<TiGER::LineMesh>& lineMeshes){
        // global_IdLineMeshes.reserve(boundaries.size());
        int offset = 0;
        for (int i = 0; i < static_cast<int>(lineMeshes.size()); ++i) {
            global_idLineMeshes.emplace_back(IdLineMesh(lineMeshes[i]));
            for(int j = 0; j < static_cast<int>(lineMeshes[i].coord.size()); ++j){
                int global_id = offset + j;
                global_idLineMeshes.back().id_coords.push_back({global_id, lineMeshes[i].coord[j]});
                coordId_to_gcurveIndex[global_id] = curve_index{i,j};
            }
            offset += lineMeshes[i].coord.size();
        }
    }
};
} // namespace endpoint_dedup
