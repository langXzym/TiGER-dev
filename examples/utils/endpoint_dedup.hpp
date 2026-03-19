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
#include "endpoint_loop_detect.hpp"
#include "surface_mesh_utils.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <unordered_map>
#include <vector>

// ================================================================
// 选择合并策略宏 (1 启用方案 A; 0 启用方案 B)
// ================================================================
#ifndef USE_DEDUP_PLAN_A
#define USE_DEDUP_PLAN_A 1
#endif

// 方案 A 专用选项：如果为 1，则仅执行绕环与相交检测，不做任何点的实际合并和坐标修改
#ifndef USE_DEDUP_PLAN_A_CHECK_ONLY
#define USE_DEDUP_PLAN_A_CHECK_ONLY 1
#endif

namespace endpoint_dedup {

struct Idcoord{
    int id;
    std::array<double, 3> coord;
};

struct IdLineMesh{
    std::vector<Idcoord> id_coord;
    TiGER::LineMesh toLineMesh(){
        TiGER::LineMesh lm;
        for(const auto& idcoord : id_coord){
            lm.coord.push_back(idcoord.coord);
        }
        for(int i = 0; i + 1 < lm.coord.size(); ++i){
            lm.segments.push_back({i, i + 1});
        }
        return lm;
    }
};

struct curve_index{
    int curveId;
    int index;
};

struct topoMap{
public:
    std::unordered_map<int,int> curve_gtol;    
    std::unordered_map<int,int> curve_ltog;
    std::vector<IdLineMesh> idLineMeshes;

    // topoMap(const std::unordered_map<int,int>& curve_ltog_,
    //         const std::unordered_map<int,int>& curve_gtol_)
    // {
    //     curve_ltog = curve_ltog_;
    //     curve_gtol = curve_gtol_;
    // }

    topoMap(std::vector<int>& curves){
        int curve_count = 0;
        for (const auto& curve_id : curves) {
            curve_ltog[curve_count] = curve_id;
            curve_gtol[curve_id] = curve_count;
            idLineMeshes.emplace_back(global_idLineMeshes()[curve_id]);
            ++curve_count;
        }
    }
    void coord_write(const int global_id, std::array<double, 3>& coord){
        auto it = coordId_to_gcurveIndex().find(global_id);
        if(it != coordId_to_gcurveIndex().end()){
            int gcurveId = it->second.curveId;
            int index = it->second.index;
            global_idLineMeshes()[gcurveId].id_coord[index].coord = coord;
            auto gtol_it = curve_gtol.find(gcurveId);
            if(gtol_it != curve_gtol.end()){
                int lcurveId = gtol_it->second;
                // lcurveId = curve_gtol[gcurveId];
                idLineMeshes[lcurveId].id_coord[index].coord = coord;
            }
            id_to_coord()[global_id] = coord;
        }
    }

    curve_index coorId_to_lcurveIndex(const int global_id){
        auto it = coordId_to_gcurveIndex().find(global_id);
        if(it != coordId_to_gcurveIndex().end()){
            int gcurveId = it->second.curveId;
            int index = it->second.index;
            int lcurveId = curve_gtol[gcurveId];
            return curve_index{lcurveId, index};
        }
        return curve_index{-1, -1};
    }

    static int& global_count(){
        static int value = 0;
        return value;
    }
    static std::unordered_map<int, std::array<double, 3>>& id_to_coord(){
        static std::unordered_map<int, std::array<double, 3>> value;
        return value;
    }
    static std::vector<IdLineMesh>& global_idLineMeshes(){
        static std::vector<IdLineMesh> value;
        return value;
    }
    static std::unordered_map<int, curve_index>& coordId_to_gcurveIndex(){
        static std::unordered_map<int, curve_index> value;
        return value;
    }
    static void init_global_map(const std::vector<TiGER::LineMesh>& lineMeshes){
        // global_IdLineMeshes.reserve(boundaries.size());
        int offset = 0;
        global_idLineMeshes().assign(lineMeshes.size(), IdLineMesh());
        id_to_coord().clear();
        coordId_to_gcurveIndex().clear();
        for (int i = 0; i < static_cast<int>(lineMeshes.size()); ++i) {
            for(int j = 0; j < static_cast<int>(lineMeshes[i].coord.size()); ++j){
                int global_id = offset + j;
                id_to_coord()[global_id] = lineMeshes[i].coord[j];
                global_idLineMeshes()[i].id_coord.push_back({global_id, lineMeshes[i].coord[j]});
                coordId_to_gcurveIndex()[global_id] = curve_index{i,j};
            }
            offset += lineMeshes[i].coord.size();
        }
        global_count() = offset;
    }
};

// ================================================================
// 1. Union-Find（路径压缩 + 按秩合并）
// ================================================================

struct UnionFind {
    std::vector<int> parent;
    std::vector<std::vector<int>> ids; // 每个分量包含的原始 ID 列表

    explicit UnionFind(int n) : parent(n), ids(n, std::vector<int>())
    {
        for (int i = 0; i < n; ++i){
            parent[i] = i;
            ids[i].push_back(i);
        }
    }

    int find(int x)
    {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]]; // 路径减半
            x         = parent[x];
        }
        return x;
    }

    void unite(int a, int b, topoMap* topo = nullptr)
    {
        int x = a,y = b;
        a = find(a);
        b = find(b);
        if (a == b)
            return;
        if (ids[a] < ids[b])
            std::swap(a, b);
        parent[b] = a;
        if(topo){
            for(auto idx: ids[b]){
                topo->coord_write(idx, topoMap::id_to_coord()[a]);
            }
        }
        ids[a].insert(ids[a].end(), ids[b].begin(), ids[b].end());
        ids[b].clear();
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
    bool check_ok = true; ///< 合并后检查结果（如 self-intersection 检测），true=通过，false=未通过
};

inline double get_eps_by_min(std::vector<TiGER::LineMesh>& boundaries) {
    double d_min_seg = std::numeric_limits<double>::max();
    for (const auto& lm : boundaries) {
        for (std::size_t k = 1; k < lm.coord.size(); ++k) {
            const auto& a  = lm.coord[k - 1];
            const auto& b  = lm.coord[k];
            const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
            const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d > 0.0 && d < d_min_seg)
                d_min_seg = d;
        }
    }
    if (d_min_seg == std::numeric_limits<double>::max() || d_min_seg <= 0.0)
        d_min_seg = 1.0;
    return d_min_seg * 0.5;
};
inline double get_eps_by_avg(std::vector<TiGER::LineMesh>& boundaries) {
    double d_sum = 0.0;
    int count = 0;
    for (const auto& lm : boundaries) {
        for(std::size_t k = 1; k < lm.coord.size(); ++k) {
            const auto& a  = lm.coord[k - 1];
            const auto& b  = lm.coord[k];
            const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
            const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d > 0.0) {
                d_sum += d;
                count ++;
            }
        }
    }
    if (count > 0)
        return d_sum / count * 0.5;
    return 1.0;
};
inline double get_eps_by_max(std::vector<TiGER::LineMesh>& boundaries) {
    double d_max_seg = 0.0;
    for (const auto& lm : boundaries) {
        for (std::size_t k = 1; k < lm.coord.size(); ++k) {
            const auto& a  = lm.coord[k - 1];
            const auto& b  = lm.coord[k];
            const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
            const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d > d_max_seg)
                d_max_seg = d;
        }
    }
    if (d_max_seg <= 0.0)
        d_max_seg = 1.0;
    return d_max_seg * 0.5;
};

inline void dump_loop_fail_diag(
    std::ostream&                              log_buf,
    int                                        attempt,
    int                                        face_idx,
    const std::vector<TiGER::LineMesh>&        boundary,
    const endpoint_loop_detect::LoopDetectionResult& res)
{
    const auto& coords = res.canonical_coords;

    auto dump_id_sequence = [&](const std::vector<int>& ids, const char* indent) {
        log_buf << indent << "canonical_ids=[";
        for (int i = 0; i < static_cast<int>(ids.size()); ++i) {
            if (i > 0)
                log_buf << " -> ";
            log_buf << ids[i];
        }
        log_buf << "]\n";
    };

    log_buf << "\n============================================================\n";
    log_buf << "Surface Mesh Preprocess Diagnostic Log\n";
    log_buf << "============================================================\n";
    log_buf << "Attempt: " << attempt << "\n";
    log_buf << "Face Index: " << face_idx << "\n";
    log_buf << "Failure Reason: " << res.message << "\n";
    log_buf << "Canonical Node Count: " << coords.size() << "\n";

    log_buf << "\n1. Canonical Node Map (count=" << coords.size() << ")\n";
    // for (int node_id = 0; node_id < static_cast<int>(coords.size()); ++node_id) {
    //     const auto& p = coords[node_id];
    //     log_buf << "  node[" << node_id << "] = ("
    //              << p[0] << "," << p[1] << "," << p[2] << ")\n";
    // }

    log_buf << "\n2. Raw Boundaries (count=" << boundary.size() << ")\n";
    for (int k = 0; k < static_cast<int>(boundary.size()); ++k) {
        const auto& ids = res.canonical_id_map[k];
        log_buf << "  boundary[" << k << "] points=" << ids.size() << "\n";
        dump_id_sequence(ids, "    ");
    }

    log_buf << "\n3. Detected Loops (count=" << res.loops.size() << ")\n";
    for (int li = 0; li < static_cast<int>(res.loops.size()); ++li) {
        const auto& loop = res.loops[li];
        log_buf << "  loop[" << li << "] points=" << loop.size() << "\n";
        dump_id_sequence(loop, "    ");
    }

    log_buf << "\n4. Dangling Chains (count=" << res.dangling_chains.size() << ")\n";
    for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
        const auto& chain = res.dangling_chains[ci];
        log_buf << "  chain[" << ci << "] points=" << chain.size() << "\n";
        dump_id_sequence(chain, "    ");
    }

    log_buf << "\n5. Duplicate Topology Edges Dropped During Graph Build (count="
                << res.duplicate_topo_edges.size() << ")\n";
    for (int di = 0; di < static_cast<int>(res.duplicate_topo_edges.size()); ++di) {
        const auto& dup = res.duplicate_topo_edges[di];
        log_buf << "  duplicate[" << di << "] boundary=" << dup.boundary_idx
                    << ", canonical=(" << dup.canonical_a << "," << dup.canonical_b << ")\n";
    }

    if (!res.dangling_chains.empty() && !coords.empty()) {
        struct FreeEnd { int node; int chain; };
        std::vector<FreeEnd> free_ends;
        for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
            const auto& ch = res.dangling_chains[ci];
            free_ends.push_back({ch.front(), ci});
            if (static_cast<int>(ch.size()) > 1)
                free_ends.push_back({ch.back(), ci});
        }

        log_buf << "\n6. Free-End Gap Analysis\n";
        for (const auto& fe : free_ends) {
            const auto& pa = coords[fe.node];
            double      min_dist = std::numeric_limits<double>::max();
            int         nearest  = -1;

            const auto& same_chain = res.dangling_chains[fe.chain];
            for (const auto& fe2 : free_ends) {
                int j = fe2.node;
                if (j == fe.node)
                    continue;
                const auto& pb = coords[j];
                const double dx = pb[0] - pa[0];
                const double dy = pb[1] - pa[1];
                const double dz = pb[2] - pa[2];
                const double d  = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d < min_dist) {
                    min_dist = d;
                    nearest  = j;
                }
            }
            if (nearest < 0)
                continue;

            int pair_chain = -1;
            for (const auto& other : free_ends) {
                if (other.node == nearest) {
                    pair_chain = other.chain;
                    break;
                }
            }

            log_buf << "  chain[" << fe.chain << "] free_end_node=" << fe.node
                        << ", nearest_node=" << nearest
                        << ", gap=" << min_dist;
            if (pair_chain >= 0)
                log_buf << ", likely paired with chain[" << pair_chain << "] free end";
            log_buf << "\n";
        }
    } else {
        log_buf << "\n6. Free-End Gap Analysis\n";
        log_buf << "  No dangling chains or canonical nodes. Analysis skipped.\n";
    }

    log_buf << "[API] Face " << face_idx
                << " loop detection failed at attempt " << attempt << ": "
                << res.message << "\n";
}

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
inline DedupeResult dedupe_endpoints_plan_B(std::vector<TiGER::LineMesh>& boundaries,TiGER::Geometry& geometry, int attempt,std::ostream* log_stream = nullptr)
{
    std::vector<std::vector<int>>& topo_surf_to_curves_ = geometry.topo_surf_to_curves_;
    topoMap::init_global_map(boundaries);
    std::vector<IdLineMesh>& gidLineMeshes = topoMap::global_idLineMeshes();
    DedupeResult result;
    const int N = static_cast<int>(gidLineMeshes.size());
    if (N == 0)
        return result;

    std::vector<Idcoord> endpoint_refs;
    endpoint_refs.reserve(static_cast<std::size_t>(N) * 2);
    for (int i = 0; i < N; ++i) {
        const int sz = static_cast<int>(gidLineMeshes[i].id_coord.size());
        if (sz <= 0)
            continue;
        endpoint_refs.push_back(gidLineMeshes[i].id_coord[0]);
        if (sz > 1)
            endpoint_refs.push_back(gidLineMeshes[i].id_coord[sz - 1]);
    }

    const int total_endpoints = static_cast<int>(endpoint_refs.size());
    result.num_endpoints = total_endpoints;
    if (total_endpoints == 0)
        return result;
    // ---- 步骤 2：计算自适应阈值 eps ----
    const double eps      = get_eps_by_min(boundaries);
    result.merge_tol_used = eps;

    std::ostream& log_buf = log_stream ? *log_stream : std::cout;
    // ---- 步骤 3：O(E^2) 暴力最近邻并查集 ----
    UnionFind uf(topoMap::global_count());
    int surface_idx = -1;
    std::vector<std::vector<TiGER::LineMesh>> surface_boundaries(geometry.surfaces_.size());
    for(auto& curves : topo_surf_to_curves_) {
        surface_idx ++;
        topoMap topo(curves);
        auto& idBoundaries = topo.idLineMeshes;
        std::vector<Idcoord> endpoints;

        endpoints.reserve(static_cast<std::size_t>(idBoundaries.size()) * 2);

        for (int i = 0; i < static_cast<int>(idBoundaries.size()); ++i) {
            const int sz = static_cast<int>(idBoundaries[i].id_coord.size());
            if (sz <= 0) continue;
            endpoints.push_back(idBoundaries[i].id_coord[0]);
            if (sz > 1) endpoints.push_back(idBoundaries[i].id_coord[sz - 1]);
        }

        const int num_endpoints = static_cast<int>(endpoints.size());

        std::vector<bool> merged(num_endpoints, false);

        for (int i = 0; i < num_endpoints; ++i) {
            int best_j = -1;
            double best_dist2_any = std::numeric_limits<double>::max();
            for (int j = 0; j < num_endpoints; ++j) {
                if(j == i) continue;
                const auto& pi = endpoints[i].coord;
                const auto& pj = endpoints[j].coord;
                const double dx = pi[0] - pj[0];
                const double dy = pi[1] - pj[1];
                const double dz = pi[2] - pj[2];
                const double dist2 = dx * dx + dy * dy + dz * dz;
                if(dist2 < eps * eps) {
                    if (!uf.same(endpoints[i].id, endpoints[j].id)) {
                        uf.unite(endpoints[i].id, endpoints[j].id, &topo);
                        ++result.num_merges;
                    }
                    merged[i] = true;
                    merged[j] = true;
                }else if (dist2 < best_dist2_any) {
                    best_dist2_any = dist2;
                    best_j = j;
                }
            }
            if(!merged[i] && best_j >= 0) {
                const auto& pi = endpoints[i].coord;
                const auto& pj = endpoints[best_j].coord;
                const double dx = pi[0] - pj[0];
                const double dy = pi[1] - pj[1];
                const double dz = pi[2] - pj[2];
                const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                curve_index ci_i = topo.coorId_to_lcurveIndex(endpoints[i].id);
                curve_index ci_j = topo.coorId_to_lcurveIndex(endpoints[best_j].id);
                log_buf << "[endpoint_dedup] warning: forced endpoint merge over eps"
                        << " | dist=" << dist
                        << " | eps=" << eps
                        << " | A=(lm" << ci_i.curveId
                        << ",pt" << ci_i.index << ")"
                        << " | B=(lm" << ci_j.curveId
                        << ",pt" << ci_j.index << ")"
                        << std::endl;
                if (!uf.same(endpoints[i].id, endpoints[best_j].id)) {
                    uf.unite(endpoints[i].id, endpoints[best_j].id, &topo);
                    ++result.num_merges;
                }
                merged[i] = true;
                merged[best_j] = true;
            }
        }

        std::vector<Idcoord> unmerged_endpoints;
        for(int i = 0;i < num_endpoints;i ++){
            if(!merged[i]){
                unmerged_endpoints.push_back(endpoints[i]);
            }
        }
        
        if(!unmerged_endpoints.empty()){
            log_buf << "[endpoint_dedup] warning: " << unmerged_endpoints.size() << 
            " endpoint(s) not merged for surface " << surface_idx << " with curves: ";
            for(const auto& idcoord : unmerged_endpoints){
                curve_index ci = topo.coorId_to_lcurveIndex(idcoord.id);
                log_buf << "(lm" << ci.curveId << ",pt" << ci.index << ") " <<
                "coord = (" << idcoord.coord[0] << "," << idcoord.coord[1] << "," << idcoord.coord[2] << ") ";
            }
            log_buf << std::endl;
        }

        for(auto& idLineMesh : idBoundaries){
            surface_boundaries[surface_idx].push_back(idLineMesh.toLineMesh());
        }

        endpoint_loop_detect::LoopDetectionResult res = endpoint_loop_detect::detect_loops(surface_boundaries[surface_idx]);
        if (!res.ok) {
            log_buf << "[Dedup checker First] Face " << surface_idx
                        << " loop detection FAILED: " << res.message
                        << " -- preprocessing failed.\n";
            dump_loop_fail_diag(log_buf, attempt, surface_idx, surface_boundaries[surface_idx], res);
            result.check_ok = false;
            return result;
        }

        if (!surface_mesh_utils::check_boundary_self_intersection(
                geometry.surfaces_[surface_idx], surface_boundaries[surface_idx])) {
            log_buf << "[Dedup checker First] Face " << surface_idx
                        << " boundary self-intersection check FAILED -- preprocessing failed.\n";
            result.check_ok = false;
            return result;
        }
    }

    surface_boundaries.clear();
    surface_boundaries.resize(geometry.surfaces_.size());
    for(int i = 0;i < static_cast<int>(geometry.topo_surf_to_curves_.size());i ++){
        for(int curve_idx : geometry.topo_surf_to_curves_[i]){
            surface_boundaries[i].push_back(topoMap::global_idLineMeshes()[curve_idx].toLineMesh());
        }

        endpoint_loop_detect::LoopDetectionResult res = endpoint_loop_detect::detect_loops(surface_boundaries[i]);
        if (!res.ok) {
            log_buf << "[Dedup checker Second] Face " << i
                        << " loop detection FAILED: " << res.message
                        << " -- preprocessing failed.\n";
            result.check_ok = false;
            return result;
        }
        if (!surface_mesh_utils::check_boundary_self_intersection(
            geometry.surfaces_[i], surface_boundaries[i])) {
            log_buf << "[Dedup checker Second] Face " << i
                        << " boundary self-intersection check FAILED -- preprocessing failed.\n";
            result.check_ok = false;
            return result;
        }
    }
    // 将合并后的坐标全部写回 原boundaries（所有）
    auto& myboundaries = topoMap::global_idLineMeshes();
    for(int i = 0;i < boundaries.size();i ++){
        auto& lm = boundaries[i];
        for(int j = 0;j < lm.coord.size();j ++){
            lm.coord[j] = myboundaries[i].id_coord[j].coord;
        }
    }
    return result;


    // for (int i = 0; i < total_endpoints; ++i) {
    //     const auto& pi = endpoint_refs[i];
    //     const int   lm_i = endpoint_refs[i].

    //     int best_j = -1;
    //     double best_dist2_any = std::numeric_limits<double>::max();

    //     for (int j = 0; j < total_endpoints; ++j) {
    //         if (j == i)
    //             continue;
    //         const auto& pj = endpoint_pts[j];
    //         const double dx = pi[0] - pj[0];
    //         const double dy = pi[1] - pj[1];
    //         const double dz = pi[2] - pj[2];
    //         const double dist2 = dx * dx + dy * dy + dz * dz;

    //         if (dist2 < best_dist2_any) {
    //             best_dist2_any = dist2;
    //             best_j = j;
    //         }
    //     }

    //     if (best_j < 0)
    //         continue;
        
    //     const double dist = std::sqrt(best_dist2_any);
    //     if (dist > eps) {
    //         std::ostream* out = log_stream ? log_stream : &std::cerr;
    //         (*out) << "[endpoint_dedup] warning: forced endpoint merge over eps"
    //                << " | dist=" << dist
    //                << " | eps=" << eps
    //                << " | A=(lm" << endpoint_refs[i].lm_idx
    //                << ",pt" << endpoint_refs[i].pt_idx << ")"
    //                << " | B=(lm" << endpoint_refs[best_j].lm_idx
    //                << ",pt" << endpoint_refs[best_j].pt_idx << ")"
    //                << std::endl;
    //     }

    //     if (!uf.same(i, best_j)) {
    //         uf.unite(i, best_j);
    //         ++result.num_merges;
    //         result.merge_log.push_back(
    //             {endpoint_refs[i].lm_idx, endpoint_refs[i].pt_idx,
    //              endpoint_refs[best_j].lm_idx, endpoint_refs[best_j].pt_idx,
    //              endpoint_pts[i], endpoint_pts[best_j], dist});
    //     }
    // }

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
    // struct RootAccum {
    //     std::array<double, 3> sum {{0.0, 0.0, 0.0}};
    //     int count = 0;
    // };
    // std::unordered_map<int, RootAccum> root_accum;
    // root_accum.reserve(static_cast<std::size_t>(total_endpoints));
    // for (int i = 0; i < total_endpoints; ++i) {
    //     const int root = uf.find(i);
    //     auto& acc = root_accum[root];
    //     acc.sum[0] += endpoint_pts[i][0];
    //     acc.sum[1] += endpoint_pts[i][1];
    //     acc.sum[2] += endpoint_pts[i][2];
    //     ++acc.count;
    // }

    // std::unordered_map<int, std::array<double, 3>> root_midpoint;
    // root_midpoint.reserve(root_accum.size());
    // for (auto& kv : root_accum) {
    //     const int root = kv.first;
    //     const auto& acc = kv.second;
    //     std::array<double, 3> mid {{
    //         acc.sum[0] / static_cast<double>(acc.count),
    //         acc.sum[1] / static_cast<double>(acc.count),
    //         acc.sum[2] / static_cast<double>(acc.count)}};
    //     root_midpoint[root] = mid;
    // }

    // // ---- 步骤 5：仅写回每条 LineMesh 的首尾端点 ----
    // for (int i = 0; i < total_endpoints; ++i) {
    //     const int root = uf.find(i);
    //     const auto it = root_midpoint.find(root);
    //     if (it == root_midpoint.end())
    //         continue;
    //     const auto& ref = endpoint_refs[i];
    //     boundaries[ref.lm_idx].coord[ref.pt_idx] = it->second;
    // }

    // return result;
}

// ================================================================
// Plan A: 全局网格哈希去重方案
// ================================================================

struct UnionFindA {
    std::vector<int> parent, rank_;
    explicit UnionFindA(int n) : parent(n), rank_(n, 0) {
        for (int i = 0; i < n; ++i) parent[i] = i;
    }
    int find(int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }
    void unite(int a, int b) {
        a = find(a);
        b = find(b);
        if (a == b) return;
        if (rank_[a] < rank_[b]) std::swap(a, b);
        parent[b] = a;
        if (rank_[a] == rank_[b]) ++rank_[a];
    }
    bool same(int a, int b) { return find(a) == find(b); }
};

inline DedupeResult dedupe_endpoints_plan_A(std::vector<TiGER::LineMesh>& boundaries, TiGER::Geometry& geometry, int attempt, std::ostream* log_stream = nullptr)
{
    DedupeResult result;
    const int N = static_cast<int>(boundaries.size());
    if (N == 0) return result;

    std::vector<int> offset(N + 1, 0);
    for (int i = 0; i < N; ++i) {
        offset[i + 1] = offset[i] + static_cast<int>(boundaries[i].coord.size());
    }
    const int total_pts = offset[N];
    result.num_endpoints = total_pts;
    if (total_pts == 0) return result;

#if !USE_DEDUP_PLAN_A_CHECK_ONLY
    std::vector<std::array<double, 3>> flat_pts(total_pts);
    std::vector<int> flat_to_lm(total_pts);
    std::vector<int> flat_to_pt(total_pts);
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < static_cast<int>(boundaries[i].coord.size()); ++j) {
            const int fi = offset[i] + j;
            flat_pts[fi] = boundaries[i].coord[j];
            flat_to_lm[fi] = i;
            flat_to_pt[fi] = j;
        }
    }

    const double eps = get_eps_by_min(boundaries);
    result.merge_tol_used = eps;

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
              static_cast<std::int64_t>(std::floor(p[2] * inv_eps))}].push_back(i);
    }

    UnionFindA uf(total_pts);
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
                const double dx = p[0] - flat_pts[j][0];
                const double dy = p[1] - flat_pts[j][1];
                const double dz = p[2] - flat_pts[j][2];
                const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dist < eps && !uf.same(i, j)) {
                    uf.unite(i, j);
                    ++result.num_merges;
                    result.merge_log.push_back({flat_to_lm[i], flat_to_pt[i], flat_to_lm[j], flat_to_pt[j], flat_pts[i], flat_pts[j], dist});
                }
            }
        }
    }

    std::unordered_map<int, int> root_to_cid;
    std::vector<std::vector<int>> canonical_id_map(N);
    std::vector<std::array<double, 3>> canonical_coords;
    for (int i = 0; i < N; ++i) {
        canonical_id_map[i].resize(static_cast<std::size_t>(boundaries[i].coord.size()));
    }
    for (int fi = 0; fi < total_pts; ++fi) {
        const int root = uf.find(fi);
        auto it = root_to_cid.find(root);
        int cid;
        if (it == root_to_cid.end()) {
            cid = static_cast<int>(canonical_coords.size());
            canonical_coords.push_back(flat_pts[fi]);
            root_to_cid[root] = cid;
        } else {
            cid = it->second;
        }
        canonical_id_map[flat_to_lm[fi]][flat_to_pt[fi]] = cid;
    }

    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < static_cast<int>(boundaries[i].coord.size()); ++j) {
            boundaries[i].coord[j] = canonical_coords[canonical_id_map[i][j]];
        }
    }
#endif

    std::ostream& log_buf = log_stream ? *log_stream : std::cout;
    std::vector<std::vector<TiGER::LineMesh>> surface_boundaries(geometry.surfaces_.size());
    for(int i = 0;i < static_cast<int>(geometry.topo_surf_to_curves_.size());i ++){
        for(int curve_idx : geometry.topo_surf_to_curves_[i]){
            surface_boundaries[i].push_back(boundaries[curve_idx]);
        }

        endpoint_loop_detect::LoopDetectionResult res = endpoint_loop_detect::detect_loops(surface_boundaries[i]);
        if (!res.ok) {
            log_buf << "[Dedup checker Plan A] Face " << i << " loop detection FAILED: " << res.message << " -- preprocessing failed.\n";
            dump_loop_fail_diag(log_buf, attempt, i, surface_boundaries[i], res);
            result.check_ok = false;
            return result;
        }
        if (!surface_mesh_utils::check_boundary_self_intersection(geometry.surfaces_[i], surface_boundaries[i])) {
            log_buf << "[Dedup checker Plan A] Face " << i << " boundary self-intersection check FAILED -- preprocessing failed.\n";
            result.check_ok = false;
            return result;
        }
    }

    return result;
}

inline DedupeResult dedupe_endpoints(std::vector<TiGER::LineMesh>& boundaries, TiGER::Geometry& geometry, int attempt, std::ostream* log_stream = nullptr) {
#if USE_DEDUP_PLAN_A
    return dedupe_endpoints_plan_A(boundaries, geometry, attempt, log_stream);
#else
    return dedupe_endpoints_plan_B(boundaries, geometry, attempt, log_stream);
#endif
}

} // namespace endpoint_dedup

