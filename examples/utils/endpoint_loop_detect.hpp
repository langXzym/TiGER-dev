#pragma once

/**
 * @file endpoint_loop_detect.hpp
 * @brief 基于端点去重结果的拓扑建图、绕环检测与悬挂链诊断。
 */

#include "endpoint_dedup.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <stack>
#include <string>
#include <unordered_map>
#include <vector>

namespace endpoint_dedup {

namespace detail {

inline void dfs_loop_iterative(
    int                              start,
    std::vector<bool>&               vis,
    std::unordered_map<int, int>&    point_degree,
    std::vector<std::vector<int>>&   graph,
    std::vector<int>&                path,
    std::vector<std::vector<int>>&   loop_list)
{
    std::stack<int>            node_stack;
    std::stack<int>            prev_stack;
    std::stack<int>            index_stack;
    std::set<std::vector<int>> unique_loops;

    node_stack.push(start);
    prev_stack.push(-1);
    index_stack.push(0);
    path.push_back(start);
    vis[start] = true;

    while (!node_stack.empty()) {
        const int current = node_stack.top();
        const int prev    = prev_stack.top();
        const int index   = index_stack.top();

        if (index >= static_cast<int>(graph[current].size())) {
            vis[current] = false;
            node_stack.pop();
            prev_stack.pop();
            index_stack.pop();
            path.pop_back();
            continue;
        }

        index_stack.top()++;
        const int next = graph[current][index];
        if (next == prev || point_degree[next] == 0)
            continue;

        if (vis[next]) {
            std::vector<int> loop_nodes;
            for (int k = static_cast<int>(path.size()) - 1; k >= 0; --k) {
                loop_nodes.push_back(path[k]);
                if (path[k] == next)
                    break;
            }

            if (loop_nodes.size() > 1) {
                std::vector<int> key = loop_nodes;
                std::sort(key.begin(), key.end());
                if (unique_loops.insert(key).second) {
                    loop_list.push_back(loop_nodes);
                    for (int node_id : loop_nodes)
                        point_degree[node_id] -= 2;
                }
            }
            continue;
        }

        vis[next] = true;
        path.push_back(next);
        node_stack.push(next);
        prev_stack.push(current);
        index_stack.push(0);
    }
}

} // namespace detail

inline bool get_all_loops(
    int                                    num_nodes,
    const std::vector<Eigen::Vector2i>&    topo,
    std::vector<std::vector<int>>&         loops,
    std::vector<std::vector<int>>&         dangling_chains)
{
    std::vector<std::vector<int>>          graph(num_nodes);
    std::unordered_map<int, int>           point_degree;
    std::vector<bool>                      vis(num_nodes, false);
    std::vector<int>                       path;

    for (const auto& edge : topo) {
        const int a = edge.x();
        const int b = edge.y();
        graph[a].push_back(b);
        graph[b].push_back(a);
        
    }

    for (int i = 0; i < num_nodes; ++i) {
        if (!graph[i].empty() && point_degree[i] > 0)
            detail::dfs_loop_iterative(i, vis, point_degree, graph, path, loops);
    }

    std::vector<bool> dangling_vis(num_nodes, false);
    for (int start = 0; start < num_nodes; ++start) {
        if (point_degree.count(start) == 0)
            continue;
        if (point_degree[start] != 1 || dangling_vis[start])
            continue;

        std::vector<int> chain;
        int current = start;
        int prev    = -1;
        while (true) {
            dangling_vis[current] = true;
            chain.push_back(current);

            int next = -1;
            for (int neighbor : graph[current]) {
                if (neighbor == prev)
                    continue;
                if (point_degree.count(neighbor) && point_degree[neighbor] > 0 &&
                    !dangling_vis[neighbor]) {
                    next = neighbor;
                    break;
                }
            }

            if (next == -1)
                break;
            prev    = current;
            current = next;
        }

        if (chain.size() >= 2)
            dangling_chains.push_back(std::move(chain));
    }

    return true;
}

struct DuplicateTopoEdgeRecord {
    int boundary_idx = -1;
    int segment_idx  = -1;
    int local_start  = -1;
    int local_end    = -1;
    int canonical_a  = -1;
    int canonical_b  = -1;
};

struct LoopDetectionResult {
    bool                                   ok = false;
    std::string                            message;
    DedupeResult                           dedup;
    std::vector<Eigen::Vector2i>           topo;
    std::vector<DuplicateTopoEdgeRecord>   duplicate_topo_edges;
    std::vector<std::vector<int>>          loops;
    std::vector<TiGER::LineMesh>           loops_lm;
    std::vector<std::vector<int>>          dangling_chains;
    std::vector<TiGER::LineMesh>           dangling_chains_lm;
    std::vector<TiGER::LineMesh>*          boundaries = nullptr;
};

inline LoopDetectionResult detect_loops(
    std::vector<TiGER::LineMesh>& boundaries,
    bool                          enable_loop_patch = false)
{
    LoopDetectionResult result;
    result.boundaries = &boundaries;
    std::string warnings;

    if (boundaries.empty()) {
        result.message = "empty boundaries";
        return result;
    }

    result.dedup = dedupe_endpoints(boundaries);

    const int num_boundaries = static_cast<int>(boundaries.size());
    std::set<std::pair<int, int>> seen_topo_edges;
    for (int i = 0; i < num_boundaries; ++i) {
        const auto& line_mesh = boundaries[i];
        const auto& id_map    = result.dedup.canonical_id_map[i];
        if (id_map.empty())
            continue;

        auto add_edge = [&](int a, int b, int segment_idx, int local_start, int local_end) {
            if (a == b)
                return;
            const auto key = std::make_pair(std::min(a, b), std::max(a, b));
            if (seen_topo_edges.insert(key).second) {
                result.topo.emplace_back(a, b);
            } else {
                result.duplicate_topo_edges.push_back(
                    {i, segment_idx, local_start, local_end, a, b});
            }
        };

        if (!line_mesh.segments.empty()) {
            for (int seg_idx = 0; seg_idx < static_cast<int>(line_mesh.segments.size()); ++seg_idx) {
                const auto& seg = line_mesh.segments[seg_idx];
                const int s0 = seg[0];
                const int s1 = seg[1];
                if (s0 < 0 || s1 < 0 ||
                    s0 >= static_cast<int>(id_map.size()) ||
                    s1 >= static_cast<int>(id_map.size())) {
                    continue;
                }
                add_edge(id_map[s0], id_map[s1], seg_idx, s0, s1);
            }
        } else {
            for (int j = 1; j < static_cast<int>(id_map.size()); ++j)
                add_edge(id_map[j - 1], id_map[j], j - 1, j - 1, j);
        }
        
    }

    const int num_nodes = static_cast<int>(result.dedup.canonical_coords.size());

    if (enable_loop_patch && num_nodes > 0) {
        std::vector<int>            degree(num_nodes, 0);
        std::vector<std::set<int>>  neighbors(num_nodes);

        for (const auto& edge : result.topo) {
            const int a = edge.x();
            const int b = edge.y();
            if (a < 0 || b < 0 || a >= num_nodes || b >= num_nodes || a == b)
                continue;
            degree[a] += 1;
            degree[b] += 1;
            neighbors[a].insert(b);
            neighbors[b].insert(a);
        }

        std::vector<int> odd_nodes;
        odd_nodes.reserve(num_nodes);
        for (int i = 0; i < num_nodes; ++i) {
            if ((degree[i] & 1) == 1)
                odd_nodes.push_back(i);
        }

        if (!odd_nodes.empty()) {
            warnings = "Odd-degree nodes detected, starting loop patching.";
            std::cerr << "[endpoint_dedup] warning: "
                      << warnings << std::endl;

            std::vector<bool> matched(odd_nodes.size(), false);
            for (int i = 0; i < static_cast<int>(odd_nodes.size()); ++i) {
                if (matched[i])
                    continue;

                const int a = odd_nodes[i];
                int best_j = -1;
                double best_dist2 = std::numeric_limits<double>::max();

                auto try_pick = [&](bool avoid_existing_edge) {
                    for (int j = i + 1; j < static_cast<int>(odd_nodes.size()); ++j) {
                        if (matched[j])
                            continue;

                        const int b = odd_nodes[j];
                        if (avoid_existing_edge && neighbors[a].count(b))
                            continue;

                        const auto& pa = result.dedup.canonical_coords[a];
                        const auto& pb = result.dedup.canonical_coords[b];
                        const double dx = pa[0] - pb[0];
                        const double dy = pa[1] - pb[1];
                        const double dz = pa[2] - pb[2];
                        const double dist2 = dx * dx + dy * dy + dz * dz;
                        if (dist2 < best_dist2) {
                            best_dist2 = dist2;
                            best_j = j;
                        }
                    }
                };

                // 优先连非已存在边，避免对 set 计度模型无效。
                try_pick(true);
                if (best_j == -1)
                    try_pick(false);

                if (best_j == -1)
                    continue;

                const int b = odd_nodes[best_j];
                result.topo.emplace_back(a, b);
                degree[a] += 1;
                degree[b] += 1;
                neighbors[a].insert(b);
                neighbors[b].insert(a);
                matched[i] = true;
                matched[best_j] = true;
            }

            int odd_after_patch = 0;
            for (int i = 0; i < num_nodes; ++i) {
                if ((degree[i] & 1) == 1)
                    odd_after_patch += 1;
            }
            if (odd_after_patch > 0) {
                warnings +=
                    " Remaining odd-degree nodes=" + std::to_string(odd_after_patch) + ".";
            }
        }
        result.message.append(warnings);
    }

    get_all_loops(num_nodes, result.topo, result.loops, result.dangling_chains);

    if (result.loops.empty()) {
        result.message.append(
            "no loops found (graph may be disconnected or topology invalid)");
        return result;
    }

    result.loops_lm.resize(result.loops.size());
    for (int li = 0; li < static_cast<int>(result.loops.size()); ++li) {
        const auto& loop_nodes = result.loops[li];
        TiGER::LineMesh loop_mesh;
        const int size = static_cast<int>(loop_nodes.size());
        loop_mesh.coord.reserve(size);
        for (int node_id : loop_nodes)
            loop_mesh.coord.push_back(result.dedup.canonical_coords[node_id]);
        loop_mesh.segments.reserve(size);
        for (int k = 0; k < size; ++k)
            loop_mesh.segments.push_back({k, (k + 1) % size});
        result.loops_lm[li] = std::move(loop_mesh);
    }

    if (!result.dangling_chains.empty()) {
        result.dangling_chains_lm.resize(result.dangling_chains.size());
        for (int ci = 0; ci < static_cast<int>(result.dangling_chains.size()); ++ci) {
            const auto& chain = result.dangling_chains[ci];
            TiGER::LineMesh chain_mesh;
            const int size = static_cast<int>(chain.size());
            chain_mesh.coord.reserve(size);
            for (int node_id : chain)
                chain_mesh.coord.push_back(result.dedup.canonical_coords[node_id]);
            chain_mesh.segments.reserve(size > 0 ? size - 1 : 0);
            for (int k = 0; k + 1 < size; ++k)
                chain_mesh.segments.push_back({k, k + 1});
            result.dangling_chains_lm[ci] = std::move(chain_mesh);
        }

        std::ostringstream oss;
        oss << "dangling edge(s) detected: "
            << result.dangling_chains.size()
            << " chain(s) not part of any closed loop";
        result.message = oss.str();
        return result;
    }

    std::ostringstream oss;
    oss << "ok | " << result.loops.size() << " loop(s) | "
        << result.dedup.num_merges << " point-pair(s) merged"
        << " | eps=" << result.dedup.merge_tol_used;
    result.ok = true;
    result.message = oss.str();
    return result;
}

} // namespace endpoint_dedup