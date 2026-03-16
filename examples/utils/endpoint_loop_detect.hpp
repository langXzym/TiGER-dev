#pragma once

/**
 * @file endpoint_loop_detect.hpp
 * @brief 基于端点去重结果的拓扑建图、绕环检测与悬挂链诊断。
 */

#include "endpoint_dedup.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cstdint>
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

struct ExactCoordKey {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    bool operator==(const ExactCoordKey& o) const {
        return x == o.x && y == o.y && z == o.z;
    }
};

struct ExactCoordKeyHash {
    std::size_t operator()(const ExactCoordKey& k) const {
        std::size_t h = 0;
        auto combine = [&](double v) {
            h ^= std::hash<double>{}(v) + 0x9e3779b9ull + (h << 6) + (h >> 2);
        };
        combine(k.x);
        combine(k.y);
        combine(k.z);
        return h;
    }
};

inline void rebuild_canonical_map(
    const std::vector<TiGER::LineMesh>&      boundaries,
    std::vector<std::vector<int>>&           canonical_id_map,
    std::vector<std::array<double, 3>>&      canonical_coords)
{
    canonical_id_map.clear();
    canonical_coords.clear();
    canonical_id_map.resize(boundaries.size());

    std::unordered_map<ExactCoordKey, int, ExactCoordKeyHash> key_to_id;
    for (int i = 0; i < static_cast<int>(boundaries.size()); ++i) {
        const auto& lm = boundaries[i];
        auto& id_map = canonical_id_map[i];
        id_map.resize(lm.coord.size());
        for (int j = 0; j < static_cast<int>(lm.coord.size()); ++j) {
            const ExactCoordKey key {lm.coord[j][0], lm.coord[j][1], lm.coord[j][2]};
            auto it = key_to_id.find(key);
            int cid;
            if (it == key_to_id.end()) {
                cid = static_cast<int>(canonical_coords.size());
                canonical_coords.push_back(lm.coord[j]);
                key_to_id[key] = cid;
            } else {
                cid = it->second;
            }
            id_map[j] = cid;
        }
    }
}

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
        if (a < 0 || b < 0 || a >= num_nodes || b >= num_nodes)
            continue;
        graph[a].push_back(b);
        graph[b].push_back(a);
        point_degree[a] += 1;
        point_degree[b] += 1;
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
    std::vector<std::vector<int>>          canonical_id_map;
    std::vector<std::array<double, 3>>     canonical_coords;
    std::vector<Eigen::Vector2i>           topo;
    std::vector<DuplicateTopoEdgeRecord>   duplicate_topo_edges;
    std::vector<std::vector<int>>          loops;
    std::vector<TiGER::LineMesh>           loops_lm;
    std::vector<std::vector<int>>          dangling_chains;
    std::vector<TiGER::LineMesh>           dangling_chains_lm;
    std::vector<TiGER::LineMesh>*          boundaries = nullptr;
};

inline LoopDetectionResult detect_loops(
    std::vector<TiGER::LineMesh>& boundaries)
{
    LoopDetectionResult result;
    result.boundaries = &boundaries;

    if (boundaries.empty()) {
        result.message = "empty boundaries";
        return result;
    }
    detail::rebuild_canonical_map(
        boundaries,
        result.canonical_id_map,
        result.canonical_coords);

    const int num_boundaries = static_cast<int>(boundaries.size());
    std::set<std::pair<int, int>> seen_topo_edges;
    for (int i = 0; i < num_boundaries; ++i) {
        const auto& line_mesh = boundaries[i];
        const auto& id_map    = result.canonical_id_map[i];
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

    const int num_nodes = static_cast<int>(result.canonical_coords.size());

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
            loop_mesh.coord.push_back(result.canonical_coords[node_id]);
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
                chain_mesh.coord.push_back(result.canonical_coords[node_id]);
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
    oss << "ok | " << result.loops.size() << " loop(s) | ";
    result.ok = true;
    result.message = oss.str();
    return result;
}

} // namespace endpoint_dedup