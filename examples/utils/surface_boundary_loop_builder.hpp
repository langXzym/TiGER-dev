#pragma once

#include "common/mesh_data_struct.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace TiGER {
namespace loop_builder {

using SurfaceProjectFunction = std::function<void(const std::array<double, 3> &,
                                                  const double &,
                                                  const std::array<double, 2> &,
                                                  std::array<double, 2> &)>;

struct SurfaceLoop {
    std::vector<int> vertex_ids;
    std::vector<std::array<double, 3>> xyz;
    std::vector<std::array<double, 2>> uv;
    double signed_area_uv = 0.0;
    double area_uv = 0.0;
    bool is_outer = false;
};

struct SurfaceLoopBuildResult {
    bool valid = false;
    std::string message;

    std::vector<std::array<double, 3>> unique_xyz;
    std::vector<std::array<double, 2>> unique_uv;
    std::vector<std::array<int, 2>> unique_edges;
    std::vector<int> degree;

    std::vector<SurfaceLoop> loops;
    int outer_loop_index = -1;
    std::vector<int> inner_loop_indices;
};

namespace detail {

struct QuantKey3 {
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator==(const QuantKey3 &other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct QuantKey3Hash {
    size_t operator()(const QuantKey3 &k) const
    {
        size_t h = 1469598103934665603ull;
        const size_t p = 1099511628211ull;
        h ^= static_cast<size_t>(k.x);
        h *= p;
        h ^= static_cast<size_t>(k.y);
        h *= p;
        h ^= static_cast<size_t>(k.z);
        h *= p;
        return h;
    }
};

struct EdgeKey {
    int a = -1;
    int b = -1;

    bool operator==(const EdgeKey &other) const
    {
        return a == other.a && b == other.b;
    }
};

struct EdgeKeyHash {
    size_t operator()(const EdgeKey &k) const
    {
        return (static_cast<size_t>(k.a) << 32u) ^ static_cast<size_t>(k.b);
    }
};

inline double sqDist3(const std::array<double, 3> &a, const std::array<double, 3> &b)
{
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    const double dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz;
}

inline QuantKey3 quantize(const std::array<double, 3> &p, const double tol)
{
    return QuantKey3{static_cast<long long>(std::llround(p[0] / tol)),
                     static_cast<long long>(std::llround(p[1] / tol)),
                     static_cast<long long>(std::llround(p[2] / tol))};
}

} // namespace detail

inline SurfaceLoopBuildResult BuildLoopsForSurface(const std::vector<LineMesh> &boundary_segments,
                                                   const SurfaceProjectFunction &projectFunction,
                                                   const double merge_tolerance = 1e-8,
                                                   const double project_eps = 1e-5,
                                                   const double area_tolerance = 1e-14)
{
    SurfaceLoopBuildResult result;
    if (!projectFunction) {
        result.message = "projectFunction is empty.";
        return result;
    }
    if (boundary_segments.empty()) {
        result.message = "boundary_segments is empty.";
        return result;
    }

    const double tol = std::max(merge_tolerance, 1e-14);
    const double tol2 = tol * tol;
    std::unordered_map<detail::QuantKey3, std::vector<int>, detail::QuantKey3Hash> buckets;// 用于空间哈希加速顶点去重的桶结构：QuantKey3 -> 顶点索引列表
    std::unordered_set<detail::EdgeKey, detail::EdgeKeyHash> edge_set;

    auto findOrAddVertex = [&](const std::array<double, 3> &p) -> int {
        const detail::QuantKey3 base = detail::quantize(p, tol);
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    const detail::QuantKey3 key{base.x + dx, base.y + dy, base.z + dz};
                    auto it = buckets.find(key);
                    if (it == buckets.end()) {
                        continue;
                    }
                    for (const int id : it->second) {
                        if (detail::sqDist3(p, result.unique_xyz[id]) <= tol2) {
                            return id;
                        }
                    }
                }
            }
        }
        const int new_id = static_cast<int>(result.unique_xyz.size());
        result.unique_xyz.push_back(p);
        buckets[base].push_back(new_id);
        return new_id;
    };

    auto addEdgeFromPoint = [&](const std::array<double, 3> &p0, const std::array<double, 3> &p1) {
        const int u = findOrAddVertex(p0);
        const int v = findOrAddVertex(p1);
        if (u == v) {
            return;
        }
        const int a = std::min(u, v);
        const int b = std::max(u, v);
        const detail::EdgeKey key{a, b};
        if (edge_set.insert(key).second) {
            result.unique_edges.push_back({a, b});
        }
    };

    for (size_t i = 0; i < boundary_segments.size(); ++i) {
        const auto &lm = boundary_segments[i];
        if (!lm.segments.empty()) {
            for (size_t s = 0; s < lm.segments.size(); ++s) {
                const int i0 = lm.segments[s][0];
                const int i1 = lm.segments[s][1];
                if (i0 < 0 || i1 < 0 || i0 >= static_cast<int>(lm.coord.size()) ||
                    i1 >= static_cast<int>(lm.coord.size())) {
                    continue;
                }
                addEdgeFromPoint(lm.coord[i0], lm.coord[i1]);
            }
        } else if (lm.coord.size() >= 2) {
            for (size_t j = 1; j < lm.coord.size(); ++j) {
                addEdgeFromPoint(lm.coord[j - 1], lm.coord[j]);
            }
        }
    }

    if (result.unique_xyz.empty() || result.unique_edges.empty()) {
        result.message = "No valid points/edges after deduplication.";
        return result;
    }

    result.unique_uv.resize(result.unique_xyz.size());
    std::array<double, 2> hint = {0.0, 0.0};
    for (size_t i = 0; i < result.unique_xyz.size(); ++i) {
        std::array<double, 2> uv = {0.0, 0.0};
        projectFunction(result.unique_xyz[i], project_eps, hint, uv);
        if (!std::isfinite(uv[0]) || !std::isfinite(uv[1])) {
            result.message = "Projection to UV failed (non-finite UV).";
            return result;
        }
        result.unique_uv[i] = uv;
        hint = uv;
    }

    std::vector<std::vector<int>> adjacency(result.unique_xyz.size());
    for (int e = 0; e < static_cast<int>(result.unique_edges.size()); ++e) {
        const int a = result.unique_edges[e][0];
        const int b = result.unique_edges[e][1];
        adjacency[a].push_back(e);
        adjacency[b].push_back(e);
    }

    result.degree.resize(adjacency.size(), 0);
    for (size_t v = 0; v < adjacency.size(); ++v) {
        result.degree[v] = static_cast<int>(adjacency[v].size());
        if (result.degree[v] != 2 && result.degree[v] != 4) {
            result.message =
                "Invalid topology: all vertex degrees must be 2 or 4 after deduplication.";
            return result;
        }
    }

    std::vector<char> edge_used(result.unique_edges.size(), 0);
    auto otherVertex = [&](const int e, const int v) -> int {
        return result.unique_edges[e][0] == v ? result.unique_edges[e][1] : result.unique_edges[e][0];
    };

    for (int se = 0; se < static_cast<int>(result.unique_edges.size()); ++se) {
        if (edge_used[se]) {
            continue;
        }

        const int start = result.unique_edges[se][0];
        int prev = start;
        int curr = result.unique_edges[se][1];
        edge_used[se] = 1;

        std::vector<int> loop_vertex_ids;
        loop_vertex_ids.push_back(prev);
        loop_vertex_ids.push_back(curr);

        int guard = 0;
        const int guard_max = static_cast<int>(result.unique_edges.size()) + 5;

        while (curr != start) {
            ++guard;
            if (guard > guard_max) {
                result.message = "Loop tracing failed: guard overflow.";
                return result;
            }

            int best_edge = -1;
            int best_next_v = -1;
            double best_score = -std::numeric_limits<double>::infinity();

            const std::array<double, 2> in_dir = {result.unique_uv[curr][0] - result.unique_uv[prev][0],
                                                  result.unique_uv[curr][1] - result.unique_uv[prev][1]};
            const double in_norm =
                std::sqrt(in_dir[0] * in_dir[0] + in_dir[1] * in_dir[1]) + 1e-30;

            for (const int cand_e : adjacency[curr]) {
                if (edge_used[cand_e]) {
                    continue;
                }
                const int cand_next = otherVertex(cand_e, curr);
                if (cand_next == prev && adjacency[curr].size() > 1) {
                    continue;
                }
                const std::array<double, 2> out_dir = {
                    result.unique_uv[cand_next][0] - result.unique_uv[curr][0],
                    result.unique_uv[cand_next][1] - result.unique_uv[curr][1]};
                const double out_norm =
                    std::sqrt(out_dir[0] * out_dir[0] + out_dir[1] * out_dir[1]) + 1e-30;
                const double score =
                    (in_dir[0] * out_dir[0] + in_dir[1] * out_dir[1]) / (in_norm * out_norm);
                if (score > best_score) {
                    best_score = score;
                    best_edge = cand_e;
                    best_next_v = cand_next;
                }
            }

            if (best_edge < 0) {
                result.message = "Loop tracing failed: cannot find next unused edge.";
                return result;
            }

            edge_used[best_edge] = 1;
            prev = curr;
            curr = best_next_v;
            loop_vertex_ids.push_back(curr);
        }

        if (loop_vertex_ids.size() > 1 && loop_vertex_ids.back() == loop_vertex_ids.front()) {
            loop_vertex_ids.pop_back();
        }
        if (loop_vertex_ids.size() < 3) {
            result.message = "Invalid loop: fewer than 3 unique vertices.";
            return result;
        }

        SurfaceLoop loop;
        loop.vertex_ids = loop_vertex_ids;
        loop.xyz.reserve(loop.vertex_ids.size());
        loop.uv.reserve(loop.vertex_ids.size());
        for (size_t i = 0; i < loop.vertex_ids.size(); ++i) {
            const int vid = loop.vertex_ids[i];
            loop.xyz.push_back(result.unique_xyz[vid]);
            loop.uv.push_back(result.unique_uv[vid]);
        }

        double sum = 0.0;
        for (size_t i = 0; i < loop.uv.size(); ++i) {
            const size_t j = (i + 1) % loop.uv.size();
            sum += loop.uv[i][0] * loop.uv[j][1] - loop.uv[j][0] * loop.uv[i][1];
        }
        loop.signed_area_uv = 0.5 * sum;
        loop.area_uv = std::abs(loop.signed_area_uv);
        if (loop.area_uv <= area_tolerance) {
            result.message = "Invalid loop: zero-area loop in UV.";
            return result;
        }

        result.loops.push_back(loop);
    }

    for (size_t e = 0; e < edge_used.size(); ++e) {
        if (!edge_used[e]) {
            result.message = "Loop tracing failed: not all edges are consumed.";
            return result;
        }
    }
    if (result.loops.empty()) {
        result.message = "No loop generated.";
        return result;
    }

    int outer_idx = -1;
    double max_area = -1.0;
    for (int i = 0; i < static_cast<int>(result.loops.size()); ++i) {
        if (result.loops[i].area_uv > max_area) {
            max_area = result.loops[i].area_uv;
            outer_idx = i;
        }
    }
    if (outer_idx < 0) {
        result.message = "Failed to classify outer loop.";
        return result;
    }

    result.outer_loop_index = outer_idx;
    for (int i = 0; i < static_cast<int>(result.loops.size()); ++i) {
        result.loops[i].is_outer = (i == outer_idx);
        if (i != outer_idx) {
            result.inner_loop_indices.push_back(i);
        }
    }

    result.valid = true;
    result.message = "ok";
    return result;
}

} // namespace loop_builder
} // namespace TiGER

