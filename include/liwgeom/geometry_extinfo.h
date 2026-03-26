#pragma once
#include "../../include/liwgeom/geometry_data_struct.h"

namespace TiGER
{
struct Ext_Info {
    std::vector<uint8_t> v_on_boundary;

    // 顶点 -> 几何边
    std::vector<std::vector<int>> vertex_to_edges; 

    // 几何边 -> 顶点
    std::vector<std::vector<int>> edge_to_vertices;

    inline void init(size_t num_vertices, size_t num_edges)
    {
        v_on_boundary.assign(num_vertices, 0);
        vertex_to_edges.clear();
        vertex_to_edges.resize(num_vertices);
        edge_to_vertices.clear();
        edge_to_vertices.resize(num_edges);
    }

    inline void tag(int v, int e)
    {
        assert(v >= 0 && e >= 0);
        assert(v < (int)vertex_to_edges.size());
        assert(e < (int)edge_to_vertices.size());

        v_on_boundary[(size_t)v] = 1;

        auto &ve = vertex_to_edges[(size_t)v];
        if (std::find(ve.begin(), ve.end(), e) == ve.end()) {
            ve.push_back(e);
        }
        auto &ev = edge_to_vertices[(size_t)e];
        if (std::find(ev.begin(), ev.end(), v) == ev.end()) {
            ev.push_back(v);
        }
    }

    // 查询接口
    inline bool is_boundary_vertex(int v) const
    {
        assert(v >= 0 && v < (int)v_on_boundary.size());
        return v_on_boundary[(size_t)v] != 0;
    }
    inline const std::vector<int> &edges_of_vertex(int v) const
    {
        assert(v >= 0 && v < (int)vertex_to_edges.size());
        return vertex_to_edges[(size_t)v];
    }
    inline const std::vector<int> &vertices_of_edge(int e) const
    {
        assert(e >= 0 && e < (int)edge_to_vertices.size());
        return edge_to_vertices[(size_t)e];
    }

    inline void clear()
    {
        v_on_boundary.clear();
        vertex_to_edges.clear();
        edge_to_vertices.clear();
    }
};


}