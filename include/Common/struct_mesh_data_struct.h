#pragma once

#include "boundary_condition_map.hpp"
#include "definitions.h"
#include "../struct_grid/struct_grid_parameters.h"

#include <array>
#include <functional>
#include <map>
#include <unordered_set>
#include <vector>
#include <Eigen/Dense>

namespace TiGER {
// ======================================================================
// =================== Structured Grid Data Structures =================
// ======================================================================

struct connector {
	std::vector<Eigen::Vector2d> coord;
	std::vector<Eigen::Vector3d> coord3d;
};

struct linemesh{
    int nodenum = 0;
	std::vector<Eigen::Vector2d> coord;
	std::vector<Eigen::Vector3d> coord3d;
};

struct surfacemesh {
    int num_i = 0;
    int num_j = 0;
	Eigen::Array<Eigen::Vector2d, Eigen::Dynamic, Eigen::Dynamic> coord;
	Eigen::Array<Eigen::Vector3d, Eigen::Dynamic, Eigen::Dynamic> coord3d;
};

struct volumemesh {
    int num_i = 0;
    int num_j = 0;
    int num_k = 0;
	std::vector<Eigen::Array<Eigen::Vector3d, Eigen::Dynamic, Eigen::Dynamic>> coord3d;
};

// Structured mesh data structures from discretize_structured_grid.h
namespace discretize_structured {

/**
 * @brief Structured line mesh with point indices
 */
struct StrucLineMesh {
    int num_i = 0;
    std::vector<int> point_index; //i
};

/**
 * @brief Structured surface mesh with point indices
 */
struct StrucSurMesh {
    int num_i = 0;
    int num_j = 0;
    std::vector<std::vector<int>> point_index; //ji
};

/**
 * @brief Structured volume mesh with point indices
 */
struct StrucVolMesh {
    int num_i = 0;
    int num_j = 0;
    int num_k = 0;
    std::vector<std::vector<std::vector<int>>> point_index; //kji
};

} // namespace discretize_structured

// ======================================================================
// =================== Extrusion Data Structures =======================
// ======================================================================

// Extrusion mesh data structures from extrude_lineandsur.h
namespace Extrude {

// Boundary condition types are now defined in struct_grid_parameters.h

/**
 * @brief Layer line mesh for extrusion
 */
struct LayerLineMesh {
    int num_i = 0;
    std::vector<int> point_index; //i
};

/**
 * @brief Layer surface mesh for extrusion
 */
struct LayerSurMesh {
    int num_i = 0;
    int num_j = 0;
    std::vector<std::vector<int>> point_index; //ji
};

/**
 * @brief Layer volume mesh for extrusion
 */
struct LayerVolMesh {
    int num_i = 0;
    int num_j = 0;
    int num_k = 0;
    std::vector<std::vector<std::vector<int>>> point_index; //kji
};

        /**
         * I=0 ·-·-·-·-· I=4
         * I增大方向 ->
         */

        struct LineMesh
        {
            LayerLineMesh p_index;                                   // 线网格的点序号列表
            std::array<ExtrudeLineBoundaryCondition, 2> boundary_condition; // 线网格边界条件
        };

        /**
         * I增大方向 ->
         * I=0,J=3     I=4,J=3
         * ·-·-·-·-·
         * |       |     J
         * ·       ·    增
         * |       |    大   ↑
         * ·       ·    方
         * |       |    向
         * ·-·-·-·-·
         * I=0,J=0     I=4,J=0
         * * I增大方向 ->
         * point_index[3][0]     point_index[3][4]
         * ·-·-·-·-·
         * |       |     J
         * ·       ·    增
         * |       |    大   ↑
         * ·       ·    方
         * |       |    向
         * ·-·-·-·-·
         * point_index[0][0]     point_index[0][4]
         * * I增大方向 ->
         * boundary_condition[2]
         * ·-·-·-·-·
         * |       |     J
         * ·       ·    增
         * boundary_condition[3] |       |    大  ↑  boundary_condition[1]
         * ·       ·    方
         * |       |    向
         * ·-·-·-·-·
         * boundary_condition[0]
         * * 方向方向为逆时针右手定则
        */


        struct surfaceMesh
        {
            LayerSurMesh p_index;
            std::array<ExtrudeSurfaceBoundaryCondition, 4> boundary_condition = {}; // 面网格边界条件
            // 之后增加多块面网格支持 需要知道面网格的邻接关系
        };

} // namespace Extrude


} // namespace TiGER
