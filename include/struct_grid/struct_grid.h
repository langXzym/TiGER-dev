#pragma once

#include <iostream>
#include <vector>
#include <array>
#include <memory>
#include "common/definitions.h"
#include "common//struct_mesh_data_struct.h"
#include "struct_grid/struct_grid_parameters.h"
#include "../../../include/liwgeom/geometry_data_struct.h"
#include "struct_grid_info.hpp"

namespace TiGER
{
    namespace discretize_structured
    {

        /**
         * @brief 
         * 
         *       I增大方向 ->
         *    __ __ __ __ __ __
         *   |       2 ←       |      J
         * 3 |                 | 1   增
         * ↓ |                 | ↑   大 ↑
         *   |__ __ __ __ __ __|     方
         *            0 →            向
         * @param segments 输入边界 逆时针输入
         */
        Tiger_API void discretize_structured_plane(
            const std::vector<std::array<double, 3>>& points,
            const std::array<TiGER::discretize_structured::StrucLineMesh, 4>& segments,
            std::vector<std::array<double, 3>>& out_points,
            TiGER::discretize_structured::StrucSurMesh& output_mesh
        );

        /**
         * @brief
         *
         *       I增大方向 ->
         *     __ __ __ __ __ __
         *    |   segments 1 ← |      J
         * s2 |                 | s3   增
         * ↓ |                 | ↑   大 ↑
         *    |__ __ __ __ __ __|     方
         *      segments 0 →            向
         * @param segments 输入顺序如上
         */
        Tiger_API void discretize_structured_surface(
            const std::vector<std::array<double, 3>>& points,
            const std::array<TiGER::discretize_structured::StrucLineMesh,4>& segments,
            const TiGER::GeometrySurface& srmesh,
            std::vector<std::array<double, 3>>& out_points,
            TiGER::discretize_structured::StrucSurMesh& output_mesh
          );

        /**
         * @brief
         * @param segments 输入顺序为底面,顶面,前面,后面,左面,右面
         */
        Tiger_API void discretize_structured_volume(
            const std::vector<std::array<double, 3>>& points,
            const std::array<TiGER::discretize_structured::StrucSurMesh, 6>& surfaceMesh,
            std::vector<std::array<double, 3>>& out_points,
            TiGER::discretize_structured::StrucVolMesh& output_mesh
        );

        /**
         * @brief
         * @param segments 迭代次数,点坐标,初始网格
         */
        Tiger_API void elliptical_TM(
            const int num,
            std::vector<std::array<double, 3>>& points,
            TiGER::discretize_structured::StrucSurMesh& surfaceMesh
        );

        Tiger_API void elliptical_TM3d(
            const int num,
            std::vector<std::array<double, 3>>& points,
            TiGER::discretize_structured::StrucVolMesh& sVolMesh
        );


    }

    namespace Extrude
    {

        ///**
        // * @brief 线网格 extrude
        // *
        // * @param points 输入点集
        // * @param segments 输入的多段线网格
        // * @param args extrude参数
        // * @param out_points 输出点集
        // * @param output_mesh 输出网格 一个LayerSurMesh对应一个LineMesh，初始LineMesh不用输出，剩余一层层输出每层顺序同LineMesh
        // */
        Tiger_API void extrudeGrid1D(const std::vector<std::array<double, 3>> &points,
                                     const std::vector<TiGER::Extrude::LineMesh> &segments,
                                     const TiGER::Extrude::ExtrudeLineArgs &args,
                                     std::vector<std::array<double, 3>> &out_points,
                                     std::vector<TiGER::Extrude::LayerSurMesh> &output_mesh,
                                     ExtrusionReport &report // <-- 确认这里没有 const
        );

        Tiger_API void extrudeGrid2DBC(const std::vector<std::array<double, 3>>& points,
            const TiGER::Extrude::surfaceMesh& surfaceMesh,
            const TiGER::Extrude::ExtrudeSurfaceArgs& args,
            std::vector<std::array<double, 3>>& out_points,
            TiGER::Extrude::LayerVolMesh& output_mesh,
            ExtrusionReport& report); // <-- (修改) 新增report参数

        /**
         * @brief 【对标Pointwise的商业级混合求解器API接口】
         * 智能结合双曲、代数和椭圆方法，生成高质量的曲面约束体网格。
         */
        Tiger_API int generateHybridConstrainedMesh(
            const surfacemesh& smesh,
            const TiGER::GeometrySurface& guide_surface,
            int constrained_boundary_index,
            const TiGER::Extrude::ExtrudeSurfaceArgs& args,
            const HybridExtrudeArgs& hybrid_args,
            volumemesh& vmesh
        );

        Tiger_API void prepare_tiger_smesh_from_surfacemesh(
            const surfacemesh &smesh_input,
            std::vector<std::array<double, 3>> &unique_points,
            surfaceMesh &tiger_smesh);


        /**
         * @brief (最终版API) 使用隐式双曲方法协同拉伸多个连接的结构化曲面。
         */
        Tiger_API void extrudeMultiBlockSurface_Hyperbolic(
            const MultiBlockSurface& multi_block_surface,
            const ExtrudeSurfaceArgs& args,
            const std::vector<std::array<ExtrudeSurfaceBoundaryCondition, 4>>& boundary_conditions,
            std::vector<volumemesh>& generated_meshes,
            ExtrusionReport& report
        );

    }


        
}