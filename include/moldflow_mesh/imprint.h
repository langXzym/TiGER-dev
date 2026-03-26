/**
 * @brief 对两个表面网格（源网格和目标网格）进行压印操作，生成输出网格。
 * 
 * 该函数接收源表面网格和目标表面网格作为输入，进行压印操作后生成一个新的输出网格。
 * 输入的网格可以由三角形或四边形构成，当前一期不考虑边的数据结构。
 * 
 * 压印操作遵循以下规则：
 * 若源网格超出了目标网格的范围，会在函数内部裁剪源网格中投影后不落在目标网格内的单元，
 * 仅对投影后落在目标网格内部的三角形进行压印处理。
 * 
 * 输出网格在属性上需要继承点的属性以及三角形、四边形的属性，这些属性以 unsigned int 的形式提供。
 * 对于压印过程中新增的点，需要在接口中自行编码处理。
 * 
 * 函数使用两个映射向量来记录source和output网格元素的对应关系：
 * - tris_id_map：存储源网格和输出网格中三角形 ID 的映射关系。
 * 向量中的每个元素是一个 `std::pair<unsigned int, unsigned int>`，
 * 其中第一个值是源网格中三角形的 ID，第二个值是输出网格中对应三角形的 ID，三角形 ID 从 0 开始编号。
 * - points_id_map：存储源网格和输出网格中点 ID 的映射关系。
 * 向量中的每个元素是一个 `std::pair<unsigned int, unsigned int>`，
 * 其中第一个值是源网格中点的 ID，第二个值是输出网格中对应点的 ID，点的 ID 也从 0 开始编号。
 * 
 * tolerance 参数用于指定容差范围，在压印操作完成后，会对距离在容差范围内的网格进行合并处理。
 * 容差的计算考虑以下两种情况：
 * 1. 两点之间的距离 --> 对应合并操作：点合并
 * 2. 点到线段的距离 --> 对应合并操作：点到线段的投影，并删除退化的三角形单元
 * 若距离超过给定的 tolerance 值，则不进行合并操作。默认的容差为 1e-6。
 * 
 * @param source 输入的源表面网格
 * @param target 输入的目标表面网格
 * @param output 输出的表面网格，存储压印操作的结果
 * @param tris_id_map 存储源网格和输出网格中三角形 ID 的映射关系
 * @param points_id_map 存储源网格和输出网格中点 ID 的映射关系
 * @param tolerance 容差参数，用于控制网格合并的条件，默认值为 1e-6
 */
#ifndef IMPRINT_H
#define IMPRINT_H

#include <vector>
#include <filesystem>
#include <string>
#include "Eigen/Dense"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"


namespace TiGER {

    bool isPlanar(const TiGER::SurfaceMesh& Before);
 
    // 单平面到单平面
    void imprint(SurfaceMesh& source, SurfaceMesh& target, SurfaceMesh& output,
        std::vector<std::pair<unsigned int, unsigned int>>& quads_id_map,
        std::vector<std::pair<unsigned int, unsigned int>>& tris_id_map,
        std::vector<std::pair<unsigned int, unsigned int>>& points_id_map,
        double tolerance);

	// 多平面到单平面
    void MultiFacesImprint(std::vector<TiGER::SurfaceMesh>& sourceVec, SurfaceMesh& target, SurfaceMesh& output,
        std::vector<std::vector<std::pair<unsigned int, unsigned int>>>& quads_id_mapVec,
        std::vector<std::vector<std::pair<unsigned int, unsigned int>>>& tris_id_mapVec,
        std::vector<std::vector<std::pair<unsigned int, unsigned int>>>& points_id_mapVec,
        double tolerance);

    // 单曲面到单曲面
    void surfaceImprint(TiGER::Geometry& source_geo, TiGER::Geometry& target_geo,
        SurfaceMesh& source, SurfaceMesh& target, SurfaceMesh& output,
        std::vector<std::pair<unsigned int, unsigned int>>& quads_id_map,
        std::vector<std::pair<unsigned int, unsigned int>>& tris_id_map,
        std::vector<std::pair<unsigned int, unsigned int>>& points_id_map,
        double tolerance);

    // 多曲面到单曲面
    void MultiSurfacesImprint(std::vector<TiGER::Geometry>& source_geoVec, TiGER::Geometry& target_geo,
        std::vector<TiGER::SurfaceMesh>& sourceVec, TiGER::SurfaceMesh& target, TiGER::SurfaceMesh& output,
        std::vector<std::vector<std::pair<unsigned int, unsigned int>>>& quads_id_mapVec,
        std::vector<std::vector<std::pair<unsigned int, unsigned int>>>& tris_id_mapVec,
        std::vector<std::vector<std::pair<unsigned int, unsigned int>>>& points_id_mapVec,
        double tolerance);

}
#endif // IMPRINT_H