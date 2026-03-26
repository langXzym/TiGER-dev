#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"

namespace TiGER {

/**
 * @brief 使用径向基函数(RBF)进行网格变形
 * @param[in] geometry 几何体对象(包含曲面信息)
 * @param[in] surfCoords 表面节点坐标向量
 * @param[in] tempCoords 临时坐标向量(变形后的表面节点坐标)
 * @param[in] surfGlbID 表面节点的全局ID向量
 * @param[out] volumeOut 输出体积网格(将被修改)
 * @param[in] rRange 影响半径的缩放因子
 * @return int 返回状态码(0表示成功，1表示无表面节点)
 */
Tiger_API int deformMesh(const TiGER::Geometry &geometry,
                         const std::vector<std::array<double, 3>> &surfCoords,
                         const std::vector<std::array<double, 3>> &tempCoords,
                         const std::vector<int> &surfGlbID,
                         TiGER::VolumeMesh &volumeOut,
                         double rRange);

/**
 * @brief 对输入的体网格进行投影
 * @param[in] volumeIn 输入体积网格(原始未变形网格)
 * @param[in] geometry 几何体对象(包含曲面信息)
 * @param[in] surfGlbID 表面节点的全局ID向量
 * @param[in] surfCoords 表面节点坐标向量
 * @param[out] volumeOut 输出体积网格(变形后的网格)
 * @param[in] isRBF 投影后是否进行RBF变形
 * @return int 返回状态码(0表示成功，1表示无表面节点)
 */
Tiger_API int projectMesh(const TiGER::VolumeMesh &volumeIn,
                          const TiGER::Geometry geometry,
                          const std::vector<int> &surfGlbID,
                          std::vector<std::array<double, 3>> &surfCoords,
                          TiGER::VolumeMesh &volumeOut,
                          bool isRBF = false);

} // namespace TiGER
