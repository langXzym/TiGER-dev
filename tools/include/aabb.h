#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include <limits>

namespace TiGER {

/**
 * @brief 计算面网格包围盒
 * @param[in] surfMesh 需要计算的面网格对象
 * @return std::array<std::array<double, 3>, 2> 返回输入表面网格的包围盒
 */
Tiger_API std::array<std::array<double, 3>, 2> getAABB(const TiGER::SurfaceMesh &surfMesh);

/**
 * @brief 计算体网格包围盒
 * @param[in] volMesh 需要计算的体网格对象
 * @return std::array<std::array<double, 3>, 2> 返回输入体网格的包围盒
 */
Tiger_API std::array<std::array<double, 3>, 2> getAABB(const TiGER::VolumeMesh &volMesh);

/**
 * @brief 包围盒的对角线长度
 * @param[in] bbox 需要计算的包围盒
 * @return double 返回输入的包围盒对角线长度
 */
Tiger_API double getBBoxDiag(const std::array<std::array<double, 3>, 2> &bbox);
} // namespace TiGER
